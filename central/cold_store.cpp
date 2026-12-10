#include "cold_store.hpp"
#include <zstd.h>
#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <algorithm>
#include <mutex>
#include <thread>
#include <chrono>
#include <dirent.h>
#include <fcntl.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <unistd.h>

void cold_hist_compress_enqueue(const std::string& path);   // central_mission_archive.cpp

namespace cold {

namespace {
// 커밋(rename+unlink) · 삭제 · 복원을 서로 직렬화한다. 압축 도중 원본이 지워지면
// 커밋 단계에서 그걸 보고 버린다 — 지운 파일이 .zst 로 되살아나지 않게.
std::mutex g_commit_mtx;

bool is_reg(const std::string& p, struct stat* out = nullptr){
    struct stat st{};
    if(stat(p.c_str(), &st) != 0 || !S_ISREG(st.st_mode)) return false;
    if(out) *out = st;
    return true;
}
bool ends_with(const std::string& s, const char* e){
    size_t l = strlen(e);
    return s.size() >= l && s.compare(s.size() - l, l, e) == 0;
}
// 같은 디렉터리의 점(.) 시작 임시파일 — 목록(DB/미션/모듈)은 점 파일을 건너뛴다.
std::string tmp_path_for(const std::string& zpath){
    auto slash = zpath.find_last_of('/');
    std::string dir  = (slash == std::string::npos) ? "" : zpath.substr(0, slash + 1);
    std::string base = (slash == std::string::npos) ? zpath : zpath.substr(slash + 1);
    return dir + "." + base + ".tmp";
}
} // namespace

std::unique_lock<std::mutex> commit_lock(){
    return std::unique_lock<std::mutex>(g_commit_mtx);
}

bool strip_zst(const std::string& name, std::string& logical){
    if(!ends_with(name, ZST) || name.size() <= 4) return false;
    logical = name.substr(0, name.size() - 4);
    return true;
}

bool exists(const std::string& p){
    return is_reg(p) || is_reg(p + ZST);
}

bool zst_content_size(const std::string& zpath, uint64_t& size){
    FILE* f = fopen(zpath.c_str(), "rb");
    if(!f) return false;
    uint8_t h[18];   // ZSTD_FRAMEHEADERSIZE_MAX (static API 밖)
    size_t n = fread(h, 1, sizeof(h), f);
    fclose(f);
    unsigned long long cs = ZSTD_getFrameContentSize(h, n);
    if(cs == ZSTD_CONTENTSIZE_UNKNOWN || cs == ZSTD_CONTENTSIZE_ERROR) return false;
    size = (uint64_t)cs;
    return true;
}

bool stat_logical(const std::string& p, uint64_t& size, time_t& mtime){
    struct stat st{};
    if(is_reg(p, &st)){ size = (uint64_t)st.st_size; mtime = st.st_mtime; return true; }
    if(is_reg(p + ZST, &st) && zst_content_size(p + ZST, size)){ mtime = st.st_mtime; return true; }
    return false;
}

int remove(const std::string& p){
    std::lock_guard<std::mutex> lk(g_commit_mtx);
    int r1 = ::unlink(p.c_str());
    int e1 = errno;
    int r2 = ::unlink((p + ZST).c_str());
    if(r1 == 0 || r2 == 0) return 0;
    errno = e1;
    return -1;
}

static bool restore_locked(const std::string& p);
bool restore(const std::string& p){
    std::lock_guard<std::mutex> lk(g_commit_mtx);
    return restore_locked(p);
}
// 압축기 커밋과 같은 잠금 안에서 풀고 연다 — restore 와 fopen 사이에 압축기가
// 평문을 .zst 로 바꿔 "ab" 가 빈 새 파일에 꼬리만 쓰는 창을 없앤다.
FILE* open_append(const std::string& p){
    std::lock_guard<std::mutex> lk(g_commit_mtx);
    if(!restore_locked(p)) return nullptr;
    return fopen(p.c_str(), "ab");
}
static bool restore_locked(const std::string& p){
    if(is_reg(p)) return true;
    const std::string zp = p + ZST;
    struct stat zst{};
    if(!is_reg(zp, &zst)) return true;
    Reader r;
    if(!r.open_zst(zp)) return false;
    const std::string tmp = tmp_path_for(p);
    FILE* out = fopen(tmp.c_str(), "wb");
    if(!out) return false;
    std::vector<uint8_t> buf(1 << 20);
    uint64_t got = 0; bool ok = true;
    for(;;){
        size_t n = r.read(buf.data(), buf.size());
        if(n == 0) break;
        if(fwrite(buf.data(), 1, n, out) != n){ ok = false; break; }
        got += n;
    }
    ok = ok && !r.error() && got == r.size();
    if(fflush(out) != 0) ok = false;
    if(ok) fsync(fileno(out));
    if(fclose(out) != 0) ok = false;
    if(!ok || rename(tmp.c_str(), p.c_str()) != 0){ ::unlink(tmp.c_str()); return false; }
    ::unlink(zp.c_str());
    printf("[Cold] restored %s\n", p.c_str());
    return true;
}

// ── Reader ───────────────────────────────────────────────────────────────
Reader::~Reader(){ close(); }

void Reader::close(){
    if(fp_){ fclose(fp_); fp_ = nullptr; }
    if(dctx_){ ZSTD_freeDCtx(dctx_); dctx_ = nullptr; }
    in_.clear(); in_pos_ = in_len_ = 0; in_eof_ = false; frame_end_ = false;
    z_ = false; size_ = 0; err_ = false;
}

bool Reader::open_zst(const std::string& zpath){
    close();
    uint64_t sz = 0;
    if(!zst_content_size(zpath, sz)) return false;
    fp_ = fopen(zpath.c_str(), "rb");
    if(!fp_) return false;
    dctx_ = ZSTD_createDCtx();
    if(!dctx_){ close(); return false; }
    in_.resize(ZSTD_DStreamInSize());
    z_ = true; size_ = sz;
    return true;
}

bool Reader::open(const std::string& p){
    // 압축 커밋(평문 unlink)과 겹치면 평문 open 이 실패할 수 있어 한 번 더 본다.
    for(int attempt = 0; attempt < 2; attempt++){
        close();
        fp_ = fopen(p.c_str(), "rb");
        if(fp_){
            struct stat st{};
            if(fstat(fileno(fp_), &st) != 0 || !S_ISREG(st.st_mode)){ close(); return false; }
            size_ = (uint64_t)st.st_size;
            return true;
        }
        if(open_zst(p + ZST)) return true;
    }
    return false;
}

size_t Reader::read(void* buf, size_t n){
    if(!fp_ || err_ || n == 0) return 0;
    if(!z_){
        size_t r = fread(buf, 1, n, fp_);
        if(r == 0 && ferror(fp_)) err_ = true;
        return r;
    }
    ZSTD_outBuffer out{buf, n, 0};
    while(out.pos < out.size){
        if(in_pos_ == in_len_ && !in_eof_){
            in_len_ = fread(in_.data(), 1, in_.size(), fp_);
            in_pos_ = 0;
            if(in_len_ == 0){ in_eof_ = true; if(ferror(fp_)){ err_ = true; break; } }
        }
        ZSTD_inBuffer ib{in_.data(), in_len_, in_pos_};
        const size_t before = out.pos, in_before = in_pos_;
        const size_t r = ZSTD_decompressStream(dctx_, &out, &ib);
        in_pos_ = ib.pos;
        if(ZSTD_isError(r)){ err_ = true; break; }
        if(r == 0) frame_end_ = true;                                  // 프레임 경계
        else if(out.pos != before || in_pos_ != in_before) frame_end_ = false;
        if(in_eof_ && in_pos_ == in_len_ && out.pos == before){
            if(!frame_end_) err_ = true;     // 프레임이 끝나기 전에 입력이 끊김
            break;
        }
    }
    return out.pos;
}

bool Reader::skip(uint64_t n){
    if(!fp_) return false;
    if(!z_) return fseeko(fp_, (off_t)n, SEEK_CUR) == 0;
    std::vector<uint8_t> tmp(1 << 20);
    while(n > 0){
        size_t want = (size_t)std::min<uint64_t>(n, tmp.size());
        size_t got = read(tmp.data(), want);
        if(got == 0) return false;
        n -= got;
    }
    return true;
}

bool read_all(const std::string& p, std::string& out){
    Reader r;
    if(!r.open(p)) return false;
    char buf[65536]; size_t n;
    while((n = r.read(buf, sizeof(buf))) > 0) out.append(buf, n);
    return !r.error();
}

// ── 압축 ─────────────────────────────────────────────────────────────────
Result compress_file(const std::string& path, int level, double max_ratio,
                     const std::atomic<bool>* stop){
    auto stopped = [&]{ return stop && stop->load(); };
    struct stat st0{};
    if(!is_reg(path, &st0) || st0.st_size == 0) return Result::SKIP;
    const uint64_t raw_sz = (uint64_t)st0.st_size;
    const std::string zpath = path + ZST;
    const std::string tmp   = tmp_path_for(zpath);

    FILE* in = fopen(path.c_str(), "rb");
    if(!in) return Result::FAIL;

    // 선행 표본: 앞 4MB 를 같은 레벨로 압축해 이득이 없으면 전체를 돌리지 않는다
    // (IQ 잡음은 거의 안 줄어든다 — 매 회차 수백 MB 를 헛압축하지 않게).
    if(raw_sz > (8u << 20)){
        std::vector<uint8_t> s(4u << 20);
        size_t n = fread(s.data(), 1, s.size(), in);
        std::vector<uint8_t> z(ZSTD_compressBound(n));
        size_t c = ZSTD_compress(z.data(), z.size(), s.data(), n, level);
        if(ZSTD_isError(c) || (double)c > (double)n * max_ratio){ fclose(in); return Result::SKIP; }
        rewind(in);
    }

    FILE* out = fopen(tmp.c_str(), "wb");
    if(!out){ fclose(in); return Result::FAIL; }
    ZSTD_CCtx* cctx = ZSTD_createCCtx();
    bool ok = cctx != nullptr;
    if(ok){
        ZSTD_CCtx_setParameter(cctx, ZSTD_c_compressionLevel, level);
        ZSTD_CCtx_setParameter(cctx, ZSTD_c_checksumFlag, 1);
        ZSTD_CCtx_setPledgedSrcSize(cctx, raw_sz);   // 헤더에 원본 크기 → 목록 크기
    }
    std::vector<uint8_t> ib(ZSTD_CStreamInSize()), ob(ZSTD_CStreamOutSize());
    uint64_t read_tot = 0, comp_tot = 0;
    while(ok){
        if(stopped()){ ok = false; break; }
        size_t n = fread(ib.data(), 1, ib.size(), in);
        if(n == 0 && ferror(in)){ ok = false; break; }
        read_tot += n;
        const bool last = (n < ib.size());
        ZSTD_EndDirective mode = last ? ZSTD_e_end : ZSTD_e_continue;
        ZSTD_inBuffer zin{ib.data(), n, 0};
        bool done = false;
        do {
            ZSTD_outBuffer zout{ob.data(), ob.size(), 0};
            size_t rem = ZSTD_compressStream2(cctx, &zout, &zin, mode);
            if(ZSTD_isError(rem)){ ok = false; break; }
            if(fwrite(ob.data(), 1, zout.pos, out) != zout.pos){ ok = false; break; }
            comp_tot += zout.pos;
            done = last ? (rem == 0) : (zin.pos == zin.size);
        } while(!done);
        if(last) break;
    }
    if(cctx) ZSTD_freeCCtx(cctx);
    fclose(in);
    ok = ok && read_tot == raw_sz;
    if(fflush(out) != 0) ok = false;
    if(ok) fsync(fileno(out));
    if(fclose(out) != 0) ok = false;
    if(!ok){ ::unlink(tmp.c_str()); return Result::FAIL; }
    if((double)comp_tot > (double)raw_sz * max_ratio){ ::unlink(tmp.c_str()); return Result::SKIP; }

    // 검증: 압축본을 끝까지 풀어 원본과 바이트 단위로 비교 (프레임 체크섬도 함께 검사됨)
    {
        Reader zr;
        FILE* a = fopen(path.c_str(), "rb");
        bool same = a && zr.open_zst(tmp) && zr.size() == raw_sz;
        std::vector<uint8_t> b1(1 << 20), b2(1 << 20);
        uint64_t cmp = 0;
        while(same){
            if(stopped()){ same = false; break; }
            size_t n1 = fread(b1.data(), 1, b1.size(), a);
            size_t got = 0;
            while(got < n1){
                size_t g = zr.read(b2.data() + got, n1 - got);
                if(g == 0) break;
                got += g;
            }
            if(got != n1 || memcmp(b1.data(), b2.data(), n1) != 0){ same = false; break; }
            cmp += n1;
            if(n1 < b1.size()) break;
        }
        if(same){ uint8_t x; same = (zr.read(&x, 1) == 0) && !zr.error() && cmp == raw_sz; }
        if(a) fclose(a);
        if(!same){
            ::unlink(tmp.c_str());
            printf("[Cold] verify FAIL %s — original kept\n", path.c_str());
            return Result::FAIL;
        }
    }

    // 커밋: 원본이 압축 도중 바뀌거나 지워졌으면 버린다.
    std::lock_guard<std::mutex> lk(g_commit_mtx);
    struct stat st1{};
    if(!is_reg(path, &st1) || st1.st_size != st0.st_size || st1.st_mtime != st0.st_mtime){
        ::unlink(tmp.c_str());
        return Result::SKIP;
    }
    struct timespec ts[2] = { st0.st_atim, st0.st_mtim };   // 목록 정렬·보관기간 판정 유지
    utimensat(AT_FDCWD, tmp.c_str(), ts, 0);
    if(rename(tmp.c_str(), zpath.c_str()) != 0){ ::unlink(tmp.c_str()); return Result::FAIL; }
    ::unlink(path.c_str());
    printf("[Cold] %s: %.1f -> %.1f MB (L%d)\n", path.c_str(),
           raw_sz / 1048576.0, comp_tot / 1048576.0, level);
    return Result::OK;
}

// ── 주기 압축 ────────────────────────────────────────────────────────────
namespace {

void list_dir(const std::string& dir, std::vector<std::string>& names, bool want_dirs){
    DIR* d = opendir(dir.c_str());
    if(!d) return;
    while(struct dirent* e = readdir(d)){
        if(e->d_name[0] == '.') continue;
        struct stat st{};
        if(stat((dir + "/" + e->d_name).c_str(), &st) != 0) continue;
        if(want_dirs ? S_ISDIR(st.st_mode) : S_ISREG(st.st_mode)) names.push_back(e->d_name);
    }
    closedir(d);
}

// 중단된 압축이 남긴 점 임시파일 정리 (1시간 넘은 것만 — 진행 중인 것은 건드리지 않음)
void sweep_tmp(const std::string& dir, time_t now){
    DIR* d = opendir(dir.c_str());
    if(!d) return;
    while(struct dirent* e = readdir(d)){
        std::string n = e->d_name;
        if(n.size() < 9 || n[0] != '.' || !ends_with(n, ".zst.tmp")) continue;
        std::string p = dir + "/" + n;
        struct stat st{};
        if(stat(p.c_str(), &st) == 0 && S_ISREG(st.st_mode) && st.st_mtime + 3600 < now)
            ::unlink(p.c_str());
    }
    closedir(d);
}

void today_kst(char out[9]){
    time_t t = time(nullptr) + 9 * 3600;
    struct tm g{}; gmtime_r(&t, &g);
    snprintf(out, 9, "%04d%02d%02d", g.tm_year + 1900, g.tm_mon + 1, g.tm_mday);
}

bool is_date8(const std::string& s){
    if(s.size() != 8) return false;
    for(char c : s) if(c < '0' || c > '9') return false;
    return true;
}

void compact_pass(const std::atomic<bool>& stop){
    const char* home = getenv("HOME");
    if(!home) return;
    const std::string bewe = std::string(home) + "/BEWE";
    const time_t now = time(nullptr);
    char today[9]; today_kst(today);
    int n_ok = 0, n_skip = 0, n_fail = 0;
    auto run = [&](const std::string& p, int level, double ratio){
        if(stop.load()) return;
        switch(compress_file(p, level, ratio, &stop)){
            case Result::OK:   n_ok++;   break;
            case Result::SKIP: n_skip++; break;
            case Result::FAIL: n_fail++; break;
        }
    };
    auto old_enough = [&](const std::string& p, time_t age){
        struct stat st{};
        return stat(p.c_str(), &st) == 0 && st.st_mtime + age < now;
    };

    // 1) 모듈 일 단위 .dat (오늘 KST 제외) + archive/<date>/<stn>.jsonl
    {
        const std::string mroot = bewe + "/modules";
        std::vector<std::string> mods; list_dir(mroot, mods, true);
        for(auto& m : mods){
            if(stop.load()) return;
            const std::string md = mroot + "/" + m;
            sweep_tmp(md, now);
            std::vector<std::string> files; list_dir(md, files, false);
            const std::string pre = m + "_";
            for(auto& f : files){
                // <mod>_YYYYMMDD.dat
                if(f.size() != pre.size() + 12 || f.compare(0, pre.size(), pre) != 0 ||
                   !ends_with(f, ".dat")) continue;
                std::string d8 = f.substr(pre.size(), 8);
                if(!is_date8(d8) || d8 >= today) continue;
                const std::string p = md + "/" + f;
                if(!old_enough(p, 3600)) continue;
                run(p, 19, 0.95);
            }
            const std::string ad = md + "/archive";
            std::vector<std::string> dates; list_dir(ad, dates, true);
            for(auto& d8 : dates){
                if(!is_date8(d8) || d8 >= today) continue;
                const std::string dd = ad + "/" + d8;
                sweep_tmp(dd, now);
                std::vector<std::string> js; list_dir(dd, js, false);
                for(auto& f : js){
                    if(!ends_with(f, ".jsonl")) continue;
                    const std::string p = dd + "/" + f;
                    if(!old_enough(p, 2 * 86400)) continue;   // 재push 가 올 수 있는 기간은 피한다
                    run(p, 19, 0.95);
                }
            }
        }
    }

    // 2) IQ (.sigmf-data) — DB 와 미션 아카이브, mtime 7일 초과
    const time_t IQ_AGE = 7 * 86400;
    auto iq_dir = [&](const std::string& dir){
        sweep_tmp(dir, now);
        std::vector<std::string> files; list_dir(dir, files, false);
        for(auto& f : files){
            if(stop.load()) return;
            if(!ends_with(f, ".sigmf-data")) continue;
            const std::string p = dir + "/" + f;
            if(!old_enough(p, IQ_AGE)) continue;
            run(p, 3, 0.90);
        }
    };
    const std::string db = bewe + "/DataBase";
    iq_dir(db + "/iq");
    {
        const std::string mr = db + "/missions";
        std::vector<std::string> stns; list_dir(mr, stns, true);
        for(auto& s : stns){
            std::vector<std::string> years; list_dir(mr + "/" + s, years, true);
            for(auto& y : years){
                std::vector<std::string> codes; list_dir(mr + "/" + s + "/" + y, codes, true);
                for(auto& c : codes) iq_dir(mr + "/" + s + "/" + y + "/" + c + "/iq");
            }
        }
    }
    // 3) 옛 raw v3 HIST (v4 압축기 도입 전 파일) → 기존 HIST 압축 워커에 넘긴다.
    //    v3 가 아니면 워커가 헤더만 보고 건너뛴다. 하루 지난 파일만 (라이브 기록 회피).
    if(getenv("BEWE_HIST_COMPRESS")){
        int n_hist = 0;
        auto hist_dir = [&](const std::string& dir){
            std::vector<std::string> files; list_dir(dir, files, false);
            for(auto& f : files){
                if(stop.load()) return;
                if(!ends_with(f, ".bewehist")) continue;
                const std::string p = dir + "/" + f;
                if(!old_enough(p, 86400)) continue;
                FILE* fp = fopen(p.c_str(), "rb");
                if(!fp) continue;
                char magic[4] = {}; uint16_t ver = 0;
                const bool v3 = fread(magic, 1, 4, fp) == 4 && memcmp(magic, "BWWF", 4) == 0 &&
                                fread(&ver, 1, 2, fp) == 2 && ver == 0x0003;
                fclose(fp);
                if(v3){ cold_hist_compress_enqueue(p); n_hist++; }
            }
        };
        hist_dir(db + "/hist");
        const std::string mr = db + "/missions";
        std::vector<std::string> stns; list_dir(mr, stns, true);
        for(auto& s : stns){
            std::vector<std::string> years; list_dir(mr + "/" + s, years, true);
            for(auto& y : years){
                std::vector<std::string> codes; list_dir(mr + "/" + s + "/" + y, codes, true);
                for(auto& c : codes) hist_dir(mr + "/" + s + "/" + y + "/" + c + "/hist");
            }
        }
        if(n_hist) printf("[Cold] queued %d raw v3 HIST for v4 compression\n", n_hist);
    }
    if(n_ok || n_fail)
        printf("[Cold] pass done: compressed=%d skipped=%d failed=%d\n", n_ok, n_skip, n_fail);
}

} // namespace

void compaction_thread(const std::atomic<bool>& stop){
    // 릴레이와 CPU/디스크를 다투지 않게 이 스레드만 최저 우선순위 (nice 19 + I/O idle).
    setpriority(PRIO_PROCESS, (id_t)syscall(SYS_gettid), 19);
#ifdef SYS_ioprio_set
    syscall(SYS_ioprio_set, 1 /*IOPRIO_WHO_PROCESS*/, 0, (3 << 13) /*IOPRIO_CLASS_IDLE*/);
#endif
    int wait_s = 600;   // 기동 직후 재접속 폭주를 피해 10분 뒤 첫 회차
    while(!stop.load()){
        for(int i = 0; i < wait_s && !stop.load(); i++)
            std::this_thread::sleep_for(std::chrono::seconds(1));
        if(stop.load()) break;
        compact_pass(stop);
        wait_s = 3600;
    }
}

} // namespace cold
