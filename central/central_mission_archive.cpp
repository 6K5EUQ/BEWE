// Mission File Archive
// Layout: ~/BEWE/DataBase/missions/<station>/<year>/<code>/{iq,audio,hist}/
// HOST PUSH (IQ/audio):
//   PUSH_META(transfer_id, mode, total, info)  ->  archive_dir/filename + .info
//   PUSH_DATA(offset, chunk) xN
//   PUSH_DATA(is_last=1)     -> Central close + PUSH_ACK(status=0)
// HIST: PUSH 없이 LWF_LIVE_START/STOP + FFT_FRAME 스트림 tap.
#include "central_server.hpp"
#include "../src/net_protocol.hpp"
#include "../src/sigmf.hpp"
#include "../src/long_waterfall.hpp"   // build_hist_filename_finalize
#include "cold_store.hpp"
#include <zstd.h>                      // HIST v4 블록 압축/해제
#include <cstdio>
#include <cstring>
#include <cerrno>
#include <algorithm>
#include <vector>
#include <string>
#include <unistd.h>
#include <sys/stat.h>
#include <dirent.h>
#include <cstdlib>              // getenv, atoi
#include <thread>
#include <mutex>
#include <condition_variable>
#include <deque>
#include <atomic>
#include <chrono>
#include <functional>
#include <sys/resource.h>       // setpriority (HIST 워커 저우선)
#include <sys/syscall.h>        // gettid / ioprio_set

namespace {
// stale -LIVE 판정: mtime 이 이 시간만큼 안 변하면 host stream 이 끊긴 것으로 본다.
// 30초는 너무 짧아 Wi-Fi 재접속·Central 재시작·HOST 재배포 같은 일시 단절을
// 종료로 오판했다 (실측: Central 재시작 후 기지 재접속에 15초). 3분이면 그런
// 일시 단절은 넘기고, 진짜 끊긴 파일만 닫는다.
constexpr time_t STALE_LIVE_SEC = 180;

// 파일명/경로 컴포넌트 sanitization.
// 슬래시 '/' 와 ".." 컴포넌트 차단 (디렉토리 escape 방지).
// 빈 문자열·null 입력 → false.
bool path_component_safe(const char* s, size_t maxlen){
    if(!s || !s[0]) return false;
    size_t n = strnlen(s, maxlen);
    if(n == 0 || n >= maxlen) return false;
    if(strcmp(s, ".") == 0 || strcmp(s, "..") == 0) return false;
    for(size_t i=0;i<n;i++){
        unsigned char c = (unsigned char)s[i];
        if(c == '/' || c == '\\' || c == 0) return false;
        if(c < 0x20) return false;     // 제어문자 금지
    }
    return true;
}

void mkdir_p(const std::string& p){
    if(p.empty()) return;
    std::string cur;
    cur.reserve(p.size());
    for(size_t i=0;i<p.size();i++){
        cur.push_back(p[i]);
        if(p[i] == '/' && cur.size() > 1){
            mkdir(cur.c_str(), 0755);
        }
    }
    mkdir(p.c_str(), 0755);
}

void rm_rf(const std::string& path){
    DIR* d = opendir(path.c_str());
    if(!d){ unlink(path.c_str()); return; }
    struct dirent* ent;
    while((ent = readdir(d)) != nullptr){
        const char* n = ent->d_name;
        if(!n || (n[0]=='.' && (n[1]==0 || (n[1]=='.' && n[2]==0)))) continue;
        std::string full = path + "/" + n;
        struct stat st;
        if(stat(full.c_str(), &st) != 0) continue;
        if(S_ISDIR(st.st_mode)) rm_rf(full);
        else                    unlink(full.c_str());
    }
    closedir(d);
    rmdir(path.c_str());
}

const char* subdir_name(uint8_t s){
    switch(s){
        case MFS_IQ:    return "iq";
        case MFS_AUDIO: return "audio";
        case MFS_HIST:  return "hist";
        default:        return nullptr;
    }
}
} // anonymous namespace

// ── HIST 압축 백그라운드 워커 ─────────────────────────────────────────────
// finalize(-LIVE→-HHMM rename) 직후, 완료된 raw v3 .bewehist 를 블록 zstd + footer
// index (v4) 로 압축한다. room 수신 스레드([archive_hist_on_live_stop])를 막지 않도록
// 별도 스레드에서 처리 — 580MB 파일이 Pi 에서 10~20s 걸려도 FFT ingestion 무영향.
// 실패 시 raw v3 원본을 그대로 남긴다(무손실 보장). BEWE_HIST_COMPRESS 게이트는 호출부에서.
namespace {

std::mutex               g_hc_mtx;
std::condition_variable  g_hc_cv;
// 작업 = 압축(파일 1개) 또는 HIST 세그먼트 병합. 한 스레드에서 직렬 처리 → 병합과 압축이
// 같은 파일을 동시에 만지지 않는다 (병합 중 압축 rename-over 로 옛 파일이 되살아나는 경합 제거).
std::deque<std::function<void()>> g_hc_q;
std::thread              g_hc_thr;
std::atomic<bool>        g_hc_running{false};

// v4(블록 zstd + col-delta) → raw v3 로 되돌린다. compress_hist_file 의 정확한 역변환.
// 병합 때만 쓴다 — 압축본 중간에 행을 끼워 넣을 수 없으므로, 앞부분을 일단 풀어야 한다.
static bool decompress_hist_file(const std::string& src, const std::string& dst){
    FILE* in = fopen(src.c_str(), "rb");
    if(!in) return false;
    LongWaterfall::FileHeader h{};
    if(fread(&h, 1, sizeof(h), in) != sizeof(h) ||
       memcmp(h.magic, "BWWF", 4) != 0 ||
       h.version != LongWaterfall::FILE_VERSION_ZSTD ||
       h.fft_size == 0){
        fclose(in); return false;
    }
    const LongWaterfall::V4Ext ext = LongWaterfall::v4ext(h);
    if(ext.codec != LongWaterfall::HIST_CODEC_ZSTD || ext.num_blocks == 0 ||
       ext.block_rows == 0 || ext.index_offset == 0){
        fclose(in); return false;
    }
    const uint32_t fft_size = h.fft_size;
    const bool col_delta = (ext.flags & LongWaterfall::HIST_V4_FLAG_COL_DELTA) != 0;

    std::vector<LongWaterfall::HistBlockIndex> index(ext.num_blocks);
    if(fseeko(in, (off_t)ext.index_offset, SEEK_SET) != 0 ||
       fread(index.data(), sizeof(LongWaterfall::HistBlockIndex), ext.num_blocks, in)
         != ext.num_blocks){
        fclose(in); return false;
    }

    FILE* out = fopen(dst.c_str(), "wb");
    if(!out){ fclose(in); return false; }
    LongWaterfall::FileHeader oh = h;
    oh.version = LongWaterfall::FILE_VERSION;
    memset(oh.reserved_v3, 0, sizeof(oh.reserved_v3));
    bool ok = (fwrite(&oh, 1, sizeof(oh), out) == sizeof(oh));

    std::vector<uint8_t> comp, raw((size_t)ext.block_rows * fft_size);
    for(uint32_t b = 0; b < ext.num_blocks && ok; b++){
        const auto& e = index[b];
        if(e.raw_rows == 0 || e.raw_rows > ext.block_rows){ ok = false; break; }
        const size_t want = (size_t)e.raw_rows * fft_size;
        comp.resize(e.comp_len);
        if(fseeko(in, (off_t)e.frame_offset, SEEK_SET) != 0 ||
           fread(comp.data(), 1, e.comp_len, in) != e.comp_len){ ok = false; break; }
        const size_t d = ZSTD_decompress(raw.data(), raw.size(), comp.data(), e.comp_len);
        if(ZSTD_isError(d) || d != want){ ok = false; break; }
        if(col_delta){
            for(uint32_t rr = 0; rr < e.raw_rows; rr++){
                uint8_t* r = raw.data() + (size_t)rr * fft_size;
                uint8_t acc = 0;
                for(uint32_t i = 0; i < fft_size; i++){ acc = (uint8_t)(acc + r[i]); r[i] = acc; }
            }
        }
        if(fwrite(raw.data(), 1, want, out) != want){ ok = false; break; }
    }
    fclose(in);
    fflush(out); fclose(out);
    if(!ok){ unlink(dst.c_str()); return false; }
    return true;
}

// raw v3 .bewehist → v4 (블록 zstd + index). 성공 시 원자적 rename-over.
bool compress_hist_file(const std::string& path){
    FILE* in = fopen(path.c_str(), "rb");
    if(!in) return false;
    struct stat st0{};   // rename 직전 원본이 그대로인지 대조 (삭제·교체된 파일을 되살리지 않게)
    if(fstat(fileno(in), &st0) != 0){ fclose(in); return false; }
    LongWaterfall::FileHeader h{};
    if(fread(&h, 1, sizeof(h), in) != sizeof(h) ||
       memcmp(h.magic, "BWWF", 4) != 0 ||
       h.version != LongWaterfall::FILE_VERSION ||   // 이미 v4 등은 skip
       h.fft_size == 0){
        fclose(in); return false;
    }
    const uint32_t fft_size = h.fft_size;
    if(fseek(in, 0, SEEK_END) != 0){ fclose(in); return false; }
    long endpos = ftell(in);
    if(endpos < (long)sizeof(h)){ fclose(in); return false; }
    const uint64_t body_bytes = (uint64_t)endpos - sizeof(h);
    const uint64_t num_rows   = body_bytes / fft_size;   // torn 마지막 행은 버림(가드)
    if(num_rows == 0){ fclose(in); return false; }       // 빈 파일 — 압축 안 함
    if(fseek(in, (long)sizeof(h), SEEK_SET) != 0){ fclose(in); return false; }

    const uint32_t block_rows = LongWaterfall::hist_default_block_rows(fft_size);
    const uint32_t num_blocks = (uint32_t)((num_rows + block_rows - 1) / block_rows);

    int level = 3;
    if(const char* e = getenv("BEWE_HIST_ZSTD_LEVEL")){
        int l = atoi(e); if(l >= 1 && l <= 19) level = l;
    }

    const std::string tmp = path + ".zst.tmp";
    FILE* out = fopen(tmp.c_str(), "wb");
    if(!out){ fclose(in); return false; }

    // v4 헤더 — v3 필드 그대로, version 만 교체 + reserved_v3 확장 채움.
    LongWaterfall::FileHeader vh = h;
    vh.version = LongWaterfall::FILE_VERSION_ZSTD;
    LongWaterfall::V4Ext& ext = LongWaterfall::v4ext(vh);
    ext.codec        = LongWaterfall::HIST_CODEC_ZSTD;
    ext.flags        = LongWaterfall::HIST_V4_FLAG_COL_DELTA;
    ext.block_rows   = block_rows;
    ext.num_blocks   = num_blocks;
    ext.num_rows     = num_rows;
    ext.index_offset = 0;   // 마지막에 patch

    bool ok = (fwrite(&vh, 1, sizeof(vh), out) == sizeof(vh));

    std::vector<uint8_t> rawbuf((size_t)block_rows * fft_size);
    std::vector<uint8_t> deltabuf(rawbuf.size());   // col-delta 변환본
    std::vector<uint8_t> compbuf(ZSTD_compressBound(rawbuf.size()));
    std::vector<LongWaterfall::HistBlockIndex> index;
    index.reserve(num_blocks);

    uint64_t file_off = sizeof(vh);   // out 파일 내 현재 오프셋
    for(uint32_t b = 0; b < num_blocks && ok; b++){
        const uint64_t rows_here = std::min<uint64_t>(block_rows,
                                       num_rows - (uint64_t)b * block_rows);
        const size_t raw_len = (size_t)rows_here * fft_size;
        if(fread(rawbuf.data(), 1, raw_len, in) != raw_len){ ok = false; break; }
        // col-delta: 각 행에서 d[i]=x[i]-x[i-1], d[0]=x[0] (uint8 wrap) — 압축비 개선.
        for(uint64_t rr = 0; rr < rows_here; rr++){
            const uint8_t* s = rawbuf.data()   + (size_t)rr * fft_size;
            uint8_t*       d = deltabuf.data() + (size_t)rr * fft_size;
            uint8_t prev = 0;
            for(uint32_t i = 0; i < fft_size; i++){ d[i] = (uint8_t)(s[i] - prev); prev = s[i]; }
        }
        const size_t cz = ZSTD_compress(compbuf.data(), compbuf.size(),
                                        deltabuf.data(), raw_len, level);
        if(ZSTD_isError(cz)){ ok = false; break; }
        if(fwrite(compbuf.data(), 1, cz, out) != cz){ ok = false; break; }
        LongWaterfall::HistBlockIndex e{};
        e.frame_offset = file_off;
        e.comp_len     = (uint32_t)cz;
        e.raw_rows     = (uint32_t)rows_here;
        index.push_back(e);
        file_off += cz;
    }

    const uint64_t index_off = file_off;
    if(ok){
        const size_t iw = fwrite(index.data(), sizeof(LongWaterfall::HistBlockIndex),
                                 index.size(), out);
        if(iw != index.size()) ok = false;
    }
    if(ok){
        ext.index_offset = index_off;                 // vh.reserved_v3 갱신
        fflush(out);
        if(fseek(out, 0, SEEK_SET) != 0) ok = false;
        else if(fwrite(&vh, 1, sizeof(vh), out) != sizeof(vh)) ok = false;
    }
    if(ok){
        fflush(out);
        int fd = fileno(out);
        if(fd >= 0) fsync(fd);
    }
    fclose(in);
    fclose(out);

    if(!ok){
        unlink(tmp.c_str());
        fprintf(stderr, "[Central][Archive] HIST compress FAIL %s — keep raw v3\n",
                path.c_str());
        return false;
    }
    // 대조~rename 을 cold::remove 와 직렬화 (그 사이 삭제된 파일을 되살리지 않게).
    auto clk = cold::commit_lock();
    {   // 압축 중 원본이 삭제(JOIN 삭제)·교체(병합/재기록)됐으면 결과를 버린다.
        struct stat st1{};
        if(stat(path.c_str(), &st1) != 0 || st1.st_ino != st0.st_ino || st1.st_dev != st0.st_dev ||
           st1.st_size != st0.st_size ||
           st1.st_mtim.tv_sec != st0.st_mtim.tv_sec || st1.st_mtim.tv_nsec != st0.st_mtim.tv_nsec){
            unlink(tmp.c_str());
            printf("[Central][Archive] HIST compress drop %s — source changed or removed\n", path.c_str());
            return false;
        }
    }
    if(rename(tmp.c_str(), path.c_str()) != 0){
        unlink(tmp.c_str());
        fprintf(stderr, "[Central][Archive] HIST compress rename FAIL %s errno=%d — keep raw v3\n",
                path.c_str(), errno);
        return false;
    }
    clk.unlock();
    const uint64_t raw_sz = sizeof(h) + body_bytes;
    const uint64_t new_sz = index_off + (uint64_t)index.size() * sizeof(LongWaterfall::HistBlockIndex);
    printf("[Central][Archive] HIST compress OK %s: %.1f→%.1f MB (%.2fx, %llu rows, %u blocks, L%d)\n",
           path.c_str(), raw_sz/1e6, new_sz/1e6,
           new_sz ? (double)raw_sz/(double)new_sz : 0.0,
           (unsigned long long)num_rows, num_blocks, level);
    return true;
}

void hist_compress_loop(){
    // 릴레이 recv 와 CPU/디스크를 다투지 않게 최저 우선순위 (cold::compaction_thread 와 동일).
    setpriority(PRIO_PROCESS, (id_t)syscall(SYS_gettid), 19);
#ifdef SYS_ioprio_set
    syscall(SYS_ioprio_set, 1 /*IOPRIO_WHO_PROCESS*/, 0, (3 << 13) /*IOPRIO_CLASS_IDLE*/);
#endif
    while(g_hc_running.load()){
        std::function<void()> job;
        {
            std::unique_lock<std::mutex> lk(g_hc_mtx);
            g_hc_cv.wait_for(lk, std::chrono::seconds(2), []{
                return !g_hc_running.load() || !g_hc_q.empty();
            });
            if(!g_hc_running.load()) break;
            if(g_hc_q.empty()) continue;
            job = std::move(g_hc_q.front());
            g_hc_q.pop_front();
        }
        job();
    }
}

// 워커에 작업 1개 추가. 최초 호출 시 프로세스 수명 워커를 lazy-start.
void hist_job_enqueue(std::function<void()> fn){
    std::lock_guard<std::mutex> lk(g_hc_mtx);
    if(!g_hc_running.exchange(true)){
        g_hc_thr = std::thread(hist_compress_loop);
        g_hc_thr.detach();   // Central 프로세스 수명동안 상주
    }
    g_hc_q.push_back(std::move(fn));
    g_hc_cv.notify_all();
}

// finalize 훅에서 호출.
void hist_compress_enqueue(const std::string& path){
    hist_job_enqueue([path]{ compress_hist_file(path); });
}

} // anonymous namespace (HIST 압축 워커)

std::string CentralServer::archive_root() const {
    const char* home = getenv("HOME");
    std::string base = home ? std::string(home) + "/BEWE/DataBase"
                            : std::string("/tmp/BEWE/DataBase");
    return base + "/missions";
}

std::string CentralServer::archive_dir(const char* station, uint16_t year,
                                       const char* code, uint8_t subdir) const {
    const char* sub = subdir_name(subdir);
    if(!sub) return std::string();
    if(!path_component_safe(station, 64)) return std::string();
    if(!path_component_safe(code, 8))     return std::string();
    if(year < 1970 || year > 3000)        return std::string();
    char y[8]; snprintf(y, sizeof(y), "%04u", (unsigned)year);
    return archive_root() + "/" + station + "/" + y + "/" + code + "/" + sub;
}

void CentralServer::archive_wipe_mission(const char* station, uint16_t year,
                                         const char* code){
    if(!path_component_safe(station, 64)) return;
    if(!path_component_safe(code, 8))     return;
    if(year < 1970 || year > 3000)        return;
    char y[8]; snprintf(y, sizeof(y), "%04u", (unsigned)year);
    std::string dir = archive_root() + "/" + station + "/" + y + "/" + code;
    rm_rf(dir);
    printf("[Central][Archive] WIPE %s\n", dir.c_str());
}

// ── HOST → Central: PUSH_META ────────────────────────────────────────────
void CentralServer::handle_mission_file_push_meta(std::shared_ptr<HostRoom> room,
                                                   const uint8_t* payload, size_t plen,
                                                   uint16_t src_conn){
    if(plen < sizeof(PktMissionFilePushMeta)){
        printf("[Central][Archive] PUSH_META short payload=%zu < %zu\n",
               plen, sizeof(PktMissionFilePushMeta));
        return;
    }
    const auto* m = reinterpret_cast<const PktMissionFilePushMeta*>(payload);

    // key 유효성 검증
    char station[65]={}; memcpy(station, m->key.station, 64); station[64]=0;
    char code[9]={};    memcpy(code,    m->key.code,    8);  code[8]=0;
    char fname[129]={}; memcpy(fname,   m->key.filename,128); fname[128]=0;

    if(!path_component_safe(station, 64) || !path_component_safe(code, 8) ||
       !path_component_safe(fname, 128) || subdir_name(m->key.subdir) == nullptr){
        printf("[Central][Archive] PUSH_META invalid key station='%s' year=%u code='%s' subdir=%u file='%s'\n",
               station, m->key.year, code, m->key.subdir, fname);
        MissionFileKey k = m->key;
        send_push_ack(room, k, m->transfer_id, 3, 0, "invalid key");
        return;
    }

    std::string dir = archive_dir(station, m->key.year, code, m->key.subdir);
    if(dir.empty()){
        send_push_ack(room, m->key, m->transfer_id, 3, 0, "bad path");
        return;
    }
    mkdir_p(dir);

    std::string fullpath = dir + "/" + fname;

    // HOST(mux) 와 JOIN(LOCAL Upload) 스레드가 같은 map 을 쓴다
    std::lock_guard<std::mutex> xlk(room->mission_xfers_mtx);
    // 기존 transfer 있으면 닫음 (id 충돌 → 이전 transfer 폐기)
    const uint32_t xkey = ((uint32_t)src_conn << 8) | m->transfer_id;
    auto it = room->mission_xfers.find(xkey);
    if(it != room->mission_xfers.end() && it->second.fp){
        fclose(it->second.fp);
        room->mission_xfers.erase(it);
    }

    // mode==1(append) 일 때 + 기존 파일 있으면 append, 없으면 new
    // mode==0(replace) 일 때 truncate
    // 압축 보관본(.zst)만 남은 이름: 이어쓰기면 먼저 풀어 두고, 교체면 옛 압축본을 버린다.
    FILE* fp = nullptr;
    if(m->mode == 1){
        fp = cold::open_append(fullpath);
    } else {
        unlink((fullpath + cold::ZST).c_str());
        fp = fopen(fullpath.c_str(), "wb");
    }
    if(!fp){
        printf("[Central][Archive] PUSH_META fopen FAIL '%s' errno=%d (%s)\n",
               fullpath.c_str(), errno, strerror(errno));
        send_push_ack(room, m->key, m->transfer_id, 1, 0, strerror(errno));
        return;
    }

    MissionFileTransfer xf;
    xf.key = m->key;
    xf.fp = fp;
    xf.written_bytes = 0;
    xf.archive_path = fullpath;
    xf.info_data.assign(m->info_data, strnlen(m->info_data, sizeof(m->info_data)));
    auto ins = room->mission_xfers.emplace(xkey, std::move(xf));

    // info sidecar 즉시 작성 (있으면)
    if(!ins.first->second.info_data.empty()){
        FILE* fi = fopen(SigMF::sidecar_path(fullpath).c_str(), "w");
        if(fi){
            const auto& s = ins.first->second.info_data;
            fwrite(s.data(), 1, s.size(), fi);
            fclose(fi);
        }
    }

    printf("[Central][Archive] PUSH_META xfer=%u mode=%u total=%lu → %s\n",
           m->transfer_id, m->mode, (unsigned long)m->total_bytes, fullpath.c_str());
}

// ── HOST → Central: PUSH_DATA ────────────────────────────────────────────
void CentralServer::handle_mission_file_push_data(std::shared_ptr<HostRoom> room,
                                                   const uint8_t* payload, size_t plen,
                                                   uint16_t src_conn){
    if(plen < sizeof(PktMissionFilePushData)) return;
    const auto* d = reinterpret_cast<const PktMissionFilePushData*>(payload);
    const uint8_t* raw = payload + sizeof(PktMissionFilePushData);
    size_t raw_avail = plen - sizeof(PktMissionFilePushData);
    if(d->chunk_bytes > raw_avail){
        printf("[Central][Archive] PUSH_DATA truncated xfer=%u chunk=%u avail=%zu\n",
               d->transfer_id, d->chunk_bytes, raw_avail);
        return;
    }

    std::unique_lock<std::mutex> xlk(room->mission_xfers_mtx);
    auto it = room->mission_xfers.find(((uint32_t)src_conn << 8) | d->transfer_id);
    if(it == room->mission_xfers.end() || !it->second.fp){
        printf("[Central][Archive] PUSH_DATA unknown xfer=%u (no META)\n", d->transfer_id);
        return;
    }
    auto& xf = it->second;

    // offset 위치로 seek 후 write. append 모드라도 fseek 가능.
    if(fseeko(xf.fp, (off_t)d->offset, SEEK_SET) != 0){
        printf("[Central][Archive] PUSH_DATA seek FAIL xfer=%u offset=%lu errno=%d\n",
               d->transfer_id, (unsigned long)d->offset, errno);
        send_push_ack(room, xf.key, d->transfer_id, 1, xf.written_bytes, "seek failed");
        fclose(xf.fp); xf.fp = nullptr;
        room->mission_xfers.erase(it);
        return;
    }
    if(d->chunk_bytes > 0){
        size_t w = fwrite(raw, 1, d->chunk_bytes, xf.fp);
        if(w != d->chunk_bytes){
            printf("[Central][Archive] PUSH_DATA write short xfer=%u want=%u got=%zu\n",
                   d->transfer_id, d->chunk_bytes, w);
            send_push_ack(room, xf.key, d->transfer_id, 1, xf.written_bytes, "short write");
            fclose(xf.fp); xf.fp = nullptr;
            room->mission_xfers.erase(it);
            return;
        }
        xf.written_bytes += w;
    }

    if(d->is_last){
        fflush(xf.fp);
        fclose(xf.fp); xf.fp = nullptr;
        // 디스크 commit 후 ack
        struct stat st{}; uint64_t disk_bytes = 0;
        if(stat(xf.archive_path.c_str(), &st) == 0) disk_bytes = (uint64_t)st.st_size;
        printf("[Central][Archive] PUSH_DATA last xfer=%u written=%lu disk=%lu → ACK\n",
               d->transfer_id, (unsigned long)xf.written_bytes, (unsigned long)disk_bytes);
        send_push_ack(room, xf.key, d->transfer_id, 0, disk_bytes, "");
        // HIST 복구 세그먼트면 바로 앞 파일과 이어붙여 한 파일로 되돌린다.
        // (ACK 뒤에 한다 — 병합이 실패해도 HOST 는 업로드 성공으로 알고, 그 조각은
        //  독립 파일로 남아 데이터는 보존된다.)
        const bool is_hist = (xf.key.subdir == MFS_HIST);
        const std::string merged_src = xf.archive_path;
        room->mission_xfers.erase(it);
        xlk.unlock();
        // 병합(최대 시간당 파일 전체 해제·복사)은 HIST 워커에서 — host_mux_loop 를 막지 않는다.
        if(is_hist && !merged_src.empty())
            hist_job_enqueue([this, merged_src]{ merge_hist_segment(merged_src); });
        return;
    }
}

void CentralServer::send_push_ack(std::shared_ptr<HostRoom> room,
                                   const MissionFileKey& key, uint8_t transfer_id,
                                   uint8_t status, uint64_t total_bytes,
                                   const char* err){
    PktMissionFilePushAck ack{};
    ack.key = key;
    ack.transfer_id = transfer_id;
    ack.status = status;
    ack.total_bytes = total_bytes;
    if(err) strncpy(ack.error_msg, err, sizeof(ack.error_msg)-1);
    auto bewe = CentralServer::make_bewe_packet(BEWE_TYPE_MISSION_FILE_PUSH_ACK,
                                                  &ack, sizeof(ack));
    enqueue_host_send(room, 0xFFFF, CentralMuxType::DATA,
                      bewe.data(), (uint32_t)bewe.size());
}

// ── LIST_REQ ─────────────────────────────────────────────────────────────
// 스캔 후 PktMissionFileList 페이지(들) 전송. count > MAX 면 다중 page.
void CentralServer::handle_mission_file_list_req(std::shared_ptr<HostRoom> room,
                                                  std::shared_ptr<JoinEntry> requester,
                                                  const uint8_t* payload, size_t plen){
    if(plen < sizeof(PktMissionFileListReq)) return;
    const auto* r = reinterpret_cast<const PktMissionFileListReq*>(payload);
    char fstation[65]={}; memcpy(fstation, r->station, 64); fstation[64]=0;
    char fcode[9]={};     memcpy(fcode,    r->code,    8);  fcode[8]=0;
    uint16_t fyear = r->year;
    uint8_t  fsub  = r->subdir;

    std::string root = archive_root();
    std::vector<MissionFileEntry> rows;

    auto add_if = [&](const std::string& station_s, uint16_t y, const std::string& code_s,
                      uint8_t sub){
        std::string dir = archive_dir(station_s.c_str(), y, code_s.c_str(), sub);
        if(dir.empty()) return;
        DIR* d = opendir(dir.c_str());
        if(!d) return;
        struct dirent* ent;
        while((ent = readdir(d)) != nullptr){
            if(!ent->d_name || ent->d_name[0] == '.') continue;
            // stale-LIVE finalize 시 이름이 바뀌므로 소유권 있는 문자열로 받는다.
            std::string nm = ent->d_name;
            // 압축 보관본(<원본>.zst)은 원본 이름·크기로 싣는다. 평문이 있으면 그쪽만.
            std::string logical;
            const bool zst = cold::strip_zst(nm, logical);
            if(zst){
                struct stat pst;
                if(stat((dir + "/" + logical).c_str(), &pst) == 0) continue;
                nm = logical;
            }
            const char* n = nm.c_str();
            // sidecar(.info / .sigmf-meta) 는 list에서 제외
            size_t nlen = nm.size();
            if(nlen >= 5  && strcmp(n + nlen - 5,  ".info")       == 0) continue;
            if(nlen >= 11 && strcmp(n + nlen - 11, ".sigmf-meta") == 0) continue;
            std::string full = dir + "/" + n;
            struct stat st;
            if(stat((zst ? full + cold::ZST : full).c_str(), &st) != 0) continue;
            if(!S_ISREG(st.st_mode)) continue;
            if(zst){
                uint64_t lsz = 0;
                if(!cold::zst_content_size(full + cold::ZST, lsz)) continue;
                st.st_size = (off_t)lsz;
            }
            // Stale -LIVE.bewehist: mtime 이 STALE_LIVE_SEC 이상 안 변경됐으면 host stream
            // 이 끊긴 것으로 판단. 예전엔 unlink 했으나 HIST 는 Central 이 유일본이라
            // (HOST 는 업로드 후 로컬을 지운다) 삭제하면 그 시간대 기록이 영구 소실된다.
            // → HOST 의 finalize_stale_live_in_dir() 과 동일하게 mtime 을 종료시각으로 삼아
            //   -HHMM 이름으로 rename 한다. 끊긴 시점까지의 데이터는 유효하다.
            if(!zst && strstr(n, "-LIVE.bewehist")){
                time_t now = time(nullptr);
                if(st.st_mtime + STALE_LIVE_SEC < now){
                    std::string fin = LongWaterfall::build_hist_filename_finalize(
                                        std::string(n), (uint64_t)st.st_mtime);
                    if(fin != n){
                        std::string fin_full = dir + "/" + fin;
                        // 충돌 회피: 같은 이름이 이미 있으면 _2, _3 ... (HOST 와 동일 규칙)
                        std::string try_fin = fin, try_full = fin_full;
                        for(int k = 2; access(try_full.c_str(), F_OK) == 0 && k < 100; ++k){
                            auto dot = fin.rfind(".bewehist");
                            if(dot == std::string::npos) break;
                            try_fin  = fin.substr(0, dot) + "_" + std::to_string(k) + ".bewehist";
                            try_full = dir + "/" + try_fin;
                        }
                        if(rename(full.c_str(), try_full.c_str()) == 0){
                            printf("[Central][Archive] stale-LIVE finalize %s -> %s (idle %lds)\n",
                                   n, try_fin.c_str(), (long)(now - st.st_mtime));
                            std::string sc_old = SigMF::sidecar_path(full);
                            std::string sc_new = SigMF::sidecar_path(try_full);
                            if(access(sc_old.c_str(), F_OK) == 0)
                                rename(sc_old.c_str(), sc_new.c_str());
                            // 이번 LIST 응답에 최종 이름으로 싣는다.
                            nm = try_fin;  n = nm.c_str();  nlen = nm.size();
                            full = try_full;
                            if(stat(full.c_str(), &st) != 0) continue;
                            if(getenv("BEWE_HIST_COMPRESS")) hist_compress_enqueue(full);
                        } else {
                            printf("[Central][Archive] stale-LIVE rename FAIL %s -> %s errno=%d\n",
                                   n, try_fin.c_str(), errno);
                        }
                    }
                }
            }
            MissionFileEntry e{};
            strncpy(e.station, station_s.c_str(), sizeof(e.station)-1);
            e.year = y;
            e.subdir = sub;
            strncpy(e.code, code_s.c_str(), sizeof(e.code)-1);
            strncpy(e.filename, n, sizeof(e.filename)-1);
            e.size_bytes = (uint64_t)st.st_size;
            e.mtime_unix = (int64_t)st.st_mtime;
            // .info sidecar 의 "Operator:" + note 추출 — DB 탭과 동일 표시용.
            // (sidecar path, mtime) 캐시 — 5초 폴마다 전 sidecar fopen/파싱 반복 방지.
            {
                struct SideMeta { time_t mtime; std::string op, note; };
                static std::map<std::string, SideMeta> s_cache;
                static std::mutex s_cache_mtx;
                std::string sp = SigMF::sidecar_path(full);
                struct stat ss{};
                if(stat(sp.c_str(), &ss) == 0){
                    std::lock_guard<std::mutex> clk(s_cache_mtx);
                    if(s_cache.size() > 4096) s_cache.clear();
                    auto it = s_cache.find(sp);
                    if(it == s_cache.end() || it->second.mtime != ss.st_mtime){
                        SideMeta m{}; m.mtime = ss.st_mtime;
                        FILE* fi = fopen(sp.c_str(), "r");
                        if(fi){
                            char buf[1024]; size_t br = fread(buf, 1, sizeof(buf)-1, fi); buf[br]=0;
                            fclose(fi);
                            const char* p = buf;
                            while(p && *p){
                                char k[64]={}, val[128]={};
                                if(sscanf(p, "%63[^:]: %127[^\n]", k, val) >= 2){
                                    if(strcmp(k, "Operator") == 0){ m.op = val; break; }
                                }
                                const char* nl = strchr(p, '\n');
                                if(!nl) break;
                                p = nl + 1;
                            }
                            // 파일별 note (IQ=bewe:notes / 그 외=Note: 라인) — 호버 툴팁용
                            m.note = SigMF::note_from_text(std::string(buf, br));
                        }
                        it = s_cache.insert_or_assign(sp, std::move(m)).first;
                    }
                    strncpy(e.operator_name, it->second.op.c_str(),   sizeof(e.operator_name)-1);
                    strncpy(e.note,          it->second.note.c_str(), sizeof(e.note)-1);
                }
            }
            rows.push_back(e);
        }
        closedir(d);
    };

    auto enum_dir = [](const std::string& path, std::vector<std::string>& out){
        DIR* d = opendir(path.c_str());
        if(!d) return;
        struct dirent* ent;
        while((ent = readdir(d)) != nullptr){
            const char* n = ent->d_name;
            if(!n || n[0] == '.') continue;
            std::string full = path + "/" + n;
            struct stat st;
            if(stat(full.c_str(), &st) != 0) continue;
            if(S_ISDIR(st.st_mode)) out.push_back(n);
        }
        closedir(d);
    };

    // station 트리 walk: fstation 빈 → 모든 station
    std::vector<std::string> stations;
    if(fstation[0] && path_component_safe(fstation, 64)){
        stations.push_back(fstation);
    } else {
        enum_dir(root, stations);
    }
    for(auto& st_name : stations){
        std::vector<std::string> years;
        if(fyear){
            char yb[8]; snprintf(yb, sizeof(yb), "%04u", (unsigned)fyear);
            years.push_back(yb);
        } else {
            enum_dir(root + "/" + st_name, years);
        }
        for(auto& ys : years){
            uint16_t y = (uint16_t)atoi(ys.c_str());
            if(y < 1970 || y > 3000) continue;
            std::vector<std::string> codes;
            if(fcode[0] && path_component_safe(fcode, 8)){
                codes.push_back(fcode);
            } else {
                enum_dir(root + "/" + st_name + "/" + ys, codes);
            }
            for(auto& cs : codes){
                if(fsub){
                    add_if(st_name, y, cs, fsub);
                } else {
                    add_if(st_name, y, cs, MFS_IQ);
                    add_if(st_name, y, cs, MFS_AUDIO);
                    add_if(st_name, y, cs, MFS_HIST);
                }
            }
        }
    }

    printf("[Central][Archive] LIST_REQ station='%s' year=%u code='%s' sub=%u → %zu rows\n",
           fstation, fyear, fcode, fsub, rows.size());

    // 페이지 분할 전송
    size_t per_pkt = (size_t)MAX_MISSION_FILES_PER_PKT;
    size_t total = rows.size();
    size_t pages = total == 0 ? 1 : (total + per_pkt - 1) / per_pkt;
    for(size_t pg = 0; pg < pages; pg++){
        PktMissionFileList list{};
        size_t off = pg * per_pkt;
        size_t n = std::min(per_pkt, total - off);
        list.count = (uint16_t)n;
        list.is_last_page = (pg + 1 == pages) ? 1 : 0;
        for(size_t i = 0; i < n; i++) list.entries[i] = rows[off + i];
        auto bewe = CentralServer::make_bewe_packet(
            BEWE_TYPE_MISSION_FILE_LIST, &list, sizeof(list));
        requester->enqueue_ctrl(bewe.data(), bewe.size());
    }
}

// ── missions.json 저장 키 (v13.4.1) ──────────────────────────────────────
// MISSION_SYNC blob 안의 station_name (active 우선, 없으면 첫 유효 history) 을 키로 쓴다.
// room->station_id 는 "<station>_<login_id>" 라 로그인 ID 가 바뀌면 같은 기지가
// 새 항목으로 쌓인다. 이름을 못 찾으면 station_id 로 폴백 (기록 유실보다 낫다).
std::string CentralServer::mission_sync_station_key(std::shared_ptr<HostRoom> room,
                                                     const uint8_t* bewe_pkt, size_t bewe_len){
    if(bewe_len >= BEWE_HDR_SIZE + sizeof(PktMissionSync)){
        const auto* s = reinterpret_cast<const PktMissionSync*>(bewe_pkt + BEWE_HDR_SIZE);
        auto name_of = [](const MissionSyncEntry& e) -> const char* {
            return (e.valid && e.station_name[0]) ? e.station_name : nullptr;
        };
        if(s->active_valid)
            if(const char* n = name_of(s->active)) return std::string(n);
        uint16_t cnt = s->history_count;
        if(cnt > MAX_MISSION_HISTORY_PER_PKT) cnt = MAX_MISSION_HISTORY_PER_PKT;
        for(uint16_t i = 0; i < cnt; i++)
            if(const char* n = name_of(s->entries[i])) return std::string(n);
    }
    return room ? room->station_id : std::string();
}

// ── SYNC_REQ (v13.4) ─────────────────────────────────────────────────────
// JOIN 이 접속하지 않은 station 의 미션 메타(started_by/lat/lon/SDR/안테나/ACTIVE)를
// 요청한다. missions_by_station_ 에 HOST 가 보낸 MISSION_SYNC 패킷이 통째로 캐시돼
// 있으므로 그 payload 를 그대로 회신에 실어 보낸다 (재파싱 불필요).
void CentralServer::handle_mission_sync_req(std::shared_ptr<HostRoom> room,
                                             std::shared_ptr<JoinEntry> requester,
                                             const uint8_t* payload, size_t plen){
    if(plen < sizeof(PktMissionSyncReq)){
        printf("[Central][Mission] SYNC_REQ short plen=%zu\n", plen);
        return;
    }
    const auto* r = reinterpret_cast<const PktMissionSyncReq*>(payload);
    char st[65] = {}; memcpy(st, r->station, 64); st[64] = 0;
    if(!st[0]){ printf("[Central][Mission] SYNC_REQ empty station\n"); return; }

    PktMissionSyncFor out{};
    strncpy(out.station, st, sizeof(out.station) - 1);
    int scanned = 0;
    {
        std::lock_guard<std::mutex> jlk(missions_json_mtx_);
        // 캐시 키는 station 이름이 아니라 room id ("DGS-2_SW" 처럼 <station>_<host>) 이고,
        // 같은 station 이 host_name 을 바꿔 접속할 때마다 새 키가 생긴다. 즉 한 station 의
        // blob 이 여러 개 흩어져 있고, 그중 아무거나 집으면 몇 달 전 미션이 ACTIVE 로 뜬다.
        // → station_name 이 일치하는 entry 를 전부 모아 start_utc 기준 최신순으로 합성한다.
        std::vector<MissionSyncEntry> hist;
        bool have_active = false;

        auto match = [&](const MissionSyncEntry& e){
            return e.valid && strncmp(e.station_name, st, sizeof(e.station_name)) == 0;
        };
        auto push_hist = [&](const MissionSyncEntry& e){
            // 같은 (year, code) 는 최신 start_utc 하나만 남긴다.
            for(auto& h : hist){
                if(h.year == e.year && strncmp(h.code, e.code, sizeof(h.code)) == 0){
                    if(e.start_utc > h.start_utc) h = e;
                    return;
                }
            }
            hist.push_back(e);
        };

        // 그 기지 자신의 blob 이 있으면 그게 ACTIVE 여부의 유일한 근거다.
        // 남의 blob 에도 이 기지 항목이 섞여 들어오는데(다른 기지에 붙은 JOIN 이
        // 본 스냅샷), 그건 그 JOIN 이 마지막으로 본 시점의 사본이라 얼마든지
        // 낡을 수 있다. 자기 blob 은 그 기지 HOST 가 직접 갱신하므로 최신이다.
        // 이걸 구분하지 않으면 기지가 미션을 끝내도 남의 낡은 사본이 ACTIVE 를
        // 되살려, 정작 그 기지에 접속해야만 IDLE 로 정정되는 증상이 난다.
        auto own = missions_by_station_.find(st);
        const PktMissionSync* own_s = nullptr;
        if(own != missions_by_station_.end() &&
           own->second.size() >= BEWE_HDR_SIZE + sizeof(PktMissionSync))
            own_s = reinterpret_cast<const PktMissionSync*>(
                        own->second.data() + BEWE_HDR_SIZE);

        for(const auto& kv : missions_by_station_){
            if(kv.second.size() < BEWE_HDR_SIZE + sizeof(PktMissionSync)) continue;
            const auto* s = reinterpret_cast<const PktMissionSync*>(
                                kv.second.data() + BEWE_HDR_SIZE);
            scanned++;
            // ACTIVE 는 가장 늦게 시작된 것 하나만 (여러 blob 이 각자 옛 ACTIVE 를 들고 있다).
            // own_s 가 있으면 그 blob 에서만 ACTIVE 를 인정한다.
            bool active_authoritative = (own_s == nullptr) || (s == own_s);
            if(active_authoritative && s->active_valid && match(s->active) &&
               s->active.state == 1 /* Mission::State::ACTIVE */){
                if(!have_active || s->active.start_utc > out.sync.active.start_utc){
                    out.sync.active = s->active;
                    out.sync.active_valid = 1;
                    have_active = true;
                }
            }
            uint16_t n = s->history_count;
            if(n > MAX_MISSION_HISTORY_PER_PKT) n = MAX_MISSION_HISTORY_PER_PKT;
            for(uint16_t i = 0; i < n; i++)
                if(match(s->entries[i])) push_hist(s->entries[i]);
            // active 도 종료됐다면 history 로 취급 (blob 이 갱신되기 전 상태일 수 있다).
            if(s->active_valid && match(s->active) && s->active.state != 1)
                push_hist(s->active);
        }

        // ACTIVE 후보가 실제로는 이미 끝난 미션일 수 있다. 한 station 이 host_name 을
        // 바꿔 접속하면 blob 키가 새로 생기는데, 옛 키의 blob 은 그 뒤로 갱신되지 않아
        // state=1 인 채 영원히 남는다. 그래서 기지에서 미션을 끝내도 원격 조회는 옛
        // blob 을 집어 ACTIVE 로 오판했다 (HIST LIVE 는 없는데 ACTIVE 로 보이던 증상).
        // → 같은 (year, code, start_utc) 가 종료 기록으로도 존재하면 ACTIVE 를 취소한다.
        if(have_active){
            for(const auto& h : hist){
                if(h.year == out.sync.active.year &&
                   strncmp(h.code, out.sync.active.code, sizeof(h.code)) == 0 &&
                   h.start_utc == out.sync.active.start_utc &&
                   h.end_utc != 0){
                    printf("[Central][Mission] '%s' %04d/%s start=%llu — stale ACTIVE blob "
                           "(ended at %llu), treating as IDLE\n",
                           st, h.year, h.code,
                           (unsigned long long)h.start_utc,
                           (unsigned long long)h.end_utc);
                    out.sync.active = MissionSyncEntry{};
                    out.sync.active_valid = 0;
                    have_active = false;
                    break;
                }
            }
        }

        std::sort(hist.begin(), hist.end(),
                  [](const MissionSyncEntry& a, const MissionSyncEntry& b){
                      return a.start_utc > b.start_utc;
                  });
        uint16_t n = (uint16_t)std::min(hist.size(), (size_t)MAX_MISSION_HISTORY_PER_PKT);
        for(uint16_t i = 0; i < n; i++) out.sync.entries[i] = hist[i];
        out.sync.history_count = n;
        out.found = (have_active || n > 0) ? 1 : 0;
    }
    printf("[Central][Mission] SYNC_REQ station='%s' → found=%u active=%u hist=%u (scanned %d blobs)\n",
           st, out.found, out.sync.active_valid, out.sync.history_count, scanned);

    auto bewe = CentralServer::make_bewe_packet(
        BEWE_TYPE_MISSION_SYNC_FOR, &out, sizeof(out));
    requester->enqueue_ctrl(bewe.data(), bewe.size());
}

// ── DL_REQ ───────────────────────────────────────────────────────────────
void CentralServer::handle_mission_file_dl_req(std::shared_ptr<HostRoom> room,
                                                std::shared_ptr<JoinEntry> requester,
                                                const uint8_t* payload, size_t plen){
    if(plen < sizeof(PktMissionFileDlReq)) return;
    const auto* r = reinterpret_cast<const PktMissionFileDlReq*>(payload);

    char station[65]={}; memcpy(station, r->key.station, 64); station[64]=0;
    char code[9]={};    memcpy(code,    r->key.code,    8);  code[8]=0;
    char fname[129]={}; memcpy(fname,   r->key.filename,128); fname[128]=0;

    if(!path_component_safe(station, 64) || !path_component_safe(code, 8) ||
       !path_component_safe(fname, 128) || subdir_name(r->key.subdir) == nullptr){
        printf("[Central][Archive] DL_REQ invalid key\n");
        return;
    }
    std::string dir = archive_dir(station, r->key.year, code, r->key.subdir);
    if(dir.empty()) return;
    std::string full = dir + "/" + fname;
    cold::Reader rd;   // 압축 보관본(.zst)이면 풀어서 원본 바이트·크기로 보낸다
    if(!rd.open(full)){
        printf("[Central][Archive] DL_REQ open FAIL %s errno=%d\n", full.c_str(), errno);
        // 빈 응답 (chunk_bytes=0, is_first=1, is_last=1) → caller가 실패 인지
        PktMissionFileDlData head{};
        head.key = r->key;
        head.is_first = 1; head.is_last = 1;
        head.total_bytes = 0; head.offset = 0; head.chunk_bytes = 0;
        auto bewe = CentralServer::make_bewe_packet(
            BEWE_TYPE_MISSION_FILE_DL_DATA, &head, sizeof(head));
        requester->enqueue_ctrl(bewe.data(), bewe.size());
        return;
    }
    uint64_t total = rd.size();
    uint64_t start = r->start_offset;
    if(start > total) start = total;
    if(start < total && !rd.skip(start)){
        printf("[Central][Archive] DL_REQ seek FAIL %s start=%lu\n", full.c_str(), (unsigned long)start);
        // 열기 실패와 같은 빈 응답 — JOIN 이 무한 대기하지 않게
        PktMissionFileDlData head{};
        head.key = r->key;
        head.is_first = 1; head.is_last = 1;
        head.total_bytes = 0; head.offset = 0; head.chunk_bytes = 0;
        auto bewe = CentralServer::make_bewe_packet(
            BEWE_TYPE_MISSION_FILE_DL_DATA, &head, sizeof(head));
        requester->enqueue_ctrl(bewe.data(), bewe.size());
        return;
    }

    // sidecar(.sigmf-meta/.info) — start==0(처음부터 받기) 일 때만 동봉. resume 시엔 이미 받았다고 간주.
    char info[1024] = {};
    if(start == 0){
        FILE* fi = fopen(SigMF::sidecar_path(full).c_str(), "r");
        if(fi){ fread(info, 1, sizeof(info)-1, fi); fclose(fi); }
    }

    // 이미 받은 양이 현재 size 와 같거나 더 큰 경우: 빈 응답 (chunk_bytes=0, is_first/last=1)
    if(start >= total){
        PktMissionFileDlData head{};
        head.key = r->key;
        head.total_bytes = total;
        head.offset = start;
        head.chunk_bytes = 0;
        head.is_first = 1; head.is_last = 1;
        auto bewe = CentralServer::make_bewe_packet(
            BEWE_TYPE_MISSION_FILE_DL_DATA, &head, sizeof(head));
        requester->enqueue_ctrl(bewe.data(), bewe.size());
        printf("[Central][Archive] DL_REQ %s up-to-date (start=%lu total=%lu)\n",
               full.c_str(), (unsigned long)start, (unsigned long)total);
        return;
    }

    constexpr uint32_t CHUNK = 256 * 1024;  // 256 KB
    uint64_t off = start;
    bool first = true;
    while(off < total){
        uint32_t want = (uint32_t)std::min((uint64_t)CHUNK, total - off);
        PktMissionFileDlData head{};
        head.key = r->key;
        head.total_bytes = total;
        head.offset = off;
        head.chunk_bytes = want;
        head.is_first = first ? 1 : 0;
        head.is_last  = (off + want >= total) ? 1 : 0;
        if(first && start == 0) memcpy(head.info_data, info, sizeof(head.info_data));
        // BEWE 패킷에 직접 빌드 — 중간 chunk/payload 버퍼 복사 제거 (fread → 패킷 직행)
        uint32_t pkt_plen = (uint32_t)(sizeof(head) + want);
        std::vector<uint8_t> bewe(BEWE_HDR_SIZE + pkt_plen);
        memcpy(bewe.data(), "BEWE", 4);
        bewe[4] = BEWE_TYPE_MISSION_FILE_DL_DATA;
        memcpy(bewe.data()+5, &pkt_plen, 4);
        memcpy(bewe.data()+BEWE_HDR_SIZE, &head, sizeof(head));
        size_t got = 0;
        while(got < want){
            size_t g = rd.read(bewe.data()+BEWE_HDR_SIZE+sizeof(head)+got, want - got);
            if(g == 0) break;
            got += g;
        }
        if(got != want){
            printf("[Central][Archive] DL_REQ read short off=%lu want=%u got=%zu\n",
                   (unsigned long)off, want, got);
            break;
        }
        requester->enqueue_file(bewe.data(), bewe.size());
        off += want;
        first = false;
    }
    rd.close();
    printf("[Central][Archive] DL_REQ done %s start=%lu sent=%lu total=%lu\n",
           full.c_str(), (unsigned long)start, (unsigned long)(off - start),
           (unsigned long)total);
}

// ── DELETE ───────────────────────────────────────────────────────────────
void CentralServer::handle_mission_file_delete(std::shared_ptr<HostRoom> room,
                                                std::shared_ptr<JoinEntry> requester,
                                                const uint8_t* payload, size_t plen){
    (void)room; (void)requester;
    if(plen < sizeof(PktMissionFileDelete)) return;
    const auto* r = reinterpret_cast<const PktMissionFileDelete*>(payload);
    char station[65]={}; memcpy(station, r->key.station, 64); station[64]=0;
    char code[9]={};    memcpy(code,    r->key.code,    8);  code[8]=0;
    char fname[129]={}; memcpy(fname,   r->key.filename,128); fname[128]=0;
    if(!path_component_safe(station, 64) || !path_component_safe(code, 8) ||
       !path_component_safe(fname, 128) || subdir_name(r->key.subdir) == nullptr){
        printf("[Central][Archive] DELETE invalid key\n");
        return;
    }
    std::string dir = archive_dir(station, r->key.year, code, r->key.subdir);
    if(dir.empty()) return;
    std::string full = dir + "/" + fname;
    int rc1 = cold::remove(full);   // 평문 + 압축 보관본(.zst)
    int rc2 = unlink(SigMF::sidecar_path(full).c_str());
    printf("[Central][Archive] DELETE %s (file=%d info=%d)\n", full.c_str(), rc1, rc2);
}

// ── SET_NOTE: 파일별 메모를 사이드카에 기입 (IQ=bewe:notes / 그 외=Note: 라인) ──
// 클라가 다음 LIST_REQ(2초 폴링)에서 갱신된 note 를 받아 호버 툴팁 반영.
void CentralServer::handle_mission_file_set_note(std::shared_ptr<HostRoom> room,
                                                 std::shared_ptr<JoinEntry> requester,
                                                 const uint8_t* payload, size_t plen){
    (void)room; (void)requester;
    if(plen < sizeof(PktMissionFileSetNote)) return;
    const auto* r = reinterpret_cast<const PktMissionFileSetNote*>(payload);
    char station[65]={}; memcpy(station, r->key.station, 64); station[64]=0;
    char code[9]={};    memcpy(code,    r->key.code,    8);  code[8]=0;
    char fname[129]={}; memcpy(fname,   r->key.filename,128); fname[128]=0;
    char note[257]={};  memcpy(note,    r->note,        256); note[256]=0;
    if(!path_component_safe(station, 64) || !path_component_safe(code, 8) ||
       !path_component_safe(fname, 128) || subdir_name(r->key.subdir) == nullptr){
        printf("[Central][Archive] SET_NOTE invalid key\n");
        return;
    }
    std::string dir = archive_dir(station, r->key.year, code, r->key.subdir);
    if(dir.empty()) return;
    std::string full = dir + "/" + fname;
    bool ok = SigMF::update_note(full, note);
    printf("[Central][Archive] SET_NOTE %s (ok=%d, %zu chars)\n", full.c_str(), (int)ok, strlen(note));
}

// ── LWF live stream → HIST archive tap ───────────────────────────────────
void CentralServer::archive_hist_on_live_start(std::shared_ptr<HostRoom> room,
                                                const PktLwfLiveStart& ls){
    if(!room->active_mission_valid) return;  // 미션 활성 아니면 archive 안 함
    char fname[65]={}; memcpy(fname, ls.filename, 64); fname[64]=0;
    if(!path_component_safe(fname, 128)){
        printf("[Central][Archive] HIST live_start invalid filename\n");
        return;
    }
    std::string dir = archive_dir(room->active_mission_station,
                                  room->active_mission_year,
                                  room->active_mission_code, MFS_HIST);
    if(dir.empty()) return;
    mkdir_p(dir);
    std::string full = dir + "/" + fname;

    // 기존 stream이 같은 filename으로 열려있으면 닫음
    auto it = room->hist_streams.find(fname);
    if(it != room->hist_streams.end() && it->second.fp){
        fclose(it->second.fp);
        room->hist_streams.erase(it);
    }

    // 디스크에 같은 이름이 이미 있으면 접미사로 피한다. HOST 가 끊겼다 같은 분·같은 CF
    // 로 재접속하면 LIVE 파일명이 그대로 겹치는데, 그때 새 room 의 hist_streams 는 비어
    // 있어 위 close 분기를 안 타고 곧장 fopen("wb") 로 truncate 되어 그 시간대 누적분이
    // 통째로 날아간다. 접미사는 "-LIVE" 앞에 넣어야 한다 — 뒤에 붙이면
    // build_hist_filename_finalize 의 rfind("-LIVE.bewehist") 가 실패해 finalize 가
    // 이름을 그대로 반환하고, 그 파일이 "-LIVE" 인 채로 아카이브에 영구히 남는다.
    // (map key 는 원래 fname 을 유지한다 — LIVE_STOP 이 그 이름으로 찾아온다.)
    const std::string fname_s = fname;
    std::string live_full = full;
    for(int n = 2; access(live_full.c_str(), F_OK) == 0 && n < 100; ++n){
        auto pos = fname_s.rfind("-LIVE.bewehist");
        if(pos == std::string::npos) break;
        live_full = dir + "/" + fname_s.substr(0, pos) + "_" + std::to_string(n)
                  + "-LIVE.bewehist";
    }
    if(live_full != full){
        printf("[Central][Archive] HIST live_start collision, using %s\n",
               live_full.c_str());
        full = live_full;
    }

    FILE* fp = fopen(full.c_str(), "wb");
    if(!fp){
        printf("[Central][Archive] HIST live_start open FAIL %s errno=%d\n",
               full.c_str(), errno);
        return;
    }
    // FileHeader 작성 (LongWaterfall::FileHeader v3 128B와 동일 layout)
    struct __attribute__((packed)) LwfHeader128 {
        char     magic[4];          // "BWWF"
        uint16_t version;           // 0x0003
        uint32_t fft_size;
        uint64_t sample_rate_hz;
        uint64_t center_freq_hz;
        float    row_rate_hz;
        float    db_min;
        float    db_max;
        uint64_t start_utc_unix;
        float    station_lon;
        uint32_t fft_input_size;
        int32_t  utc_offset_hours;
        uint8_t  reserved_v2[6];
        char     station_name[32];
        float    station_lat;
        uint8_t  reserved_v3[28];
    } h{};
    static_assert(sizeof(LwfHeader128) == 128, "LwfHeader128 must be 128 bytes");
    memcpy(h.magic, "BWWF", 4);
    h.version = 0x0003;
    h.fft_size = ls.fft_size;
    h.sample_rate_hz = ls.sample_rate_hz;
    h.center_freq_hz = ls.center_freq_hz;
    // v13.3: Central 은 FFT_FRAME 을 행으로 기록한다 (HOST 의 5Hz max-hold flush 가 아니라
    // FFT 행마다 1행) → 헤더의 row_rate 도 FFT 행레이트여야 뷰어 시간축이 맞는다.
    // 구 HOST(필드 없음/0)면 종전 row_rate_hz 로 폴백.
    h.row_rate_hz = (ls.fft_row_rate_hz > 0.5f) ? ls.fft_row_rate_hz : ls.row_rate_hz;
    h.db_min = ls.db_min;
    h.db_max = ls.db_max;
    h.start_utc_unix = ls.start_utc_unix;
    h.station_lon = ls.station_lon;
    h.fft_input_size = ls.fft_input_size;
    h.utc_offset_hours = ls.utc_offset_hours;
    memcpy(h.station_name, ls.station_name, sizeof(h.station_name));
    h.station_lat = ls.station_lat;
    fwrite(&h, 1, sizeof(h), fp);
    fflush(fp);

    MissionHistStream st;
    st.archive_path = full;
    st.fp = fp;
    strncpy(st.station, room->active_mission_station, sizeof(st.station)-1);
    st.year = room->active_mission_year;
    strncpy(st.code, room->active_mission_code, sizeof(st.code)-1);
    st.fft_size = ls.fft_size;
    st.rows_written = 0;
    st.start_utc = ls.start_utc_unix;   // 짧은-수명 조각 판별용
    room->hist_streams.emplace(fname, std::move(st));

    printf("[Central][Archive] HIST stream OPEN %s (fft=%u, %.3fMHz)\n",
           full.c_str(), ls.fft_size, ls.center_freq_hz / 1e6);
}

// v13.3: FFT_FRAME 을 그대로 HIST 행으로 아카이브한다.
// HOST 가 같은 데이터를 FFT + LWF_LIVE_ROW 로 두 번 보내던 것을 없앴다 — 미션이 켜져
// 있으면 HOST 는 JOIN 이 없어도 FFT 를 계속 보내고, Central 이 그 스트림을 기록한다.
// 결과적으로 아카이브 시간해상도가 5Hz(max-hold 접힘) → FFT 행레이트(수십 Hz)로 올라간다.
//
// payload = PktFftFrame 헤더 + [6bit 팩 + zstd] uint8 양자화본. 디스크에는 종전과 같이
// uint8 1B/bin 으로 풀어 쓴다 → .bewehist 포맷 불변.
void CentralServer::archive_hist_on_fft(std::shared_ptr<HostRoom> room,
                                         const uint8_t* bewe_pkt, uint32_t bewe_len){
    if(room->hist_streams.empty()) return;                   // 미션 비활성 → 기록 안 함
    if(bewe_len < BEWE_HDR_SIZE + sizeof(PktFftFrame)) return;
    const auto* fh = reinterpret_cast<const PktFftFrame*>(bewe_pkt + BEWE_HDR_SIZE);

    const uint32_t flags     = fh->fft_size;
    const uint32_t fft_size  = flags & FFT_FFT_SIZE_MASK;
    const bool     quantized = (flags & FFT_FLAG_QUANT_U8) != 0;
    const bool     zstd_c    = (flags & FFT_FLAG_ZSTD)     != 0;
    const bool     u6_c      = (flags & FFT_FLAG_QUANT_U6) != 0;
    if(!quantized || fft_size == 0) return;                  // float 프레임(구버전)은 무시

    const uint8_t* body     = bewe_pkt + BEWE_HDR_SIZE + sizeof(PktFftFrame);
    uint32_t       body_len = bewe_len - BEWE_HDR_SIZE - (uint32_t)sizeof(PktFftFrame);
    const size_t   inner    = u6_c ? u6_packed_bytes(fft_size) : (size_t)fft_size;

    // 프레임당 힙할당 방지 — host_mux_loop 단일 스레드 전용 스크래치
    static thread_local std::vector<uint8_t> zbuf, row;
    row.resize(fft_size);
    const uint8_t* packed = nullptr;
    if(zstd_c){
        zbuf.resize(inner);
        size_t d = ZSTD_decompress(zbuf.data(), inner, body, body_len);
        if(ZSTD_isError(d) || d != inner) return;
        packed = zbuf.data();
    } else {
        if(body_len != inner) return;
        packed = body;
    }
    if(u6_c) u6_unpack(packed, fft_size, row.data());
    else     memcpy(row.data(), packed, fft_size);

    // 이 room 에 열려 있는 모든 hist stream 에 행 추가 (통상 1개).
    // FFT 는 padded 폭(fft_size)으로 오지만 디스크 행은 1x 폭(st.fft_size = HOST 의
    // fft_input_size)이다. pad 묶음 max-hold 로 접는다 — zero-pad 는 sinc 보간일 뿐
    // 새 정보가 없으므로 손실이 아니고, max 라 좁은 피크가 살아남는다. HOST 로컬
    // .bewehist 가 쓰는 폴딩(long_waterfall.cpp ingest_new_rows)과 같은 규칙이다.
    // CLI HOST 는 PAD=1 이라 pad=1 → 항등.
    // ── 양자화 기준 동기화 (v13.8) ────────────────────────────────────────
    // 디스크에 쓰는 uint8 은 HOST 가 [fh->power_min .. power_max] 로 양자화한 값이다.
    // 헤더의 db_min/db_max 가 그 값과 달라지면 뷰어가 엉뚱한 dB 로 역산한다.
    //  · 첫 프레임: 헤더를 프레임 기준으로 덮어쓴다 (LIVE_START 의 고정 눈금 대신).
    //  · 이후 기준이 바뀌면(오토스케일 재수렴 등): 그 파일을 닫고 새로 열게 한다.
    //    같은 파일에 두 기준의 행이 섞이면 어느 쪽으로 역산해도 절반이 틀린다.
    // 주파수·SR·FFT 변경은 HOST 가 이미 rotate 를 걸어 파일이 갈리므로, 여기 걸리는
    // 것은 사실상 수동 /rx autoscale 과 SDR 재연결 지연 트리거뿐이다.
    {
        std::vector<std::string> rotate_keys;
        for(auto& [fname, st] : room->hist_streams){
            if(!st.fp) continue;
            if(!st.q_valid){
                st.q_db_min = fh->power_min;
                st.q_db_max = fh->power_max;
                st.q_valid  = true;
                // LwfHeader128 packed layout 상 db_min=offset 30, db_max=offset 34.
                // (magic4 + version2 + fft_size4 + sr8 + cf8 + row_rate4 = 30)
                static constexpr long OFF_DB_MIN = 30;
                long cur = ftell(st.fp);
                if(cur >= 0 && fseek(st.fp, OFF_DB_MIN, SEEK_SET) == 0){
                    fwrite(&st.q_db_min, 4, 1, st.fp);
                    fwrite(&st.q_db_max, 4, 1, st.fp);
                    fseek(st.fp, cur, SEEK_SET);
                    fflush(st.fp);
                    printf("[Central][Archive] HIST quant range set %.1f/%.1f dB %s\n",
                           st.q_db_min, st.q_db_max, st.archive_path.c_str());
                }
            } else if(fh->power_min != st.q_db_min || fh->power_max != st.q_db_max){
                printf("[Central][Archive] HIST quant range changed %.1f/%.1f -> %.1f/%.1f"
                       " — rotating %s\n",
                       st.q_db_min, st.q_db_max, fh->power_min, fh->power_max,
                       st.archive_path.c_str());
                rotate_keys.push_back(fname);
            }
        }
        // 기준이 바뀐 스트림은 정상 close 경로로 닫는다 (finalize rename + 짧은조각
        // discard + zstd 압축이 전부 거기 있다). HOST 가 다음 LIVE_START 를 보내면
        // 새 파일이 열리고, 그때 첫 프레임 기준으로 헤더가 다시 박힌다.
        for(auto& k : rotate_keys){
            PktLwfLiveStop stop{};
            strncpy(stop.filename, k.c_str(), sizeof(stop.filename)-1);
            archive_hist_on_live_stop(room, stop);
        }
        if(room->hist_streams.empty()) return;
    }

    static thread_local std::vector<uint8_t> folded;
    for(auto& [fname, st] : room->hist_streams){
        if(!st.fp || !st.fft_size) continue;
        const uint8_t* out     = row.data();
        uint32_t       out_len = fft_size;
        if(st.fft_size != fft_size){
            if(fft_size % st.fft_size != 0) continue;   // 배수 아님 → 기록 불가
            const uint32_t pad = fft_size / st.fft_size;
            folded.resize(st.fft_size);
            for(uint32_t o = 0; o < st.fft_size; o++){
                const uint8_t* gp = row.data() + (size_t)o * pad;
                uint8_t mx = gp[0];
                for(uint32_t k = 1; k < pad; k++) if(gp[k] > mx) mx = gp[k];
                folded[o] = mx;
            }
            out = folded.data(); out_len = st.fft_size;
        }
        fwrite(out, 1, out_len, st.fp);
        st.rows_written++;
        // 행마다 fflush → 1Hz 게이트. close 경로가 최종 flush 를 보장하고,
        // 크래시 시 최대 1초분(행 수 개)만 stdio 버퍼에서 유실 — 허용 범위.
        time_t nowf = time(nullptr);
        if(nowf != st.last_flush){ st.last_flush = nowf; fflush(st.fp); }
    }
}

void CentralServer::archive_hist_on_live_stop(std::shared_ptr<HostRoom> room,
                                               const PktLwfLiveStop& stop, bool keep_short){
    char fname[65]={}; memcpy(fname, stop.filename, 64); fname[64]=0;
    auto it = room->hist_streams.find(fname);
    if(it == room->hist_streams.end()) return;
    if(it->second.fp){
        fflush(it->second.fp);
        fclose(it->second.fp);
        it->second.fp = nullptr;
    }
    // 조각 파일 discard — finalize 대신 버린다 (host long_waterfall.cpp 와 동일 규칙).
    //  (1) 0행 (header-only): 정각 rotate 에서 열자마자 닫힌 파일.
    //  (2) 짧은-수명 조각: 정각 rotate 로 연 파일이 스케줄 retune / Central 재연결의
    //      추가 rotate 로 정각 직후 몇십 초 만에 닫힌 파일(실측 12~77초, 예 0000-0001).
    //      종전엔 rows==0 만 잡아 몇백KB~2MB 조각이 finalize 되어 남았다.
    //  수명(open→close) 기준이라 분 경계를 넘겨 닫혀도 잡힌다. 정상 세그먼트는 수십 분+.
    bool short_stub = !keep_short &&
        LongWaterfall::hist_is_short_stub(it->second.start_utc, (uint64_t)time(nullptr));
    if(it->second.rows_written == 0 || short_stub){
        printf("[Central][Archive] HIST discard %s %s (%u rows)\n",
               it->second.rows_written == 0 ? "empty" : "short-stub",
               it->second.archive_path.c_str(), it->second.rows_written);
        unlink(it->second.archive_path.c_str());
        unlink((it->second.archive_path + ".info").c_str());
        room->hist_streams.erase(it);
        return;
    }
    // -LIVE → finalize 이름으로 rename. Host long_waterfall.cpp 와 동일 규칙.
    // UTC offset = 0 (Central wall-clock 기준; host 측 offset 도 wallclock 과 매우 가까움).
    // 기준 이름은 stop.filename 이 아니라 실제 열려있던 파일의 basename 이다 —
    // live_start 충돌회피로 "_n" 이 붙었을 수 있고, stop.filename 을 쓰면 그 접미사가
    // 사라져 다른 세그먼트의 최종 파일을 덮어쓴다.
    auto slash0 = it->second.archive_path.find_last_of('/');
    std::string base = (slash0 == std::string::npos)
                     ? it->second.archive_path
                     : it->second.archive_path.substr(slash0 + 1);
    std::string fin  = LongWaterfall::build_hist_filename_finalize(
                        base, (uint64_t)time(nullptr));
    std::string fin_path;   // 압축 대상: 성공적으로 finalize된 최종 파일
    if(fin != base){
        auto slash = it->second.archive_path.find_last_of('/');
        std::string dir2 = (slash == std::string::npos) ? ""
                         : it->second.archive_path.substr(0, slash + 1);
        std::string finalp = dir2 + fin;
        // 최종 이름이 이미 있으면 덮지 않는다 (별개 세그먼트일 수 있다).
        for(int n = 2; access(finalp.c_str(), F_OK) == 0 && n < 100; ++n){
            auto p2 = fin.rfind(".bewehist");
            if(p2 == std::string::npos) break;
            finalp = dir2 + fin.substr(0, p2) + "_" + std::to_string(n) + ".bewehist";
        }
        if(rename(it->second.archive_path.c_str(), finalp.c_str()) == 0){
            printf("[Central][Archive] HIST finalize %s -> %s\n",
                   base.c_str(), finalp.c_str());
            fin_path = finalp;
        } else {
            printf("[Central][Archive] HIST finalize rename FAIL %s -> %s errno=%d (%s)\n",
                   it->second.archive_path.c_str(), finalp.c_str(),
                   errno, strerror(errno));
        }
    } else {
        fin_path = it->second.archive_path;   // 이미 최종 이름
    }
    printf("[Central][Archive] HIST stream CLOSE %s (%u rows)\n",
           it->second.archive_path.c_str(), it->second.rows_written);
    // v13.2: 완료 파일을 백그라운드에서 블록 zstd(v4)로 압축. 게이트: BEWE_HIST_COMPRESS.
    // 실패해도 raw v3 원본 유지(무손실). LIVE 핫 경로는 무변경.
    if(!fin_path.empty() && getenv("BEWE_HIST_COMPRESS"))
        hist_compress_enqueue(fin_path);
    room->hist_streams.erase(it);
}

void CentralServer::archive_close_room(std::shared_ptr<HostRoom> room){
    // HIST: 정상 LIVE_STOP 과 같은 경로로 flush·close·finalize (0행만 버린다).
    std::vector<std::string> keys;
    for(auto& kv : room->hist_streams) keys.push_back(kv.first);
    for(auto& k : keys){
        PktLwfLiveStop stop{};
        strncpy(stop.filename, k.c_str(), sizeof(stop.filename)-1);
        archive_hist_on_live_stop(room, stop, /*keep_short=*/true);
    }
    for(auto& kv : room->hist_streams) if(kv.second.fp){ fclose(kv.second.fp); kv.second.fp = nullptr; }
    room->hist_streams.clear();
    // 미완 push: fd 만 닫는다. 받은 만큼은 디스크에 남기고(HOST 가 재전송하면 교체/이어쓰기),
    // ACK 는 보내지 않는다 — HOST 는 ACK 를 못 받았으니 로컬 원본을 지우지 않는다.
    std::lock_guard<std::mutex> xlk(room->mission_xfers_mtx);
    for(auto& kv : room->mission_xfers){
        if(!kv.second.fp) continue;
        fflush(kv.second.fp);
        fclose(kv.second.fp);
        kv.second.fp = nullptr;
        printf("[Central][Archive] PUSH aborted on room close xfer=%u conn=%u %s (%lu bytes)\n",
               kv.first & 0xFFu, kv.first >> 8, kv.second.archive_path.c_str(), (unsigned long)kv.second.written_bytes);
    }
    room->mission_xfers.clear();
}

// ── MISSION_SYNC.active shadow ───────────────────────────────────────────
void CentralServer::update_active_mission_shadow(std::shared_ptr<HostRoom> room,
                                                  const uint8_t* bewe_pkt, size_t bewe_len){
    if(bewe_len < BEWE_HDR_SIZE + sizeof(PktMissionSync)) {
        room->active_mission_valid = false;
        return;
    }
    const auto* m = reinterpret_cast<const PktMissionSync*>(bewe_pkt + BEWE_HDR_SIZE);
    if(!m->active_valid || m->active.valid == 0){
        if(room->active_mission_valid){
            printf("[Central][Archive] active mission CLEAR (was %04u/%s)\n",
                   room->active_mission_year, room->active_mission_code);
        }
        room->active_mission_valid = false;
        room->active_mission_year = 0;
        memset(room->active_mission_code, 0, sizeof(room->active_mission_code));
        memset(room->active_mission_station, 0, sizeof(room->active_mission_station));
        return;
    }
    room->active_mission_valid = true;
    room->active_mission_year = m->active.year;
    memcpy(room->active_mission_code,    m->active.code,         sizeof(room->active_mission_code));
    memcpy(room->active_mission_station, m->active.station_name, sizeof(room->active_mission_station));
    room->active_mission_code[sizeof(room->active_mission_code)-1] = 0;
    room->active_mission_station[sizeof(room->active_mission_station)-1] = 0;
    printf("[Central][Archive] active mission = %04u/%s @ %s\n",
           room->active_mission_year, room->active_mission_code,
           room->active_mission_station);
}


// ── HIST 정합성 조회 (v13.12) ────────────────────────────────────────────
// HOST 가 정각 finalize 직후 "그 파일 하나" 가 아카이브에 몇 행으로 들어갔는지 묻는다.
// 식별 키는 파일명이 아니라 헤더의 start_utc_unix 다 — Central 은 스트림이 일찍 끊기면
// 끝시각 기준으로 이름을 지어(예: 1800-1820) HOST 의 이름(1800-1847)과 어긋난다.
// 행수는 반드시 authoritative 값을 써야 한다: v4 는 압축 컨테이너라 (size-128)/fft 산술이
// 무의미하고 V4Ext.num_rows 만 맞다.
void CentralServer::handle_hist_stat_req(std::shared_ptr<HostRoom> room,
                                          const uint8_t* payload, size_t plen){
    if(plen < sizeof(PktHistStatReq)) return;
    const auto* q = reinterpret_cast<const PktHistStatReq*>(payload);

    // 조회 대상 기지는 요청 payload 가 아니라 "이 룸의 기지" 로 고정한다.
    // payload 의 station 을 그대로 믿으면 한 HOST 가 남의 기지 아카이브를 들여다볼 수
    // 있고(HOST 디스패치 경로엔 패킷별 권한 검사가 없다), 운용상으로도 자기가 접속한
    // 기지 것만 대조하면 된다.
    char station[65]={};
    snprintf(station, sizeof(station), "%s",
             room->active_mission_valid ? room->active_mission_station
                                        : room->station_id.c_str());
    char code[9]={};     memcpy(code, q->code, 8);

    PktHistStat rep{};
    snprintf(rep.station, sizeof(rep.station), "%s", station);
    rep.year           = q->year;
    memcpy(rep.code, q->code, sizeof(rep.code));
    rep.start_utc_unix = q->start_utc_unix;
    rep.req_id         = q->req_id;
    rep.found          = 0;

    std::string dir = archive_dir(station, (uint16_t)q->year, code, MFS_HIST);
    if(!dir.empty()){
        if(DIR* d = opendir(dir.c_str())){
            while(struct dirent* e = readdir(d)){
                const char* n = e->d_name;
                if(n[0] == '.') continue;
                const char* dot = strrchr(n, '.');
                if(!dot || strcmp(dot, ".bewehist") != 0) continue;
                std::string full = dir + "/" + n;
                FILE* fp = fopen(full.c_str(), "rb");
                if(!fp) continue;
                LongWaterfall::FileHeader h{};
                size_t rd = fread(&h, 1, sizeof(h), fp);
                fclose(fp);
                if(rd != sizeof(h)) continue;
                if(memcmp(h.magic, "BWWF", 4) != 0) continue;
                if(h.start_utc_unix != q->start_utc_unix) continue;
                // 같은 시작시각의 파일이 여러 개면(_2 등) 행수가 가장 많은 것을 답한다.
                uint64_t rows = 0;
                struct stat stt{};
                if(stat(full.c_str(), &stt) != 0) continue;
                if(h.version == LongWaterfall::FILE_VERSION_ZSTD){
                    rows = LongWaterfall::v4ext(h).num_rows;
                } else if(h.version == LongWaterfall::FILE_VERSION){
                    uint32_t w = h.fft_input_size ? h.fft_input_size : h.fft_size;
                    if(w) rows = ((uint64_t)stt.st_size - sizeof(h)) / w;
                } else {
                    continue;
                }
                if(rep.found && rows <= rep.num_rows) continue;
                rep.found       = 1;
                rep.num_rows    = rows;
                rep.size_bytes  = (uint64_t)stt.st_size;
                rep.fft_size    = h.fft_input_size ? h.fft_input_size : h.fft_size;
                rep.row_rate_hz = h.row_rate_hz;
                rep.version     = h.version;
                snprintf(rep.filename, sizeof(rep.filename), "%s", n);
            }
            closedir(d);
        }
    }

    printf("[Central][Archive] HIST_STAT %s/%04u/%s start=%llu -> found=%d rows=%llu (%s)\n",
           station, (unsigned)q->year, code,
           (unsigned long long)q->start_utc_unix, (int)rep.found,
           (unsigned long long)rep.num_rows, rep.found ? rep.filename : "-");

    auto pkt = make_bewe_packet(BEWE_TYPE_HIST_STAT, &rep, (uint32_t)sizeof(rep));
    enqueue_host_send(room, 0xFFFF, CentralMuxType::DATA,
                      pkt.data(), (uint32_t)pkt.size());
}

// ── 복구 세그먼트 병합 (v13.13.2) ────────────────────────────────────────
// HOST 가 빠진 꼬리를 별개 파일로 올리면 한 시간이 두 파일로 갈라져 보인다.
// 그래서 조각이 도착하면 바로 앞 파일과 이어붙여 하나(0100-0200)로 되돌린다.
//
// 압축본 중간에 행을 못 끼우므로, 앞 파일이 v4 면 일단 raw 로 푼 뒤 조각을 붙이고
// 다시 압축한다. 병합이 성립하려면 두 파일의 눈금이 완전히 같아야 한다 —
// 양자화 범위(db_min/max)나 행레이트가 다르면 이어붙인 뒤 어느 쪽으로 역산해도
// 절반이 틀린다. 하나라도 어긋나면 병합하지 않고 두 파일로 둔다 (안전 측).
static bool hist_geom_match(const LongWaterfall::FileHeader& a,
                            const LongWaterfall::FileHeader& b){
    return a.fft_size        == b.fft_size
        && a.fft_input_size  == b.fft_input_size
        && a.sample_rate_hz  == b.sample_rate_hz
        && a.center_freq_hz  == b.center_freq_hz
        && fabsf(a.row_rate_hz - b.row_rate_hz) < 0.01f
        && fabsf(a.db_min     - b.db_min)       < 0.01f
        && fabsf(a.db_max     - b.db_max)       < 0.01f;
}

static bool hist_read_header(const std::string& p, LongWaterfall::FileHeader& h,
                             uint64_t& rows){
    FILE* f = fopen(p.c_str(), "rb");
    if(!f) return false;
    if(fread(&h, 1, sizeof(h), f) != sizeof(h) || memcmp(h.magic, "BWWF", 4) != 0){
        fclose(f); return false;
    }
    fclose(f);
    struct stat st{};
    if(stat(p.c_str(), &st) != 0) return false;
    if(h.version == LongWaterfall::FILE_VERSION_ZSTD){
        rows = LongWaterfall::v4ext(h).num_rows;
    } else if(h.version == LongWaterfall::FILE_VERSION){
        uint32_t w = h.fft_size ? h.fft_size : h.fft_input_size;
        if(!w) return false;
        rows = ((uint64_t)st.st_size - sizeof(h)) / w;
    } else return false;
    return rows > 0;
}

void CentralServer::merge_hist_segment(const std::string& seg_path){
    LongWaterfall::FileHeader sh{}; uint64_t srows = 0;
    if(!hist_read_header(seg_path, sh, srows)) return;
    if(sh.version != LongWaterfall::FILE_VERSION) return;   // 조각은 raw 로 온다

    auto slash = seg_path.find_last_of('/');
    if(slash == std::string::npos) return;
    const std::string dir = seg_path.substr(0, slash);

    // 조각 바로 앞에서 끝나는 파일 찾기 (행수 기준 시각으로 판정)
    std::string best; LongWaterfall::FileHeader bh{}; uint64_t brows = 0;
    DIR* d = opendir(dir.c_str());
    if(!d) return;
    while(struct dirent* e = readdir(d)){
        const char* n = e->d_name;
        if(n[0] == '.') continue;
        const char* dot = strrchr(n, '.');
        if(!dot || strcmp(dot, ".bewehist") != 0) continue;
        if(strstr(n, "-LIVE.bewehist")) continue;
        std::string p = dir + "/" + n;
        if(p == seg_path) continue;
        LongWaterfall::FileHeader h{}; uint64_t rows = 0;
        if(!hist_read_header(p, h, rows)) continue;
        if(!hist_geom_match(h, sh)) continue;
        if(h.start_utc_unix >= sh.start_utc_unix) continue;
        // 이 파일이 끝나는 시각 == 조각이 시작하는 시각 이어야 한다.
        const float rr = (h.row_rate_hz > 0.5f) ? h.row_rate_hz : 5.0f;
        const int64_t end_utc = (int64_t)h.start_utc_unix + (int64_t)(rows / rr);
        const int64_t gap = (int64_t)sh.start_utc_unix - end_utc;
        if(gap < -2 || gap > 2) continue;          // 겹치거나 벌어지면 병합 불가
        if(best.empty() || h.start_utc_unix > bh.start_utc_unix){
            best = p; bh = h; brows = rows;
        }
    }
    closedir(d);
    if(best.empty()) return;

    // 앞 파일을 raw 로 확보 (v4 면 해제)
    const std::string tmp = dir + "/.merge.tmp";
    unlink(tmp.c_str());
    bool have_raw = false;
    if(bh.version == LongWaterfall::FILE_VERSION_ZSTD){
        have_raw = decompress_hist_file(best, tmp);
    } else {
        FILE* i = fopen(best.c_str(), "rb"); FILE* o = fopen(tmp.c_str(), "wb");
        if(i && o){
            std::vector<uint8_t> b(1<<20); size_t r;
            have_raw = true;
            while((r = fread(b.data(), 1, b.size(), i)) > 0)
                if(fwrite(b.data(), 1, r, o) != r){ have_raw = false; break; }
        }
        if(i) fclose(i);
        if(o) fclose(o);
    }
    if(!have_raw){
        unlink(tmp.c_str());
        printf("[Central][Archive] HIST merge: %s 준비 실패 — 두 파일 유지\n", best.c_str());
        return;
    }

    // 조각 body 를 뒤에 붙인다 (헤더 128B 건너뛰고)
    const uint32_t w = sh.fft_size ? sh.fft_size : sh.fft_input_size;
    bool ok = false;
    { FILE* o = fopen(tmp.c_str(), "ab");
      FILE* i = fopen(seg_path.c_str(), "rb");
      if(o && i && fseeko(i, (off_t)sizeof(sh), SEEK_SET) == 0){
          std::vector<uint8_t> b(1<<20); size_t r; ok = true;
          uint64_t remain = srows * w;
          while(remain > 0){
              size_t want = (size_t)std::min<uint64_t>(remain, b.size());
              r = fread(b.data(), 1, want, i);
              if(r == 0){ ok = false; break; }
              if(fwrite(b.data(), 1, r, o) != r){ ok = false; break; }
              remain -= r;
          }
      }
      if(o) fclose(o);
      if(i) fclose(i);
    }
    if(!ok){ unlink(tmp.c_str());
             printf("[Central][Archive] HIST merge append 실패 — 두 파일 유지\n"); return; }

    // 최종 이름 = 앞 파일의 시작 ~ 합쳐진 끝 (예: ..._0100-0200.bewehist)
    const uint64_t total_rows = brows + srows;
    const float rr = (bh.row_rate_hz > 0.5f) ? bh.row_rate_hz : 5.0f;
    const uint64_t end_utc = bh.start_utc_unix + (uint64_t)(total_rows / rr);
    std::string bbase = best.substr(best.find_last_of('/')+1);
    // "-HHMM.bewehist" 꼬리를 새 끝시각으로 교체
    std::string merged_name = bbase;
    {
        auto p2 = bbase.rfind('-');
        if(p2 != std::string::npos && bbase.size() >= p2 + 5){
            struct tm tmx; KST::to_tm((time_t)end_utc, tmx);
            char tail[24];
            snprintf(tail, sizeof(tail), "-%02d%02d.bewehist", tmx.tm_hour, tmx.tm_min);
            merged_name = bbase.substr(0, p2) + tail;
        }
    }
    std::string merged = dir + "/" + merged_name;

    if(rename(tmp.c_str(), merged.c_str()) != 0){
        unlink(tmp.c_str());
        printf("[Central][Archive] HIST merge rename 실패 errno=%d — 두 파일 유지\n", errno);
        return;
    }
    // 원본 두 개 제거 (병합본이 같은 이름이면 이미 대체된 것)
    if(best != merged)     unlink(best.c_str());
    if(seg_path != merged) unlink(seg_path.c_str());

    printf("[Central][Archive] HIST merge OK: %llu + %llu = %llu rows -> %s\n",
           (unsigned long long)brows, (unsigned long long)srows,
           (unsigned long long)total_rows, merged_name.c_str());

    if(getenv("BEWE_HIST_COMPRESS")) hist_compress_enqueue(merged);
}

// cold_store.cpp 의 옛 v3 HIST 일괄 압축용 (hist_compress_enqueue 는 이 파일 내부 전용)
void cold_hist_compress_enqueue(const std::string& path){ hist_compress_enqueue(path); }
