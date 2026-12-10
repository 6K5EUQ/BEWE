// ── DMR 모듈 본체: 등록, 워커 관리, 일 단위 아카이브, framework 연동 ─────────
// acars_module.cpp 구조 미러. 제어/전송은 전부 framework(module_api) 경유.
#include "dmr_module.hpp"
#include "module_api.hpp"
#include "fft_viewer.hpp"
#include "bewe_paths.hpp"
#include "kst_time.hpp"
#include "dmr_rec_codec.hpp"
#include <chrono>
#include <cstdio>
#include <cstring>
#include <sys/stat.h>
#include <sys/types.h>
#include <dirent.h>
#include <cctype>
#include <cmath>
#include <map>
#include <algorithm>
#include <vector>
#include <string>
#include <set>
#include <thread>
#include <unistd.h>

namespace dmr_mod {

std::mutex             mtx;
std::deque<DmrRecord> log;
char                   filter[64] = {};

// ── 워커 슬롯 ──────────────────────────────────────────────────────────────
struct ChWork {
    std::atomic<bool>   on{false};
    std::atomic<bool>   stop{false};
    std::atomic<size_t> rp{0};
    std::thread         thr;
};
static ChWork g_w[MAX_CHANNELS];
static std::mutex g_mgmt;
std::atomic<size_t>& worker_rp(int ch){ return g_w[ch].rp; }
bool worker_stop_req(int ch){ return g_w[ch].stop.load(std::memory_order_relaxed); }
void worker_natural_exit(FFTViewer& v, int ch){
    g_w[ch].on.store(false);
    if(!bewe_mod_sdr_down(v)) bewe_mod_host_mask_clear(v, "dmr", ch);
}

static bool host_start(FFTViewer& v, int ch){
    if(ch<0 || ch>=MAX_CHANNELS) return false;
    std::lock_guard<std::mutex> lk(g_mgmt);
    ChWork& w = g_w[ch];
    if(!w.on.load() && w.thr.joinable()) w.thr.join();
    if(w.on.load()) return true;
    if(!v.channels[ch].filter_active) return false;
    // decode 는 IQ 직접 탭 + 자체 4FSK 판별 → 채널 audio 모드(NONE/AM/FM) 무관하게 동작
    w.stop.store(false);
    w.on.store(true);
    w.thr = std::thread(worker, std::ref(v), ch);
    return true;
}
static void dmr_dedup_reset(int ch);   // 정의는 g_last 선언 뒤
static void host_stop(FFTViewer& v, int ch){
    (void)v;
    if(ch<0 || ch>=MAX_CHANNELS) return;
    std::lock_guard<std::mutex> lk(g_mgmt);
    ChWork& w = g_w[ch];
    if(w.on.load()){
        w.stop.store(true);
        if(w.thr.joinable()) w.thr.join();
        w.on.store(false);
    } else if(w.thr.joinable()) w.thr.join();
    dmr_dedup_reset(ch);   // 재시작 워커가 stale 키 상속 → 첫 레코드 억제 방지
}
static void on_ch_stop(FFTViewer& v, int ch){
    if((bewe_mod_host_mask("dmr")>>ch)&1){
        host_stop(v, ch);
        bewe_mod_host_mask_clear(v, "dmr", ch);
    }
}

// ── 로그 (dedup) ────────────────────────────────────────────────────────────
void append_log(const DmrRecord& m){
#ifdef BEWE_HEADLESS
    (void)m; return;  // CLI: 뷰 없음 — 표시 로그 RAM 미적재 (JOIN 은 Central 히스토리로 시드)
#endif
    std::lock_guard<std::mutex> lk(mtx);
    int n = (int)log.size();
    for(int i=n-1; i>=0 && i>=n-64; i--){
        if(log[i].t_ms==m.t_ms && log[i].src_id==m.src_id && log[i].dst_id==m.dst_id &&
           log[i].csbko==m.csbko && log[i].flco==m.flco) return;
    }
    if(n >= LOG_MAX) log.erase(log.begin());
    log.push_back(m);
}

// station_id ("DGS-2_DGS-2") → 표시명 ("DGS-2")
static void station_disp(const char* sid, char* out, size_t cap){
    size_t o=0;
    for(const char* p=sid; *p && *p!='_' && o+1<cap; ++p) out[o++]=*p;
    if(o==0 && cap>5){ strncpy(out,"LOCAL",cap); out[cap-1]=0; return; }
    out[o]=0;
}

// ── 호스트 일 단위 JSONL 아카이브 ──────────────────────────────────────────
static std::string store_dir(){ return bewe_mod_store_dir("dmr"); }   // modules/dmr/<기지> — rec 일자 폴더도 여기
static void mkdirs(const std::string& path){
    std::string p;
    for(size_t i=0;i<path.size();i++){ p += path[i];
        if(path[i]=='/' && p.size()>1) mkdir(p.c_str(), 0755); }
    mkdir(path.c_str(), 0755);
}
static void kst_date_of(int64_t t_ms, char out[9]){
    struct tm tmv{}; KST::to_tm((time_t)(t_ms/1000), tmv);
    snprintf(out, 9, "%04d%02d%02d", tmv.tm_year+1900, tmv.tm_mon+1, tmv.tm_mday);
}
static std::string store_path_today(){
    int64_t now = (int64_t)std::chrono::duration_cast<std::chrono::milliseconds>(
                      std::chrono::system_clock::now().time_since_epoch()).count();
    char d[9]; kst_date_of(now, d);
    return store_dir() + "/dmr_" + d + ".jsonl";
}
// 핸들 캐시: 레코드마다 mkdir/fopen/fclose 하지 않고 열어 둔 채 날짜 롤오버 때만 reopen.
static std::mutex g_store_mtx; static FILE* g_store_f=nullptr; static std::string g_store_path;
void store_append(const DmrRecord& m){
    static bool dir_made=false;
    FILE*& f=g_store_f; std::string& cur_path=g_store_path;
    std::lock_guard<std::mutex> lk(g_store_mtx);
    if(!dir_made){ mkdirs(store_dir()); dir_made=true; }
    char d[9]; kst_date_of(m.t_ms, d);
    std::string path = store_dir() + "/dmr_" + d + ".jsonl";
    if(f && path!=cur_path){ fclose(f); f=nullptr; }
    if(!f){ f=fopen(path.c_str(),"ab"); if(!f) return; cur_path=path; }
    fprintf(f,
        "{\"t\":%lld,\"ch\":%d,\"f\":%.4f,\"crc\":%d,\"sl\":%d,\"cc\":%d,"
        "\"dt\":%d,\"flco\":%d,\"csbko\":%d,\"src\":%u,\"dst\":%u,\"ct\":%d,\"v\":%d,\"e\":%d,\"rid\":%llu",
        (long long)m.t_ms, m.ch, m.freq, m.crc_ok?1:0, m.slot, m.color_code,
        m.data_type, m.flco, m.csbko, m.src_id, m.dst_id, m.call_type, m.is_voice?1:0, m.enc?1:0,
        (unsigned long long)m.rec_id);
    // 확장 필드: 값 있을 때만 (구 파일·구 파서와 호환)
    if(m.fid>=0)    fprintf(f,",\"fid\":%d",m.fid);
    if(m.svc>=0)    fprintf(f,",\"so\":%d",m.svc);
    if(m.alg>=0)    fprintf(f,",\"alg\":%d",m.alg);
    if(m.key>=0)    fprintf(f,",\"key\":%d",m.key);
    if(m.dpf>=0)    fprintf(f,",\"dpf\":%d",m.dpf);
    if(m.sap>=0)    fprintf(f,",\"sap\":%d",m.sap);
    if(m.blocks>=0) fprintf(f,",\"bf\":%d",m.blocks);
    if(m.has_raw){  fprintf(f,",\"raw\":\""); for(int i=0;i<10;i++) fprintf(f,"%02X",m.raw[i]); fprintf(f,"\""); }
    if(m.vframes>0) fprintf(f,",\"vf\":%d,\"q\":%.2f,\"sig\":%.1f",m.vframes,m.ambe_err,m.sig_db);
    if(m.vframes>0 && m.snr_db>-900.f) fprintf(f,",\"snr\":%.1f",m.snr_db);
    fprintf(f,"}\n");
    fflush(f);
}
bool store_read_today(std::string& out){
    out.clear();
    FILE* f = fopen(store_path_today().c_str(), "rb");
    if(!f) return false;
    char buf[8192]; size_t n;
    while((n=fread(buf,1,sizeof(buf),f))>0) out.append(buf,n);
    fclose(f); return true;
}
static bool jget_ll(const char* l, const char* key, long long& v){
    const char* p=strstr(l,key); if(!p) return false; v=atoll(p+strlen(key)); return true; }
void store_parse_jsonl(const char* data, size_t n, std::vector<DmrRecord>& out){
    size_t i=0; std::string line;
    while(i<n){
        size_t e=i; while(e<n && data[e]!='\n') e++;
        line.assign(data+i, e-i); i=e+1;
        if(line.size()<10) continue;
        const char* l=line.c_str(); DmrRecord m{}; long long t;
        if(jget_ll(l,"\"t\":",t)) m.t_ms=t;
        if(jget_ll(l,"\"ch\":",t)) m.ch=(int)t;
        { const char* p=strstr(l,"\"f\":"); if(p) m.freq=(float)atof(p+4); }
        if(jget_ll(l,"\"crc\":",t)) m.crc_ok=t!=0;
        if(jget_ll(l,"\"sl\":",t)) m.slot=(int)t;
        if(jget_ll(l,"\"cc\":",t)) m.color_code=(int)t;
        if(jget_ll(l,"\"dt\":",t)) m.data_type=(int)t;
        if(jget_ll(l,"\"flco\":",t)) m.flco=(int)t;
        if(jget_ll(l,"\"csbko\":",t)) m.csbko=(int)t;
        if(jget_ll(l,"\"src\":",t)) m.src_id=(uint32_t)t;
        if(jget_ll(l,"\"dst\":",t)) m.dst_id=(uint32_t)t;
        if(jget_ll(l,"\"ct\":",t)) m.call_type=(int)t;
        if(jget_ll(l,"\"v\":",t)) m.is_voice=t!=0;
        if(jget_ll(l,"\"e\":",t)) m.enc=t!=0;
        if(jget_ll(l,"\"rid\":",t)) m.rec_id=(uint64_t)t;
        if(jget_ll(l,"\"fid\":",t)) m.fid=(int)t;
        if(jget_ll(l,"\"so\":",t))  m.svc=(int)t;
        if(jget_ll(l,"\"alg\":",t)) m.alg=(int)t;
        if(jget_ll(l,"\"key\":",t)) m.key=(int)t;
        if(jget_ll(l,"\"dpf\":",t)) m.dpf=(int)t;
        if(jget_ll(l,"\"sap\":",t)) m.sap=(int)t;
        if(jget_ll(l,"\"bf\":",t))  m.blocks=(int)t;
        if(const char* p=strstr(l,"\"raw\":\"")){ p+=7;
            int i=0; for(; i<10 && isxdigit((unsigned char)p[2*i]) && isxdigit((unsigned char)p[2*i+1]); i++){
                char hx[3]={p[2*i],p[2*i+1],0}; m.raw[i]=(uint8_t)strtoul(hx,nullptr,16); }
            m.has_raw = i==10; }
        if(jget_ll(l,"\"vf\":",t))  m.vframes=(int)t;
        { const char* p=strstr(l,"\"q\":");   if(p) m.ambe_err=(float)atof(p+4); }
        { const char* p=strstr(l,"\"sig\":"); if(p) m.sig_db=(float)atof(p+6); }
        { const char* p=strstr(l,"\"snr\":"); if(p) m.snr_db=(float)atof(p+6); }
        out.push_back(m);
    }
}

// ── HOST: 워커 → 스탬프 + 콜병합 dedup + 아카이브 + framework emit ───────────
// DMR 은 동일 CSBK/콜 정보가 ~60ms 마다 반복 → key 변경 또는 heartbeat 시만 방출.
static constexpr int64_t DEDUP_REFRESH_MS = 10000;
struct LastKey { uint64_t key=~0ull; int64_t t=0; };
static LastKey g_last[MAX_CHANNELS];
static void dmr_dedup_reset(int ch){ if(ch>=0 && ch<MAX_CHANNELS) g_last[ch]=LastKey{}; }
static std::string find_rec_file(uint64_t rec_id);
void host_emit(FFTViewer& v, DmrRecord m){
    // 음성 오류율 3 이상(패널 빨간 점) 통화는 못 알아듣는 잡음 디코드 → 녹음·기록 모두 남기지 않는다
    if(m.vframes>0 && m.rec_id && m.ambe_err>=3.f){
        for(std::string fp; !(fp=find_rec_file(m.rec_id)).empty(); ) if(::remove(fp.c_str())!=0) break;
        return;
    }
    if(m.ch>=0 && m.ch<MAX_CHANNELS && v.channels[m.ch].filter_active)
        m.freq = (v.channels[m.ch].s + v.channels[m.ch].e)/2.0f;
    m.t_ms = (int64_t)std::chrono::duration_cast<std::chrono::milliseconds>(
                 std::chrono::system_clock::now().time_since_epoch()).count();
    // 콜병합: 같은 {dt,cc,csbko,flco,src,dst} 반복은 10초마다 1회만.
    // 6필드(src24+dst24+csbko6+flco6+cc4+dt4=68bit)를 64bit 비트자리에 담으면 겹쳐
    // 충돌하므로(실레코드 억제 버그) hash-combine 으로 섞는다.
    auto mix=[](uint64_t h, uint64_t x){ return h ^ (x + 0x9e3779b97f4a7c15ULL + (h<<6) + (h>>2)); };
    uint64_t key=0;
    key=mix(key,(uint32_t)m.src_id);     key=mix(key,(uint32_t)m.dst_id);
    key=mix(key,m.csbko&0x3F);           key=mix(key,m.flco&0x3F);
    key=mix(key,m.color_code&0xF);       key=mix(key,m.data_type&0xF);
    if(m.ch>=0 && m.ch<MAX_CHANNELS && m.vframes==0){   // 통화 종료 요약은 통화당 1건 → dedup 제외
        LastKey& lk=g_last[m.ch];
        if(lk.key==key && (m.t_ms-lk.t)<DEDUP_REFRESH_MS) return;
        lk.key=key; lk.t=m.t_ms;
    }
    store_append(m);
    DmrWireMsg3 w; dmr_msg_to_wire(m, w);
    if(m.vframes>0 && m.rec_id){
        // 통화 요약: 다른 기지가 같은 통화(같은 슬롯·src·dst, ±3 kHz, 시작 ±1.5초)를 더 좋게 받았으면
        // Central 이 이쪽을 버리고 on_drop 으로 알려 온다. 음성 오류율이 먼저, 비슷하면(0.05 단위) SNR.
        BeweDedup dd{};
        uint64_t k=0; k=mix(k,(uint32_t)m.slot); k=mix(k,(uint32_t)m.src_id); k=mix(k,(uint32_t)m.dst_id);
        dd.key=(uint32_t)(k^(k>>32)); dd.tol_hz=3000; dd.win_ms=1500; dd.hold_ms=5000;
        dd.f_hz=(double)m.freq*1e6; dd.t_ms=(int64_t)m.rec_id; dd.ref=m.rec_id;
        dd.score=-std::round(m.ambe_err*20.f)*100.f + m.snr_db;
        bewe_mod_emit_dedup(v, "dmr", &w, sizeof(w), dd);
        return;
    }
    bewe_mod_emit(v, "dmr", &w, sizeof(w));
}


// ── framework 데이터 수신 (라이브 + 히스토리 공용) ──────────────────────────
static void on_data(FFTViewer& v, const char* station, const uint8_t* d, size_t n){
    (void)v;
    if(n < sizeof(DmrWireMsg)) return;   // 구 HOST(확장부 없음)도 수용
    DmrRecord m; dmr_wire_to_msg(d, n, m);
    bewe_mod_stat_bump("dmr", station, m.ch, m.t_ms);   // DEMOD 패널 Rate 갱신 (ais/acars/wifi 동일)
    station_disp(station, m.station, sizeof(m.station));
    strncpy(m.station_id, station, sizeof(m.station_id)-1);   // raw id (WAV 페치 라우팅)
    append_log(m);
}

// ── 과거조회(Hist): 라이브 log 대피/복원 + 과거 JSONL 오버레이 ──────────────
static std::deque<DmrRecord> g_stash;   // Hist 진입 시 라이브 log 대피 버퍼
static void log_stash(){
    std::lock_guard<std::mutex> lk(mtx);
    g_stash = std::move(log); log.clear();   // move: 이전 잔여 버퍼 폐기
}
static void log_restore(){
    std::lock_guard<std::mutex> lk(mtx);
    log = std::move(g_stash); g_stash.clear();
}
// 과거 날짜 아카이브 기지별 JSONL 1개 → 파싱·기지명 태그·시간순 병합 (기지 수만큼 호출)
static void on_hist_file(const char* station, const char* data, size_t n){
    std::vector<DmrRecord> parsed;
    store_parse_jsonl(data, n, parsed);
    for(auto& m : parsed){
        strncpy(m.station, station, sizeof(m.station)-1); m.station[sizeof(m.station)-1]=0;
        strncpy(m.station_id, station, sizeof(m.station_id)-1);   // 표시명 그대로 — Central 이 보관본을 표시명 폴더로 찾는다
    }
    std::lock_guard<std::mutex> lk(mtx);
    log.insert(log.end(), parsed.begin(), parsed.end());
    std::stable_sort(log.begin(), log.end(),
                     [](const DmrRecord& a, const DmrRecord& b){ return a.t_ms < b.t_ms; });
    if((int)log.size() > LOG_MAX) log.erase(log.begin(), log.end()-LOG_MAX);
}

#ifndef BEWE_HEADLESS
void local_load_today(FFTViewer& v){
    (void)v;
    std::string body;
    if(!store_read_today(body)) return;
    std::vector<DmrRecord> parsed;
    store_parse_jsonl(body.data(), body.size(), parsed);
    for(auto& m : parsed) strncpy(m.station, "LOCAL", sizeof(m.station)-1);
    std::lock_guard<std::mutex> lk(mtx);
    if(!parsed.empty()) log.assign(parsed.begin(), parsed.end());
    if((int)log.size() > LOG_MAX) log.erase(log.begin(), log.end()-LOG_MAX);
}
#endif

// ── 통화 녹음: 일자 폴더 + 온디맨드 페치 ───────────────────────────────────────
static std::string rec_tmp_dir(){ return BEWEPaths::data_dir() + "/tmp/dmr_rec"; }

static std::string day_ymd_of_ms(int64_t t_ms){
    char d[11]; time_t t=(time_t)(t_ms/1000); struct tm tv; KST::to_tm(t, tv);
    snprintf(d,sizeof(d),"%04d-%02d-%02d",tv.tm_year+1900,tv.tm_mon+1,tv.tm_mday);
    return d;
}
std::string rec_day_dir_path(int64_t t_ms){ return store_dir() + "/" + day_ymd_of_ms(t_ms); }
std::string rec_day_dir_ms(int64_t t_ms){
    mkdirs(store_dir());
    std::string d = rec_day_dir_path(t_ms); mkdir(d.c_str(),0755); return d;
}

// 파일명이 dmr_<rec_id>_ 로 시작하는 파일 (확장자 .opus/.wav 무관)
static std::string find_rec_file(uint64_t rec_id){
    char pref[48]; int pl=snprintf(pref,sizeof(pref),"dmr_%llu_",(unsigned long long)rec_id);
    const std::string dir = rec_day_dir_path((int64_t)rec_id);
    DIR* dp=opendir(dir.c_str()); if(!dp) return "";
    struct dirent* e; std::string hit;
    while((e=readdir(dp))){
        size_t l=strlen(e->d_name);
        const bool is_wav  = l>4 && !strcmp(e->d_name+l-4,".wav");
        const bool is_opus = l>5 && !strcmp(e->d_name+l-5,".opus");
        if(strncmp(e->d_name,pref,(size_t)pl)==0 && (is_wav||is_opus)){ hit=dir+"/"+e->d_name; break; }
    }
    closedir(dp);
    return hit;
}

// HOST: rec_id 에 해당하는 녹음(WAV 또는 변환된 BDO1)을 찾아 청크로 회신. 없으면 total=0.
// 이미 Central 로 올라가 기지에서 지워진 통화는 JOIN 이 Central 에 직접 요청하므로 여기 오지 않는다.
static void rec_on_req(FFTViewer& v, int ch, uint64_t rec_id){
    (void)v; (void)ch;
    std::string path = find_rec_file(rec_id);
    FILE* f = path.empty()?nullptr:fopen(path.c_str(),"rb");
    if(!f){ bewe_mod_rec_send("dmr", rec_id, 0, 0, nullptr, 0); return; }   // 파일없음
    fseek(f,0,SEEK_END); long sz=ftell(f); fseek(f,0,SEEK_SET);
    if(sz<=0){ fclose(f); bewe_mod_rec_send("dmr",rec_id,0,0,nullptr,0); return; }
    std::vector<uint8_t> buf((size_t)sz); size_t rd=fread(buf.data(),1,(size_t)sz,f); fclose(f);
    uint32_t total=(uint32_t)rd; const uint32_t CH=8000;
    for(uint32_t off=0; off<total; off+=CH){
        uint32_t nn=std::min(CH, total-off);
        bewe_mod_rec_send("dmr", rec_id, total, off, buf.data()+off, nn);
    }
}

// JOIN: 청크 누적 → 완성 시 임시 WAV 저장 → ready. (net 스레드)
static std::mutex g_rec_mtx;
static std::map<uint64_t,std::vector<uint8_t>> g_rec_acc;
static std::map<uint64_t,uint32_t> g_rec_got;
static std::map<uint64_t,std::set<uint32_t>> g_rec_offs;   // 받은 청크 off (중복 청크 이중 집계 방지)
static std::map<uint64_t,int64_t> g_rec_t;                  // 마지막 청크 수신 시각 (미완 누적 정리용)
static std::map<uint64_t,std::string> g_rec_ready;   // rec_id → temp path ("" = 파일없음)
static std::vector<std::string> g_rec_tmp_files;

static void rec_on_data(FFTViewer& v, uint64_t rec_id, uint32_t total, uint32_t off, const uint8_t* b, uint32_t n){
    (void)v;
    std::lock_guard<std::mutex> lk(g_rec_mtx);
    if(total==0){ g_rec_ready[rec_id]=""; return; }      // 파일없음
    // 30초 넘게 청크가 안 온 미완 누적은 버린다 (기지 끊김·청크 유실·도중 구독)
    int64_t now=(int64_t)std::chrono::duration_cast<std::chrono::milliseconds>(
                    std::chrono::steady_clock::now().time_since_epoch()).count();
    for(auto it=g_rec_t.begin(); it!=g_rec_t.end(); ){
        if(it->first!=rec_id && now-it->second>30000){
            g_rec_acc.erase(it->first); g_rec_got.erase(it->first); g_rec_offs.erase(it->first); it=g_rec_t.erase(it);
        } else ++it;
    }
    g_rec_t[rec_id]=now;
    auto& acc=g_rec_acc[rec_id];
    if(acc.size()!=total){ acc.assign(total,0); g_rec_got[rec_id]=0; g_rec_offs[rec_id].clear(); }
    if((uint64_t)off+n<=total && g_rec_offs[rec_id].insert(off).second){ memcpy(acc.data()+off,b,n); g_rec_got[rec_id]+=n; }
    if(g_rec_got[rec_id]>=total){
        g_rec_offs.erase(rec_id); g_rec_t.erase(rec_id);
        mkdir((BEWEPaths::data_dir()+"/tmp").c_str(),0755); mkdir(rec_tmp_dir().c_str(),0755);
        char fn[176]; snprintf(fn,sizeof(fn),"%s/dmr_%llu.wav", rec_tmp_dir().c_str(),(unsigned long long)rec_id);
        // Central 보관본은 Opus 컨테이너(BDO1) — 기존 플레이어가 읽도록 WAV 로 풀어 쓴다. 기지가 보낸 WAV 는 그대로.
        std::vector<uint8_t> wavbuf; const uint8_t* wp=acc.data(); size_t wn=acc.size();
        if(acc.size()>=4 && !memcmp(acc.data(),"BDO1",4)){
            if(bdo_to_wav(acc.data(), acc.size(), wavbuf)){ wp=wavbuf.data(); wn=wavbuf.size(); }
            else { g_rec_ready[rec_id]=""; g_rec_acc.erase(rec_id); g_rec_got.erase(rec_id); return; }
        }
        FILE* f=fopen(fn,"wb");
        if(f){ fwrite(wp,1,wn,f); fclose(f); g_rec_ready[rec_id]=fn; g_rec_tmp_files.push_back(fn); }
        g_rec_acc.erase(rec_id); g_rec_got.erase(rec_id);
    }
}

// 뷰 폴링: 0=대기/없음, 2=ready(path), 3=파일없음
int dmr_rec_state(uint64_t rec_id, std::string& path){
    std::lock_guard<std::mutex> lk(g_rec_mtx);
    auto it=g_rec_ready.find(rec_id);
    if(it==g_rec_ready.end()) return 0;
    if(it->second.empty()) return 3;
    path=it->second; return 2;
}
// JOIN 연결 끊김 (net 스레드): 미완 청크 누적은 다시 안 온다 → 버리고, 뷰의 대기 중 재생요청 해제 신호.
// 완성된 임시 WAV(g_rec_ready)는 유지.
static std::atomic<uint32_t> g_rec_link_gen{0};
uint32_t dmr_rec_link_gen(){ return g_rec_link_gen.load(std::memory_order_acquire); }
static void rec_on_link_lost(FFTViewer& v){
    (void)v;
    {
        std::lock_guard<std::mutex> lk(g_rec_mtx);
        g_rec_acc.clear(); g_rec_got.clear(); g_rec_offs.clear(); g_rec_t.clear();
    }
    g_rec_link_gen.fetch_add(1, std::memory_order_acq_rel);
}
// bewe 종료 시 임시 WAV 전부 제거 (atexit 등록).
void dmr_rec_cleanup(){
    std::lock_guard<std::mutex> lk(g_rec_mtx);
    for(auto& p : g_rec_tmp_files) ::remove(p.c_str());
    g_rec_tmp_files.clear(); g_rec_ready.clear(); g_rec_acc.clear(); g_rec_got.clear(); g_rec_offs.clear(); g_rec_t.clear();
}

// ── 일 단위 Central 업로드 (HOST) ───────────────────────────────────────────────
// 날짜 D 의 폴더는 (D+1일 00:30 KST) 이후 올린다. 기지가 꺼져 있었다면 켜진 뒤 첫 틱에 못 올린 이전 날짜를
// 전부 올린다. 흐름: 빈 통화(2KB 미만) 정리 → WAV→Opus → 하루치 묶음 전송 → Central ACK → 로컬 삭제.
// 삭제는 ACK 를 받은 뒤에만 한다. 처음에는 삭제하지 않고 로그만 남기는 시험 모드 —
// <data>/modules/dmr/<기지>/.delete_enabled 파일을 만들면 실제로 삭제한다.
static std::atomic<bool> g_day_busy{false};
static std::mutex g_day_mtx;
static std::map<std::string,uint32_t> g_expect;     // date8 → 보낸 파일 수
static std::map<std::string,int64_t>  g_next_try;   // date8 → 다음 시도(ms)
static std::set<std::string>          g_dry_logged;
static constexpr off_t EMPTY_CALL_BYTES = 2048;

static int64_t wall_ms(){ return std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::system_clock::now().time_since_epoch()).count(); }
static bool delete_enabled(){ return access((store_dir()+"/.delete_enabled").c_str(), F_OK)==0; }
static bool is_ymd(const char* n){
    if(strlen(n)!=10) return false;
    for(int i=0;i<10;i++){ if(i==4||i==7){ if(n[i]!='-') return false; } else if(n[i]<'0'||n[i]>'9') return false; }
    return true;
}
static std::string ymd_to_d8(const std::string& y){ return y.substr(0,4)+y.substr(5,2)+y.substr(8,2); }
// D 의 업로드 가능 시각 = D+1일 00:30 KST
static bool day_due(const std::string& ymd, int64_t now_ms){
    struct tm t{}; t.tm_year=atoi(ymd.c_str())-1900; t.tm_mon=atoi(ymd.c_str()+5)-1; t.tm_mday=atoi(ymd.c_str()+8);
    int64_t kst_midnight = (int64_t)timegm(&t) - 9*3600;
    return now_ms/1000 >= kst_midnight + 86400 + 1800;
}
static std::vector<std::string> list_names(const std::string& dir, const char* suffix){
    std::vector<std::string> v; DIR* dp=opendir(dir.c_str()); if(!dp) return v;
    struct dirent* e; size_t sl=strlen(suffix);
    while((e=readdir(dp))){ size_t l=strlen(e->d_name); if(l>sl && !strcmp(e->d_name+l-sl,suffix)) v.push_back(e->d_name); }
    closedir(dp); std::sort(v.begin(),v.end()); return v;
}
static bool read_file(const std::string& p, std::vector<uint8_t>& out){
    FILE* f=fopen(p.c_str(),"rb"); if(!f) return false;
    uint8_t b[65536]; size_t n; out.clear(); while((n=fread(b,1,sizeof b,f))>0) out.insert(out.end(),b,b+n);
    fclose(f); return true;
}
// 날짜 폴더의 미디어를 지운다 (del=false 면 시험 모드: 한 번만 로그)
static void cleanup_day(const std::string& dir, const std::string& ymd, bool del){
    size_t n=0; uint64_t bytes=0; DIR* dp=opendir(dir.c_str()); if(!dp) return;
    struct dirent* e; std::vector<std::string> files;
    while((e=readdir(dp))){ if(e->d_name[0]=='.') { if(strcmp(e->d_name,".uploaded")==0) files.push_back(e->d_name); continue; } files.push_back(e->d_name); }
    closedir(dp);
    for(auto& f : files){ struct stat st{}; if(stat((dir+"/"+f).c_str(),&st)==0){ n++; bytes+=(uint64_t)st.st_size; } }
    if(!del){
        std::lock_guard<std::mutex> lk(g_day_mtx);
        if(g_dry_logged.insert("rec:"+ymd).second)
            bewe_log_push(0,"[DMR-ARCH] (시험모드) %s 는 Central 저장 확인됨 — 삭제 예정 %zu개 %.1f MB. 삭제를 켜려면 %s/.delete_enabled 를 만드세요\n",
                          ymd.c_str(), n, bytes/1048576.0, store_dir().c_str());
        return;
    }
    for(auto& f : files) ::remove((dir+"/"+f).c_str());
    rmdir(dir.c_str());
    bewe_log_push(0,"[DMR-ARCH] %s 로컬 삭제 %zu개 %.1f MB (Central 저장 확인됨)\n", ymd.c_str(), n, bytes/1048576.0);
}

static void day_process(const std::string& ymd, int64_t now){
    std::string dir = store_dir()+"/"+ymd, d8 = ymd_to_d8(ymd);
    bool del = delete_enabled();
    if(access((dir+"/.uploaded").c_str(),F_OK)==0){ cleanup_day(dir, ymd, del); return; }
    { std::lock_guard<std::mutex> lk(g_day_mtx); auto it=g_next_try.find(d8); if(it!=g_next_try.end() && it->second>now) return; }
    // 1) 빈 통화 정리 + WAV → Opus 변환
    int empty=0, conv=0, fail=0;
    for(auto& wn : list_names(dir, ".wav")){
        std::string wp = dir+"/"+wn; struct stat st{};
        if(stat(wp.c_str(),&st)!=0) continue;
        if(st.st_size < EMPTY_CALL_BYTES){ empty++; if(del) ::remove(wp.c_str()); continue; }
        std::string op = wp.substr(0,wp.size()-4)+".opus";
        if(access(op.c_str(),F_OK)==0) continue;
        std::vector<uint8_t> wav; std::string bdo;
        if(!read_file(wp,wav) || !wav_to_bdo(wav,bdo)){ fail++; continue; }
        std::string tmp=op+".tmp"; FILE* f=fopen(tmp.c_str(),"wb");
        if(!f){ fail++; continue; }
        size_t wr=fwrite(bdo.data(),1,bdo.size(),f); bool ok=(fclose(f)==0)&&wr==bdo.size();
        if(ok && rename(tmp.c_str(),op.c_str())==0) conv++; else { ::remove(tmp.c_str()); fail++; }
    }
    // 2) 묶음 만들기 — .opus 전부 + 변환 실패한 WAV 원본(짝 .opus 없음, 빈 통화 아님). 하나라도 못 담으면 이번엔 안 보낸다.
    auto opus = list_names(dir, ".opus");
    for(auto& wn : list_names(dir, ".wav")){
        std::string wp = dir+"/"+wn; struct stat st{};
        if(stat(wp.c_str(),&st)!=0 || st.st_size < EMPTY_CALL_BYTES) continue;
        if(access((wp.substr(0,wp.size()-4)+".opus").c_str(),F_OK)!=0) opus.push_back(wn);
    }
    if(opus.empty()){
        if(empty && !del){ std::lock_guard<std::mutex> lk(g_day_mtx);
            if(g_dry_logged.insert("empty:"+ymd).second) bewe_log_push(0,"[DMR-ARCH] (시험모드) %s: 업로드할 통화 없음, 빈 통화 %d개 삭제 예정\n", ymd.c_str(), empty); }
        if(del){ for(auto& f : list_names(dir,".wav")) ::remove((dir+"/"+f).c_str()); rmdir(dir.c_str()); }
        return;
    }
    std::string body("BRA1",4); uint32_t cnt=0; body.append("\0\0\0\0",4);
    for(auto& n : opus){
        std::vector<uint8_t> b; if(!read_file(dir+"/"+n,b) || n.size()>120 || b.size()>8u*1024*1024) return;
        body.push_back((char)(uint8_t)n.size()); body.append(n);
        uint32_t sz=(uint32_t)b.size(); body.append((const char*)&sz,4); body.append((const char*)b.data(),b.size()); cnt++;
    }
    memcpy(&body[4], &cnt, 4);
    if(cnt==0) return;
    { std::lock_guard<std::mutex> lk(g_day_mtx); g_expect[d8]=cnt; }
    // 3) 전송 (META → CHUNK* → DONE). 송신큐 보호용으로 청크마다 잠깐 쉰다.
    MpRArchMeta meta{}; memcpy(meta.date,d8.c_str(),8); meta.total_bytes=(uint32_t)body.size(); meta.count=cnt;
    strncpy(meta.station, bewe_mod_store_station(), sizeof(meta.station)-1);   // 파일 소유 기지
    bool sent = bewe_mod_host_send("dmr", BEWE_MK_RARCH_META, &meta, sizeof(meta));
    constexpr size_t CHUNK=8192;
    for(size_t off=0; sent && off<body.size(); off+=CHUNK){
        size_t len=std::min(CHUNK, body.size()-off);
        sent = bewe_mod_host_send("dmr", BEWE_MK_RARCH_CHUNK, body.data()+off, len);
        usleep(10000);
    }
    if(sent) sent = bewe_mod_host_send("dmr", BEWE_MK_RARCH_DONE, nullptr, 0);
    bewe_log_push(0,"[DMR-ARCH] %s 업로드 %s: 통화 %u개 %.2f MB (변환 %d, 빈 통화 %d, 변환실패 %d)\n",
                  ymd.c_str(), sent?"전송":"실패", cnt, body.size()/1048576.0, conv, empty, fail);
    // 4) Central ACK 대기 (최대 120초). 구 Central 은 ACK 를 안 보낸다 → 삭제 없이 30분 뒤 재시도.
    for(int i=0; sent && i<120; i++){
        if(access((dir+"/.uploaded").c_str(),F_OK)==0){ cleanup_day(dir, ymd, del); return; }
        sleep(1);
    }
    { std::lock_guard<std::mutex> lk(g_day_mtx); g_next_try[d8]=wall_ms()+30*60*1000; }
    bewe_log_push(2,"[DMR-ARCH] %s: Central 확인(ACK) 없음 — 로컬 보관, 30분 뒤 재시도\n", ymd.c_str());
}

static void day_worker(){
    const std::string base = store_dir();
    int64_t now = wall_ms();
    // 1) 날짜 폴더 (오래된 것부터)
    std::vector<std::string> days;
    if(DIR* dp=opendir(base.c_str())){ struct dirent* e; while((e=readdir(dp))) if(is_ymd(e->d_name)) days.push_back(e->d_name); closedir(dp); }
    std::sort(days.begin(), days.end());
    for(auto& ymd : days){ if(day_due(ymd, now)) day_process(ymd, now); }
    // 2) ACK 받은 JSONL 정리 (오늘 파일은 절대 건드리지 않는다)
    char today[9]; kst_date_of(now, today);
    for(auto& n : list_names(base, ".jsonl.acked")){      // dmr_YYYYMMDD.jsonl.acked
        if(n.size()<20 || n.compare(0,4,"dmr_")!=0) continue;
        std::string d8 = n.substr(4,8);
        if(d8 >= today) continue;
        std::string jp = base+"/dmr_"+d8+".jsonl";
        if(delete_enabled()){
            ::remove(jp.c_str()); ::remove((jp+".pushed").c_str()); ::remove((base+"/"+n).c_str());
            bewe_log_push(0,"[DMR-ARCH] %s JSONL 로컬 삭제 (Central 저장 확인됨)\n", d8.c_str());
        } else {
            std::lock_guard<std::mutex> lk(g_day_mtx);
            if(g_dry_logged.insert("jsonl:"+d8).second)
                bewe_log_push(0,"[DMR-ARCH] (시험모드) %s JSONL 은 Central 저장 확인됨 — 삭제 예정\n", d8.c_str());
        }
    }
}
static void host_tick(FFTViewer&){
    static int64_t last=0; int64_t now=wall_ms();
    if(now-last < 60000) return; last=now;
    if(!bewe_mod_host_ready()) return;
    if(g_day_busy.exchange(true)) return;           // 한 번에 하나
    std::thread([]{ day_worker(); g_day_busy.store(false); }).detach();
}
// Central 저장 확인 수신 (net 스레드): 표식 파일만 만들고 실제 삭제는 day_worker 가 한다.
static void on_arch_ack(const MpArchAck& a){
    char d8[9]={}; memcpy(d8,a.date,8);
    if(a.what==1){
        if(!a.ok){ bewe_log_push(2,"[DMR-ARCH] %s: Central 저장 실패 보고 — 로컬 보관, 재시도\n", d8); return; }
        uint32_t exp=0; { std::lock_guard<std::mutex> lk(g_day_mtx); auto it=g_expect.find(d8); if(it!=g_expect.end()) exp=it->second; }
        if(exp && a.count==exp){
            std::string ymd = std::string(d8,4)+"-"+std::string(d8+4,2)+"-"+std::string(d8+6,2);
            if(FILE* f=fopen((store_dir()+"/"+ymd+"/.uploaded").c_str(),"wb")){ fprintf(f,"%u",a.count); fclose(f); }
        } else bewe_log_push(2,"[DMR-ARCH] %s: ACK 파일 수 불일치 (보냄 %u / 확인 %u) — 로컬 보관\n", d8, exp, a.count);
    } else if(a.what==0 && a.ok){
        if(FILE* f=fopen((store_dir()+"/dmr_"+d8+".jsonl.acked").c_str(),"wb")){ fputs(d8,f); fclose(f); }
    }
}

// HOST: 같은 통화를 다른 기지가 더 좋게 받음 → 이 기지의 녹음 파일과 기록 줄을 지운다.
static void rm_rid_lines(const std::string& path, uint64_t rid){
    FILE* in=fopen(path.c_str(),"rb"); if(!in) return;
    std::string body; char buf[65536]; size_t n;
    while((n=fread(buf,1,sizeof(buf),in))>0) body.append(buf,n);
    fclose(in);
    char pat[40]; int pl=snprintf(pat,sizeof(pat),"\"rid\":%llu",(unsigned long long)rid);
    std::string out; out.reserve(body.size()); bool hit=false;
    for(size_t a=0;a<body.size();){
        size_t b=body.find('\n',a); b = b==std::string::npos ? body.size() : b+1;
        size_t q=body.find(pat,a);
        bool mine = q!=std::string::npos && q<b && !isdigit((unsigned char)body[q+pl]);
        if(mine) hit=true; else out.append(body,a,b-a);
        a=b;
    }
    if(!hit) return;
    std::string tmp=path+".tmp";
    if(FILE* o=fopen(tmp.c_str(),"wb")){ fwrite(out.data(),1,out.size(),o); fclose(o); rename(tmp.c_str(),path.c_str()); }
}
static void on_drop(FFTViewer& v, uint64_t rid){
    (void)v;
    for(std::string fp; !(fp=find_rec_file(rid)).empty(); ) if(::remove(fp.c_str())!=0) break;
    std::lock_guard<std::mutex> lk(g_store_mtx);
    if(g_store_f){ fclose(g_store_f); g_store_f=nullptr; }   // 다음 append 가 다시 연다
    int64_t now=(int64_t)std::chrono::duration_cast<std::chrono::milliseconds>(
                    std::chrono::system_clock::now().time_since_epoch()).count();
    char d1[9], d2[9]; kst_date_of((int64_t)rid, d1); kst_date_of(now, d2);
    rm_rid_lines(store_dir()+"/dmr_"+d1+".jsonl", rid);
    if(strcmp(d1,d2)) rm_rid_lines(store_dir()+"/dmr_"+d2+".jsonl", rid);
    bewe_log_push(0,"DMR: call %llu dropped (better copy at another station)\n",(unsigned long long)rid);
}

// ── 모듈 등록 (static-init) ────────────────────────────────────────────────
static bool s_registered = [](){
    BeweModule m{};
    m.id    = "dmr";
    m.label = "DMR";
    m.target_modes = (uint8_t)(1u << Channel::DM_NONE);   // 자체 복조 — 채널 오디오 복조 불필요
    m.spec_bw_hz   = 12500.0f;   // ETSI TS 102 361: 12.5 kHz 채널 (4FSK 9600 bps)
    m.lock_bw      = true;       // 디코드 중 필터 폭 12.5 kHz 고정
#ifndef BEWE_HEADLESS
    m.draw_content = &draw_content;
#endif
    m.host_start = &host_start;
    m.host_stop  = &host_stop;
    m.on_ch_stop = &on_ch_stop;
    m.on_data    = &on_data;
    m.on_rec_req  = &rec_on_req;    // HOST: WAV 요청 수신
    m.on_rec_data = &rec_on_data;   // JOIN: WAV 청크 수신
    m.on_link_lost = &rec_on_link_lost;   // JOIN: 연결 끊김 → 미완 청크 정리
    m.log_stash    = &log_stash;
    m.log_restore  = &log_restore;
    m.on_hist_file = &on_hist_file;
    m.host_tick   = &host_tick;      // HOST: 일 단위 Central 업로드
    m.on_arch_ack = &on_arch_ack;    // HOST: Central 저장 확인
    m.on_drop     = &on_drop;        // HOST: 다른 기지가 같은 통화를 더 좋게 받음
    bewe_register_module(m);
    return true;
}();

} // namespace dmr_mod
