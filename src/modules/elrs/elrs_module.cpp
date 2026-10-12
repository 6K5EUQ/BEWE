// ── ELRS 모듈 본체: 등록, 워커 관리, 일 단위 아카이브, framework 연동 ─────────
// wifi_module.cpp 구조 미러 (광대역 DM_NONE 채널). 제어/전송은 전부 framework 경유.
// 차이 하나: host_poll 이 "이 기지가 BladeRF 냐"로 avail 을 방송한다 — 2.4GHz 광대역
// 수신이 필요해 RTL/Pluto/Kraken 기지에선 못 돈다. avail=false 면 런처가 "-" 로 비활성.
#include "elrs_module.hpp"
#include "module_api.hpp"
#include "fft_viewer.hpp"
#include "bewe_paths.hpp"
#include "kst_time.hpp"
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <ctime>
#include <thread>
#include <sys/stat.h>

namespace elrs_mod {

std::mutex              mtx;
std::deque<ElrsRecord> log;
uint64_t                log_gen = 0;
char                    filter[64] = {};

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
    bewe_mod_host_mask_clear(v, "elrs", ch);
}

// 이 기지에서 ELRS 수신이 가능한가 = BladeRF 인가. 2.4GHz 광대역이 필요해 다른 SDR 은 불가.
static bool station_capable(FFTViewer& v){ return v.hw.type == HWType::BLADERF; }

// ELRS 최적 캡처: cf=2439.9(=대역중심, straddle 회피) + sr=44(80채널 alias 전수, 61.44 대비 -28%).
// ELRS 디코더가 처음 켜지면 자동 전환하고, 마지막으로 꺼지면(운용자가 그 사이 안 건드렸으면) 복원한다.
static constexpr float ELRS_CF_MHZ = 2439.9f, ELRS_SR_MSPS = 44.0f;
static int   g_active_cnt = 0;                 // 활성 ELRS 워커 수 (g_mgmt 보호)
static float g_saved_cf = 0, g_saved_sr = 0;   // 첫 활성화 직전 cf/sr
static bool  near_f(float a, float b){ float d=a-b; return (d<0?-d:d) < 0.01f; }
// SDR 재튜닝은 HOST(BEWE_HEADLESS) 전용 — set_frequency 는 GUI 빌드에 없다. host_start 도 HOST 에서만 돈다.
static void  elrs_apply_capture(FFTViewer& v){
#ifdef BEWE_HEADLESS
    g_saved_cf = v.header.center_frequency/1e6f; g_saved_sr = v.header.sample_rate/1e6f;
    if(!near_f(g_saved_cf, ELRS_CF_MHZ)) v.set_frequency(ELRS_CF_MHZ);
    if(!near_f(g_saved_sr, ELRS_SR_MSPS)){ v.pending_sr_msps = ELRS_SR_MSPS; v.sr_change_req = true; }
    bewe_log_push(0,"[ELRS] auto-capture cf=%.4f SR=%.2f (was %.4f/%.2f)\n",ELRS_CF_MHZ,ELRS_SR_MSPS,g_saved_cf,g_saved_sr);
#else
    (void)v;
#endif
}
static void  elrs_restore_capture(FFTViewer& v){   // 운용자가 ELRS 값 그대로 뒀을 때만 되돌린다
#ifdef BEWE_HEADLESS
    float cf = v.header.center_frequency/1e6f, sr = v.header.sample_rate/1e6f;
    if(near_f(cf,ELRS_CF_MHZ) && g_saved_cf>0.1f && !near_f(g_saved_cf,ELRS_CF_MHZ)) v.set_frequency(g_saved_cf);
    if(near_f(sr,ELRS_SR_MSPS) && g_saved_sr>0.1f && !near_f(g_saved_sr,ELRS_SR_MSPS)){ v.pending_sr_msps=g_saved_sr; v.sr_change_req=true; }
#else
    (void)v;
#endif
}

static bool host_start(FFTViewer& v, int ch){
    if(ch<0 || ch>=MAX_CHANNELS) return false;
    if(!station_capable(v)) return false;             // BladeRF 아니면 워커 자체를 안 띄움
    std::lock_guard<std::mutex> lk(g_mgmt);
    ChWork& w = g_w[ch];
    if(!w.on.load() && w.thr.joinable()) w.thr.join();
    if(w.on.load()) return true;
    if(!v.channels[ch].filter_active) return false;
    w.stop.store(false);
    w.on.store(true);
    w.thr = std::thread(worker, std::ref(v), ch);     // ring 공급은 framework 가 host_mask 로 관리
    if(g_active_cnt++ == 0) elrs_apply_capture(v);     // 첫 ELRS 활성화 → 최적 캡처로 전환
    return true;
}

static void host_stop(FFTViewer& v, int ch){
    if(ch<0 || ch>=MAX_CHANNELS) return;
    std::lock_guard<std::mutex> lk(g_mgmt);
    ChWork& w = g_w[ch];
    if(w.on.load()){
        w.stop.store(true);
        if(w.thr.joinable()) w.thr.join();
        w.on.store(false);
        if(g_active_cnt>0 && --g_active_cnt==0) elrs_restore_capture(v);   // 마지막 ELRS 종료 → 복원
    } else if(w.thr.joinable()) w.thr.join();
}

static void on_ch_stop(FFTViewer& v, int ch){
    if((bewe_mod_host_mask("elrs")>>ch)&1){
        host_stop(v, ch);
        bewe_mod_host_mask_clear(v, "elrs", ch);
    }
}

// HOST 주기(~1Hz): 이 기지가 BladeRF 일 때만 avail 방송. 사용자가 비-BladeRF 기지에
// 켜도 host_start 가 false 를 반환해 워커가 안 뜨고, 런처는 avail=false 로 "-" 표시한다.
static void host_poll(FFTViewer& v){
    bewe_mod_set_avail("elrs", station_capable(v));
}

// ── 표시 로그 append ────────────────────────────────────────────────────────
void append_log(const ElrsRecord& m){
#ifdef BEWE_HEADLESS
    (void)m; return;
#endif
    std::lock_guard<std::mutex> lk(mtx);
    if((int)log.size() >= LOG_MAX) log.erase(log.begin());
    log.push_back(m);
    log_gen++;
}

// ── 일 단위 JSONL 아카이브 ────────────────────────────────────────────────
static std::string store_dir(){ return BEWEPaths::data_dir() + "/modules/elrs"; }
static std::string store_path(int64_t t_ms){
    struct tm tmv; KST::to_tm((time_t)(t_ms/1000), tmv);
    char d[16]; strftime(d,sizeof(d),"%Y%m%d",&tmv);
    return store_dir() + "/elrs_" + d + ".jsonl";
}
void store_append(const ElrsRecord& m){
    // 핸들 캐시: 레코드마다 mkdir/fopen/fclose 하지 않고 열어 둔 채 날짜 롤오버 때만 reopen.
    // 다중 DM_NONE 워커가 동시 호출 가능 → mutex 필수. fflush 로 동일프로세스 read 가시성 유지.
    static std::mutex fmtx; static FILE* f=nullptr; static std::string cur_path; static bool dir_made=false;
    std::lock_guard<std::mutex> lk(fmtx);
    if(!dir_made){ mkdir((BEWEPaths::data_dir()+"/modules").c_str(),0755); mkdir(store_dir().c_str(),0755); dir_made=true; }
    std::string p=store_path(m.t_ms);
    if(f && p!=cur_path){ fclose(f); f=nullptr; }
    if(!f){ f=fopen(p.c_str(),"ab"); if(!f) return; cur_path=p; }
    fprintf(f,"{\"t\":%lld,\"ch\":%d,\"f\":%.4f,\"u2\":%d,\"u3\":%d,\"u4\":%d,\"u5\":%d,"
              "\"lk\":%d,\"lq\":%d,\"ri\":%d,\"np\":%d,\"nh\":%d,\"cn\":%d,\"co\":%d",
        (long long)m.t_ms,m.ch,m.freq,m.uid2,m.uid3,m.uid4,m.uid5,
        m.locked,m.lock_q,m.rate_idx,m.npkt,m.nhop,m.crc_n,m.crc_ok);
    if(m.has_pos) fprintf(f,",\"lat\":%.6f,\"lon\":%.6f,\"alt\":%.1f",m.lat,m.lon,m.alt);
    if(m.has_att) fprintf(f,",\"ro\":%.3f,\"pi\":%.3f,\"ya\":%.3f",m.roll,m.pitch,m.yaw);
    if(m.has_bat) fprintf(f,",\"vo\":%.2f,\"cu\":%.2f",m.volt,m.cur);
    if(m.has_rc)  fprintf(f,",\"rcn\":%d,\"rc0\":%d,\"rc1\":%d,\"rc2\":%d,\"rc3\":%d,\"arm\":%d",
                          m.rc_cnt,m.rc[0],m.rc[1],m.rc[2],m.rc[3],m.rc_arm);
    if(m.has_hb)  fprintf(f,",\"hba\":%d,\"apt\":%d,\"cm\":%u",m.armed,m.ap_type,m.custom_mode);
    if(m.has_vfr) fprintf(f,",\"gs\":%.1f",m.gspd);
    if(m.has_home) fprintf(f,",\"hlat\":%.6f,\"hlon\":%.6f,\"halt\":%.1f",m.home_lat,m.home_lon,m.home_alt);
    if(m.has_mc) fprintf(f,",\"mw\":%d",m.cur_wp);
    if(m.has_tgt) fprintf(f,",\"tla\":%.6f,\"tlo\":%.6f,\"tal\":%.1f",m.tgt_lat,m.tgt_lon,m.tgt_alt);
    if(m.has_nav) fprintf(f,",\"nbr\":%d,\"nwd\":%d",m.nav_brg,m.wp_dist);
    if(m.has_wp){ fprintf(f,",\"wpn\":%d",m.wp_n);
        for(int i=0;i<m.wp_n&&i<8;i++) fprintf(f,",\"wa%d\":%.6f,\"wo%d\":%.6f",i,m.wp_lat[i],i,m.wp_lon[i]); }
    fprintf(f,"}\n");
    fflush(f);
}
bool store_read_today(std::string& out){
    int64_t now=(int64_t)std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
    FILE* f=fopen(store_path(now).c_str(),"rb"); if(!f) return false;
    char buf[8192]; size_t n;
    while((n=fread(buf,1,sizeof(buf),f))>0) out.append(buf,n);
    fclose(f); return true;
}
static long long jll(const char* l,const char* k){ const char* p=strstr(l,k); return p?atoll(p+strlen(k)):0; }
static double    jf (const char* l,const char* k){ const char* p=strstr(l,k); return p?atof (p+strlen(k)):0.0; }
void store_parse_jsonl(const char* data, size_t n, std::vector<ElrsRecord>& out){
    size_t i=0; std::string line;
    while(i<n){
        size_t e=i; while(e<n && data[e]!='\n') e++;
        line.assign(data+i,e-i); i=e+1;
        if(line.size()<8) continue;
        const char* l=line.c_str();
        ElrsRecord m{};
        m.t_ms=jll(l,"\"t\":"); m.ch=(int)jll(l,"\"ch\":"); m.freq=(float)jf(l,"\"f\":");
        m.uid2=(uint8_t)jll(l,"\"u2\":"); m.uid3=(uint8_t)jll(l,"\"u3\":");
        m.uid4=(uint8_t)jll(l,"\"u4\":"); m.uid5=(uint8_t)jll(l,"\"u5\":");
        m.locked=(uint8_t)jll(l,"\"lk\":"); m.lock_q=(uint16_t)jll(l,"\"lq\":");
        m.rate_idx=(uint8_t)jll(l,"\"ri\":"); m.npkt=(uint16_t)jll(l,"\"np\":");
        m.nhop=(uint16_t)jll(l,"\"nh\":"); m.crc_n=(uint16_t)jll(l,"\"cn\":"); m.crc_ok=(uint16_t)jll(l,"\"co\":");
        if(strstr(l,"\"lat\":")){ m.has_pos=1; m.lat=jf(l,"\"lat\":"); m.lon=jf(l,"\"lon\":"); m.alt=(float)jf(l,"\"alt\":"); }
        if(strstr(l,"\"ro\":")){ m.has_att=1; m.roll=(float)jf(l,"\"ro\":"); m.pitch=(float)jf(l,"\"pi\":"); m.yaw=(float)jf(l,"\"ya\":"); }
        if(strstr(l,"\"vo\":")){ m.has_bat=1; m.volt=(float)jf(l,"\"vo\":"); m.cur=(float)jf(l,"\"cu\":"); }
        if(strstr(l,"\"rcn\":")){ m.has_rc=1; m.rc_cnt=(uint16_t)jll(l,"\"rcn\":");
            m.rc[0]=(uint16_t)jll(l,"\"rc0\":"); m.rc[1]=(uint16_t)jll(l,"\"rc1\":");
            m.rc[2]=(uint16_t)jll(l,"\"rc2\":"); m.rc[3]=(uint16_t)jll(l,"\"rc3\":"); m.rc_arm=(uint8_t)jll(l,"\"arm\":"); }
        if(strstr(l,"\"apt\":")){ m.has_hb=1; m.armed=(uint8_t)jll(l,"\"hba\":"); m.ap_type=(uint8_t)jll(l,"\"apt\":"); m.custom_mode=(uint32_t)jll(l,"\"cm\":"); }
        if(strstr(l,"\"gs\":")){ m.has_vfr=1; m.gspd=(float)jf(l,"\"gs\":"); }
        if(strstr(l,"\"hlat\":")){ m.has_home=1; m.home_lat=jf(l,"\"hlat\":"); m.home_lon=jf(l,"\"hlon\":"); m.home_alt=(float)jf(l,"\"halt\":"); }
        if(strstr(l,"\"mw\":")){ m.has_mc=1; m.cur_wp=(uint16_t)jll(l,"\"mw\":"); }
        if(strstr(l,"\"tla\":")){ m.has_tgt=1; m.tgt_lat=jf(l,"\"tla\":"); m.tgt_lon=jf(l,"\"tlo\":"); m.tgt_alt=(float)jf(l,"\"tal\":"); }
        if(strstr(l,"\"nbr\":")){ m.has_nav=1; m.nav_brg=(int16_t)jll(l,"\"nbr\":"); m.wp_dist=(uint16_t)jll(l,"\"nwd\":"); }
        if(strstr(l,"\"wpn\":")){ m.has_wp=1; m.wp_n=(uint8_t)jll(l,"\"wpn\":"); char kb[8];
            for(int i=0;i<m.wp_n&&i<8;i++){ snprintf(kb,sizeof(kb),"\"wa%d\":",i); m.wp_lat[i]=jf(l,kb);
                                            snprintf(kb,sizeof(kb),"\"wo%d\":",i); m.wp_lon[i]=jf(l,kb); } }
        out.push_back(m);
    }
}

// ── HOST: 워커 → 스탬프 + 아카이브 + framework emit ────────────────────────
void host_emit(FFTViewer& v, ElrsRecord m){
    m.t_ms = (int64_t)std::chrono::duration_cast<std::chrono::milliseconds>(
                 std::chrono::system_clock::now().time_since_epoch()).count();
    store_append(m);
    ElrsWireMsg w; elrs_msg_to_wire(m, w);
    bewe_mod_emit(v, "elrs", &w, sizeof(w));
}

static void station_disp(const char* sid, char* out, size_t cap){
    size_t o=0; for(const char* p=sid; *p && *p!='_' && o+1<cap; ++p) out[o++]=*p;
    if(o==0 && cap>5){ strncpy(out,"LOCAL",cap-1); out[cap-1]=0; return; }
    out[o]=0;
}

static void on_data(FFTViewer& v, const char* station, const uint8_t* d, size_t n){
    (void)v;
    if(n < sizeof(ElrsWireMsg)) return;
    ElrsRecord m; elrs_wire_to_msg(*reinterpret_cast<const ElrsWireMsg*>(d), m);
    bewe_mod_stat_bump("elrs", station, m.ch, m.t_ms);
    station_disp(station, m.station, sizeof(m.station));
    append_log(m);
}

// ── Hist (과거조회) ──────────────────────────────────────────────────────────
static std::deque<ElrsRecord> g_stash;
static void log_stash(){ std::lock_guard<std::mutex> lk(mtx); g_stash=std::move(log); log.clear(); log_gen++; }
static void log_restore(){ std::lock_guard<std::mutex> lk(mtx); log=std::move(g_stash); g_stash.clear(); log_gen++; }
static void on_hist_file(const char* station, const char* data, size_t n){
    std::vector<ElrsRecord> parsed; store_parse_jsonl(data,n,parsed);
    for(auto& m : parsed) station_disp(station, m.station, sizeof(m.station));
    std::lock_guard<std::mutex> lk(mtx);
    log.insert(log.end(), parsed.begin(), parsed.end());
    std::stable_sort(log.begin(),log.end(),[](const ElrsRecord&a,const ElrsRecord&b){ return a.t_ms<b.t_ms; });
    if((int)log.size()>LOG_MAX) log.erase(log.begin(), log.end()-LOG_MAX);
    log_gen++;
}

#ifndef BEWE_HEADLESS
void local_load_today(FFTViewer& v){
    (void)v; std::string body; if(!store_read_today(body)) return;
    std::vector<ElrsRecord> parsed; store_parse_jsonl(body.data(),body.size(),parsed);
    for(auto& m : parsed) strncpy(m.station,"LOCAL",sizeof(m.station)-1);
    std::lock_guard<std::mutex> lk(mtx);
    if(!parsed.empty()) log.assign(parsed.begin(), parsed.end());
    if((int)log.size()>LOG_MAX) log.erase(log.begin(), log.end()-LOG_MAX);
    log_gen++;
}
#endif

// ── 모듈 등록 ──────────────────────────────────────────────────────────────
static bool s_registered = [](){
    BeweModule m{};
    m.id    = "elrs";
    m.label = "ELRS";
    m.planned = false;
    m.target_modes = (uint8_t)(1u << Channel::DM_NONE);   // 광대역 raw 채널 — 자체 복조
#ifndef BEWE_HEADLESS
    m.draw_content = &draw_content;
#endif
    m.host_start = &host_start;
    m.host_stop  = &host_stop;
    m.on_ch_stop = &on_ch_stop;
    m.host_poll  = &host_poll;
    m.on_data    = &on_data;
    m.log_stash    = &log_stash;
    m.log_restore  = &log_restore;
    m.on_hist_file = &on_hist_file;
    bewe_register_module(m);
    return true;
}();

} // namespace elrs_mod
