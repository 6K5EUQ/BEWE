// ── DMR 모듈 GUI: DEMOD 데이터 뷰 (공용 modview 컴포넌트) ───────────────────
// 상단 LIVE 줄(지금 말하는 통화) / 좌 TG 목록(60분 활동 막대) / 우 선택 TG 의 통화(화자별 색)
// / 하단 선택 통화 세부.
#include "dmr_module.hpp"
#include "../modview.hpp"
#include "module_api.hpp"
#include "fft_viewer.hpp"
#include "kst_time.hpp"
#include <imgui.h>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>
#include <set>
#include <ctime>
#include <chrono>
#include <unordered_map>
#include <algorithm>
#include <memory>

namespace dmr_mod {

namespace {
const ImVec4 C_TG   (0.50f,0.80f,1.00f,1.f);   // 그룹 TG
const ImVec4 C_PRIV (0.85f,0.75f,0.95f,1.f);   // 개인 통화 상대
const ImVec4 C_DIM  (0.55f,0.57f,0.62f,1.f);
const ImVec4 C_FAINT(0.36f,0.38f,0.43f,1.f);
const ImVec4 C_TEXT (0.85f,0.85f,0.90f,1.f);
const ImVec4 C_LIVE (0.36f,0.88f,0.47f,1.f);
const ImVec4 C_ENC  (0.95f,0.55f,0.30f,1.f);
const ImVec4 C_EMG  (1.00f,0.35f,0.35f,1.f);
const ImVec4 C_DATA (0.35f,0.82f,0.86f,1.f);
const ImVec4 C_WARN (0.90f,0.80f,0.35f,1.f);
constexpr int64_t GAP_MS   = 2000;        // 같은 통화로 묶는 연속 버스트 간격
constexpr int64_t LIVE_MS  = 12000;       // 종료 신호 없이 이 안에 레코드 → 통화 중 (HOST dedup 10s 고려)
constexpr int64_t WIN_MS   = 60*60*1000;  // 활동 막대 창
constexpr int64_t QUIET_MS = 120000;      // 통화 목록 조용 구간 구분선

void hms(int64_t ms, char* o){
    time_t t=(time_t)(ms/1000); struct tm tv; KST::to_tm(t,tv);
    strftime(o,12,"%H:%M:%S",&tv);
}
void dur_str(int64_t ms, char* o, size_t n){
    int64_t s=(ms+500)/1000;
    if(ms<1000)        snprintf(o,n,"<1s");
    else if(s<60)      snprintf(o,n,"%llds",(long long)s);
    else if(s<3600)    snprintf(o,n,"%lldm %02llds",(long long)(s/60),(long long)(s%60));
    else               snprintf(o,n,"%lldh %02lldm",(long long)(s/3600),(long long)(s%3600/60));
}
void ago_str(int64_t ms, char* o, size_t n){
    int64_t s=ms/1000;
    if(ms<5000)        snprintf(o,n,"now");
    else if(s<60)      snprintf(o,n,"%llds ago",(long long)s);
    else if(s<3600)    snprintf(o,n,"%lldm ago",(long long)(s/60));
    else               snprintf(o,n,"%lldh ago",(long long)(s/3600));
}
// 무전기 ID → 고정 색 (같은 무전기는 항상 같은 색)
ImVec4 src_col(uint32_t src){
    float h=(float)((src*2654435761u)>>8)/16777216.f, r,g,b;
    ImGui::ColorConvertHSVtoRGB(h,0.45f,0.95f,r,g,b);
    return ImVec4(r,g,b,1.f);
}
ImVec4 q_col(float q){ return q<1.f?C_LIVE:(q<3.f?C_WARN:C_EMG); }
const char* q_word(float q){ return q<1.f?"good":(q<3.f?"fair":"poor"); }
// 테두리 라벨 (ENC/EMG/DATA). 다음 항목은 같은 줄.
void badge(const char* t, const ImVec4& col){
    ImVec2 p=ImGui::GetCursorScreenPos(), ts=ImGui::CalcTextSize(t);
    ImGui::GetWindowDrawList()->AddRect(ImVec2(p.x,p.y-1), ImVec2(p.x+ts.x+8,p.y+ts.y+1), ImGui::GetColorU32(col), 3.f);
    ImGui::SetCursorScreenPos(ImVec2(p.x+4,p.y)); ImGui::TextColored(col,"%s",t); ImGui::SameLine(0,8);
}
void type_str(const DmrRecord& m, char* o, size_t n){
    if(m.csbko>=0) snprintf(o,n,"CSBK %d",m.csbko);
    else if(m.data_type==6){ const char* a=m.sap>=0?dmr_sap_name(m.sap):dmr_dpf_name(m.dpf); snprintf(o,n,"Data%s%s",a[0]?" ":"",a); }
    else if(m.flco>=0){ const char* fn=dmr_flco_name(m.flco); snprintf(o,n,"%s",fn[0]?fn:"LC"); }
    else if(m.data_type>=0) snprintf(o,n,"%s",dmr_datatype_name(m.data_type));
    else if(m.is_voice) snprintf(o,n,"Voice");
    else o[0]=0;
}
bool match(const DmrRecord& m, const char* f){
    if(!f||!f[0]) return true;
    char ts[12]; hms(m.t_ms,ts);
    char src[16],dst[16],cc[8],ty[24];
    snprintf(src,sizeof(src),"%u",m.src_id); snprintf(dst,sizeof(dst),"%u",m.dst_id);
    snprintf(cc,sizeof(cc),"%d",m.color_code); type_str(m,ty,sizeof(ty));
    return modview::ci_find(ts,f)||modview::ci_find(src,f)||modview::ci_find(dst,f)
        || modview::ci_find(cc,f)||modview::ci_find(ty,f)||modview::ci_find(m.station,f);
}
// ── 통화 세션: 같은 (dst,src,slot) 연속 버스트(gap<2s)를 한 통화로 접음 ──
struct Sess {
    uint32_t tg=0, src=0; int slot=0, cc=-1, ctype=-1;
    int64_t  up=0, down=0;
    int      flco=-1, csbko=-1, dtype=-1;
    bool     voice=false, enc=false, ended=false;   // ended = 종료 신호(Term LC) 또는 통화 요약 수신
    uint64_t rec_id=0; bool no_fetch=false;
    int      vf=0;                                   // 통화 요약의 AMBE 프레임 수 (x20ms = 실제 통화 길이)
    int      fid=-1, svc=-1, alg=-1, key=-1, dpf=-1, sap=-1, blocks=-1;
    float    q=-1.f;                                 // 통화 요약: AMBE 프레임당 오류
    char     station[24]={}; int ch=0;
    bool emg() const { return svc>=0 && (svc&0x80); }
    bool data() const { return dtype==6; }
};
// ── TG: 세션을 dst 별로 묶음 ──
struct Tg {
    uint32_t tg=0; int ctype=-1, cc=-1, fid=-1;
    int      calls=0;            // 음성 통화 수
    int64_t  talk=0, last=0;     // 총 통화시간, 마지막 활동
    bool     enc=false, emg=false, data=false;
    std::vector<int> si;         // 세션 인덱스 (시간순)
};
std::string sess_key(const Sess& s){
    char b[72]; snprintf(b,sizeof(b),"%u|%u|%d|%lld",s.tg,s.src,s.slot,(long long)s.up);
    return std::string(b);
}
void sess_from(Sess& s, const DmrRecord& m){
    if(m.flco>=0)      s.flco=m.flco;
    if(m.csbko>=0)     s.csbko=m.csbko;
    if(m.data_type>=0) s.dtype=m.data_type;
    if(m.data_type==2) s.ended=true;
    if(m.is_voice)     s.voice=true;
    if(m.fid>=0)       s.fid=m.fid;
    if(m.svc>=0)       s.svc=m.svc;
    if(m.alg>=0)       s.alg=m.alg;
    if(m.key>=0)       s.key=m.key;
    if(m.dpf>=0)       s.dpf=m.dpf;
    if(m.sap>=0)       s.sap=m.sap;
    if(m.blocks>=0)    s.blocks=m.blocks;
}
void tg_text(const char* fmt_prefix, uint32_t tg, int ctype){
    ImGui::TextColored(ctype==1?C_PRIV:C_TG, "%s%s%u", fmt_prefix, ctype==1?"->":"", tg);
}
// 선택 통화 세부 패널 (draw_content 바닥 — 입력이 F+레이아웃뿐이라 분리)
void draw_call_detail(const Sess& F, float x0, float W, float detail_h){
    modview::detail_begin("dmr", x0, W, detail_h);
    char b[48];
    snprintf(b,sizeof(b),"%u",F.src); modview::kv("Src:", b, src_col(F.src), false);
    snprintf(b,sizeof(b),"%s%u",F.ctype==1?"->":"",F.tg); modview::kv("TG:", b, F.ctype==1?C_PRIV:C_TG);
    { char u[12],dn[12]; hms(F.up,u); hms(F.down,dn); snprintf(b,sizeof(b),"%s - %s",u,dn); modview::kv("Time:", b, C_TEXT); }
    snprintf(b,sizeof(b),"%.1fs",(F.down-F.up)/1000.0); modview::kv("Dur:", b, C_TEXT);
    { const char* ct=dmr_calltype_name(F.ctype); if(ct[0]) modview::kv("Call:", ct, C_TEXT); }
    if(F.fid>=0){ const char* fn=dmr_fid_name(F.fid); if(fn[0]) snprintf(b,sizeof(b),"%s",fn); else snprintf(b,sizeof(b),"0x%02X",F.fid);
        modview::kv("Vendor:", b, C_TEXT); }
    if(F.enc){
        const char* an = F.alg>=0 ? dmr_alg_name(F.alg) : "";
        if(an[0]) snprintf(b,sizeof(b),"%s",an); else if(F.alg>=0) snprintf(b,sizeof(b),"0x%02X",F.alg); else snprintf(b,sizeof(b),"yes");
        if(F.key>=0){ size_t l=strlen(b); snprintf(b+l,sizeof(b)-l,"  key %d",F.key); }
        modview::kv("Enc:", b, C_ENC, false);
    } else modview::kv("Enc:", "clear", C_TEXT, false);
    { char o[32]; dmr_svc_str(F.svc,o,sizeof(o)); if(o[0]) modview::kv("Opts:", o, F.emg()?C_EMG:C_TEXT); }
    if(F.q>=0.f) modview::kv("Quality:", q_word(F.q), q_col(F.q));
    if(F.slot>0){ snprintf(b,sizeof(b),"TS%d",F.slot); modview::kv("Slot:", b, C_TEXT); }
    if(F.cc>=0){ snprintf(b,sizeof(b),"%d",F.cc); modview::kv("CC:", b, C_TEXT); }
    if(F.data()){
        const char* sn = F.sap>=0 ? dmr_sap_name(F.sap) : dmr_dpf_name(F.dpf);
        if(sn[0]) snprintf(b,sizeof(b),"%s",sn); else snprintf(b,sizeof(b),"%d",F.sap>=0?F.sap:F.dpf);
        if(F.blocks>=0){ size_t l=strlen(b); snprintf(b+l,sizeof(b)-l,"  %d blocks",F.blocks); }
        modview::kv("Data:", b, C_DATA);
    }
    modview::detail_end();
}
} // anonymous

void draw_content(FFTViewer& v, bool just_opened){
    ImGuiIO& io = ImGui::GetIO();
    bool remote = bewe_mod_my_station()[0] != 0;
    if(just_opened && !remote) local_load_today(v);
    const float th = ImGui::GetTextLineHeight();

    ImVec2 avail = ImGui::GetContentRegionAvail();
    float W=avail.x, H=avail.y, x0=ImGui::GetCursorPosX(), y_start=ImGui::GetCursorPosY();
    bool win_focus = ImGui::IsWindowFocused(ImGuiFocusedFlags_RootAndChildWindows);

    static std::set<std::string> sel; static std::string anchor;
    static std::string focus_key; static int focus_idx=-1;
    static uint32_t sel_tg=0; static bool has_sel=false;
    static int gsort_col=2; static bool gsort_asc=false;          // 기본: 최근 활동순
    static bool show_all=false;                                   // 음성 없는 TG 도 표시
    static uint64_t rec_play_pending=0;
    static bool rec_atexit=false;
    if(!rec_atexit){ atexit(dmr_rec_cleanup); rec_atexit=true; }
    static bool atb=true; static size_t lastn=0;

    auto on_clear=[&](){ std::lock_guard<std::mutex> lk(mtx); log.clear(); sel.clear(); anchor.clear(); focus_key.clear(); focus_idx=-1; has_sel=false; };
    modview::space_toggle_recv(v, "dmr", remote, win_focus, on_clear);
    bool focus_filter = win_focus && !io.WantTextInput &&
        ((io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_F,false)) || ImGui::IsKeyPressed(ImGuiKey_Tab,false));

    int total; { std::lock_guard<std::mutex> lk(mtx); total=(int)log.size(); }
    modview::header_bar(v, "dmr", filter, sizeof(filter), total, remote, focus_filter, on_clear);

    // ── 세션/TG 집계 (캐시: n/last_t/filter/정렬/All 게이팅) ──
    static std::vector<Sess> sess;
    static std::vector<Tg>   tgs;
    static int64_t last_rec_t=0;
    bool hist = remote && bewe_mod_hist_mode("dmr", nullptr);
    {
        static size_t c_n=(size_t)-1; static int64_t c_last=-1; static char c_filter[64]={'\xff'};
        static int c_sc=-99; static bool c_asc=false, c_all=false; static double c_ms=0;
        double vnow=ImGui::GetTime()*1000.0;
        static std::vector<DmrRecord> snap; bool do_agg=false; int64_t last_t=0;
        // 데이터락은 log 스냅샷 복사까지만 + 250ms 스로틀 (매 프레임 전로그 재집계 방지)
        { std::lock_guard<std::mutex> lk(mtx);
          size_t n_now=log.size(); last_t=n_now?log.back().t_ms:0;
          bool sigchg=n_now!=c_n||last_t!=c_last||strncmp(c_filter,filter,sizeof(c_filter))||c_sc!=gsort_col||c_asc!=gsort_asc||c_all!=show_all;
          if(sigchg && vnow-c_ms>=250){ snap.assign(log.begin(),log.end()); do_agg=true;
              c_n=n_now; c_last=last_t; strncpy(c_filter,filter,sizeof(c_filter)-1); c_filter[63]=0;
              c_sc=gsort_col; c_asc=gsort_asc; c_all=show_all; c_ms=vnow; } }
        if(do_agg){
            size_t N=snap.size();
            std::vector<Sess> sv; sv.reserve(256);
            std::unordered_map<uint64_t,int> open; open.reserve(512);
            std::unordered_map<uint64_t,int> ridx; ridx.reserve(512);   // 녹음 ID → 세션 (통화 = 녹음 단위)
            for(size_t i=0;i<N;i++){
                const DmrRecord& m=snap[i];
                if(m.vframes>0){                          // 통화 종료 요약 → 같은 녹음 세션에 품질·길이 부착
                    if(!m.rec_id) continue;
                    auto rr=ridx.find(m.rec_id);
                    if(rr!=ridx.end()){ Sess& s2=sv[rr->second]; s2.q=m.ambe_err; s2.ended=true; s2.vf=m.vframes;
                        if(m.dst_id) s2.tg=m.dst_id; if(m.src_id) s2.src=m.src_id; }   // 요약의 ID 는 음성 구간에서 모은 값 — 같은 시간대 다른 무전기의 종료 LC 보다 정확
                    continue;
                }
                if(m.dst_id==0) continue;
                // Voice LC Header / Term LC 는 RS(12,9) 통과분(fid>=0)만 신원을 믿는다 — 실패분은 src/dst 가 쓰레기라 가짜 TG 를 만든다
                const bool lc_rec = m.is_voice && (m.data_type==1||m.data_type==2);
                if(lc_rec && m.fid<0) continue;
                if(!match(m,filter)) continue;
                uint64_t key=((uint64_t)m.dst_id<<32) ^ ((uint64_t)m.src_id<<8) ^ (uint64_t)(m.slot&0xFF);
                int si=-1;
                if(m.rec_id){
                    // 같은 녹음 ID = 같은 통화 (음성 레코드가 드물어 시간 간격이 길어도 한 통화). 다른 ID 는 절대 합치지 않음.
                    auto rr=ridx.find(m.rec_id);
                    if(rr!=ridx.end()) si=rr->second;
                    else { auto it=open.find(key);   // 녹음 ID 없이 먼저 온 헤더 세션이 있으면 그 통화로 이어받는다
                           if(it!=open.end() && sv[it->second].rec_id==0 && m.t_ms - sv[it->second].down <= GAP_MS) si=it->second; }
                } else {
                    auto it=open.find(key);
                    if(it!=open.end() && m.t_ms - sv[it->second].down <= GAP_MS) si=it->second;
                }
                if(si<0){
                    Sess S; S.tg=m.dst_id; S.src=m.src_id; S.slot=m.slot;
                    S.cc=m.color_code; S.ctype=m.call_type; S.up=S.down=m.t_ms;
                    if(m.rec_id && (int64_t)m.rec_id < m.t_ms) S.up=(int64_t)m.rec_id;   // 통화 시작 = 녹음 시작
                    S.ch=m.ch; strncpy(S.station, m.station_id, sizeof(S.station)-1);
                    si=(int)sv.size(); sv.push_back(S);
                }
                open[key]=si;
                Sess& S=sv[si]; if(m.t_ms>S.down) S.down=m.t_ms;
                if(m.station_id[0]) strncpy(S.station, m.station_id, sizeof(S.station)-1);
                if(m.color_code>=0) S.cc=m.color_code;
                if(m.slot>0) S.slot=m.slot;
                if(m.call_type>=0) S.ctype=m.call_type;
                if(m.enc) S.enc=true;
                if(m.rec_id){ S.rec_id=m.rec_id; S.no_fetch=m.no_fetch; ridx[m.rec_id]=si; }
                sess_from(S, m);
            }
            for(auto& S : sv) if(S.vf>0 && S.rec_id){                 // 실제 통화 구간 = 녹음 시작 + 프레임수 x 20ms (재생 길이와 일치)
                S.up=(int64_t)S.rec_id; S.down=S.up+(int64_t)S.vf*20; }
            for(auto& S : sv) if(S.down<=S.up && S.ended) S.voice=false;   // 0초(단일 버스트) 통화는 음성 아님
            std::vector<Tg> tv; tv.reserve(128);
            std::unordered_map<uint32_t,int> tidx; tidx.reserve(256);
            for(int i=0;i<(int)sv.size();i++){
                const Sess& S=sv[i];
                auto it=tidx.find(S.tg); int gi;
                if(it==tidx.end()){ Tg T; T.tg=S.tg; gi=(int)tv.size(); tidx[S.tg]=gi; tv.push_back(T); }
                else gi=it->second;
                Tg& T=tv[gi]; T.si.push_back(i);
                if(S.voice){ T.calls++; T.talk+=S.down-S.up; }
                T.enc|=S.enc; T.emg|=S.emg(); T.data|=S.data();
                if(S.fid>=0) T.fid=S.fid;
                if(S.down>=T.last){ T.last=S.down; T.cc=S.cc; T.ctype=S.ctype; }
            }
            if(!show_all) tv.erase(std::remove_if(tv.begin(),tv.end(),[](const Tg& T){ return T.calls==0 && !T.data; }), tv.end());
            auto cmp=[&](const Tg& a,const Tg& b)->int{
                switch(gsort_col){
                    case 0:  return a.tg<b.tg?-1:(a.tg>b.tg?1:0);
                    case 3:  return a.calls-b.calls;
                    case 4:  return a.talk<b.talk?-1:(a.talk>b.talk?1:0);
                    default: return a.last<b.last?-1:(a.last>b.last?1:0);   // Activity / Last
                }
            };
            if(gsort_col>=0) std::stable_sort(tv.begin(),tv.end(),[&](const Tg&a,const Tg&b){ int c=cmp(a,b); return gsort_asc? c<0:c>0; });
            sess.swap(sv); tgs.swap(tv);
            focus_idx=-1;
            if(!focus_key.empty()) for(int i=(int)sess.size()-1;i>=0;i--) if(sess_key(sess[i])==focus_key){ focus_idx=i; break; }
            last_rec_t=last_t;
        }
    }
    // 기준 시각: 라이브 = 현재 시각, 과거조회 = 그 날 마지막 레코드
    int64_t now = hist ? last_rec_t : (int64_t)std::chrono::duration_cast<std::chrono::milliseconds>(
                      std::chrono::system_clock::now().time_since_epoch()).count();
    auto is_live=[&](const Sess& S){ return !hist && S.voice && !S.ended && now-S.down < LIVE_MS; };

    // ── LIVE 줄: 지금 말하는 통화 / 없으면 마지막 통화 ──
    if(!hist){
        const float LH=30.f;
        ImGui::SetCursorPosX(x0);
        ImGui::PushStyleColor(ImGuiCol_ChildBg, ImVec4(0.08f,0.09f,0.12f,1.f));
        ImGui::BeginChild("##dmr_live", ImVec2(W,LH), false);
        ImDrawList* ldl=ImGui::GetWindowDrawList();
        ImGui::SetCursorPos(ImVec2(12,(LH-th)*0.5f));
        int shown=0;
        for(int i=(int)sess.size()-1; i>=0 && i>=(int)sess.size()-200 && shown<3; i--){
            const Sess& S=sess[i]; if(!is_live(S)) continue;
            if(shown) ImGui::SameLine(0,32);
            ImVec2 p=ImGui::GetCursorScreenPos();
            ldl->AddCircleFilled(ImVec2(p.x+5,p.y+th*0.5f), 4.5f, ImGui::GetColorU32(C_LIVE));
            ImGui::SetCursorScreenPos(ImVec2(p.x+16,p.y));
            tg_text("", S.tg, S.ctype);
            ImGui::SameLine(0,12); ImGui::TextColored(src_col(S.src), "%u", S.src);
            ImGui::SameLine(0,12); ImGui::TextColored(C_LIVE, "%.1fs", (now-S.up)/1000.0);
            if(S.emg()||S.enc){ ImGui::SameLine(0,10); if(S.emg()) badge("EMG",C_EMG); if(S.enc) badge("ENC",C_ENC); ImGui::NewLine(); }
            shown++;
        }
        if(!shown){
            const Sess* L=nullptr;
            for(int i=(int)sess.size()-1;i>=0;i--) if(sess[i].voice){ L=&sess[i]; break; }
            ImGui::TextColored(C_FAINT,"IDLE");
            if(L){
                char ag[24]; ago_str(now-L->down,ag,sizeof(ag));
                ImGui::SameLine(0,16); ImGui::TextColored(C_DIM,"last call %s", ag);
                ImGui::SameLine(0,12); tg_text("", L->tg, L->ctype);
                ImGui::SameLine(0,10); ImGui::TextColored(src_col(L->src), "%u", L->src);
                char d[16]; dur_str(L->down-L->up,d,sizeof(d)); ImGui::SameLine(0,10); ImGui::TextColored(C_DIM,"%s",d);
            }
        }
        ImGui::EndChild(); ImGui::PopStyleColor();
    }
    ImDrawList* dl = ImGui::GetWindowDrawList();

    float detail_h = focus_idx>=0 ? 64.f : 0.f;
    float used = ImGui::GetCursorPosY() - y_start;
    float upper_h = H - used - detail_h - 8; if(upper_h<80) upper_h=80;

    static float split=0.43f;
    float tw;
    if(W < 420+300+6) tw=W*0.5f;
    else { tw=W*split; if(tw<420)tw=420; if(tw>W-300)tw=W-300; }
    float rightw=W-tw-6; if(rightw<10)rightw=10; if(tw<10)tw=10;

    ImGuiTableFlags tf = ImGuiTableFlags_ScrollY|ImGuiTableFlags_RowBg|ImGuiTableFlags_BordersInnerV;
    const float bar_h = ImGui::GetFrameHeightWithSpacing();   // 각 패널 위 한 줄 (제목/요약)

    // ── 좌측: TG 목록 ──
    ImGui::SetCursorPosX(x0);
    ImGui::BeginGroup();
    ImGui::AlignTextToFramePadding(); ImGui::TextColored(C_DIM,"TALKGROUPS"); ImGui::SameLine(0,8);
    ImGui::TextColored(C_FAINT,"%d",(int)tgs.size()); ImGui::SameLine(0,16);
    ImGui::Checkbox("All##dmr_all",&show_all);
    if(ImGui::BeginTable("##dmr_tg", 6, tf, ImVec2(tw, upper_h-bar_h))){
        ImGui::TableSetupScrollFreeze(1,1);
        ImGui::TableSetupColumn("TG",       ImGuiTableColumnFlags_WidthFixed, 112);
        ImGui::TableSetupColumn("Activity", ImGuiTableColumnFlags_WidthStretch);
        ImGui::TableSetupColumn("Last",     ImGuiTableColumnFlags_WidthFixed, 64);
        ImGui::TableSetupColumn("Calls",    ImGuiTableColumnFlags_WidthFixed, 44);
        ImGui::TableSetupColumn("Talk",     ImGuiTableColumnFlags_WidthFixed, 64);
        ImGui::TableSetupColumn("",         ImGuiTableColumnFlags_WidthFixed, 96);
        modview::sortable_headers(6, gsort_col, gsort_asc, 0);

        ImGuiListClipper clip; clip.Begin((int)tgs.size());
        while(clip.Step()) for(int r=clip.DisplayStart;r<clip.DisplayEnd;r++){
            const Tg& T=tgs[r];
            ImGui::TableNextRow();
            bool selrow = has_sel && T.tg==sel_tg;
            bool live=false;
            for(int k=(int)T.si.size()-1;k>=0 && k>=(int)T.si.size()-4;k--) if(is_live(sess[T.si[k]])){ live=true; break; }
            // col0: 선택 + live 점 + TG
            ImGui::TableSetColumnIndex(0);
            ImVec2 rp=ImGui::GetCursorPos();
            if(modview::row_select(r, selrow)){
                sel_tg=T.tg; has_sel=true; atb=true;
                if(!T.si.empty()){ focus_idx=T.si.back(); focus_key=sess_key(sess[focus_idx]); sel.clear(); sel.insert(focus_key); anchor=focus_key; }
            }
            ImGui::SetCursorPos(rp);
            { ImVec2 sp=ImGui::GetCursorScreenPos();
              if(live) dl->AddCircleFilled(ImVec2(sp.x+5,sp.y+th*0.5f), 3.5f, ImGui::GetColorU32(C_LIVE)); }
            ImGui::SetCursorPos(ImVec2(rp.x+14, rp.y));
            tg_text("", T.tg, T.ctype);
            // col1: 최근 60분 활동 막대 (통화 1건 = 1칸; 암호 주황, 비상 빨강, 데이터 청록)
            ImGui::TableSetColumnIndex(1);
            { ImVec2 p=ImGui::GetCursorScreenPos(); float w=ImGui::GetContentRegionAvail().x;
              ImVec2 a(p.x, p.y+2), b(p.x+w, p.y+th-2);
              dl->AddRectFilled(a, b, IM_COL32(32,36,44,255), 2.f);
              for(int k=(int)T.si.size()-1;k>=0;k--){
                  const Sess& S=sess[T.si[k]];
                  if(now-S.down > WIN_MS) break;
                  if(!S.voice && !S.data()) continue;
                  float x1=b.x-(float)(now-S.up)/WIN_MS*w, x2=b.x-(float)(now-S.down)/WIN_MS*w;
                  if(x1<a.x) x1=a.x;
                  if(x2<x1+1.5f) x2=x1+1.5f;
                  if(x2>b.x) x2=b.x;
                  ImVec4 c = S.emg()?C_EMG : S.enc?C_ENC : S.data()?C_DATA : C_LIVE;
                  dl->AddRectFilled(ImVec2(x1,a.y+1), ImVec2(x2,b.y-1), ImGui::GetColorU32(c));
              }
              ImGui::Dummy(ImVec2(w,th)); }
            char b[24];
            ImGui::TableSetColumnIndex(2); ago_str(now-T.last,b,sizeof(b)); modview::cell(b, live?C_LIVE:C_TEXT);
            ImGui::TableSetColumnIndex(3); if(T.calls){ snprintf(b,sizeof(b),"%d",T.calls); modview::cell(b); } else modview::cell("-",C_FAINT);
            ImGui::TableSetColumnIndex(4); if(T.calls){ dur_str(T.talk,b,sizeof(b)); modview::cell(b); } else modview::cell("-",C_FAINT);
            ImGui::TableSetColumnIndex(5);
            if(T.emg)  badge("EMG",C_EMG);
            if(T.enc)  badge("ENC",C_ENC);
            if(T.data) badge("DATA",C_DATA);
        }
        ImGui::EndTable();
    }
    ImGui::EndGroup();

    // ── 스플리터 ──
    ImGui::SameLine(0,0);
    ImGui::InvisibleButton("##dmr_split", ImVec2(6, upper_h));
    if(ImGui::IsItemActive()){ split += io.MouseDelta.x/(W>1?W:1); if(split<0.25f)split=0.25f; if(split>0.75f)split=0.75f; }
    if(ImGui::IsItemHovered()||ImGui::IsItemActive()){
        ImVec2 a=ImGui::GetItemRectMin(), b=ImGui::GetItemRectMax();
        dl->AddRectFilled(ImVec2((a.x+b.x)*0.5f-1,a.y),ImVec2((a.x+b.x)*0.5f+1,b.y),IM_COL32(120,140,160,200));
        ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW);
    }

    // ── 우측: 선택 TG 의 통화 (화자별 색, 오래된 → 최신) ──
    ImGui::SameLine(0,0);
    ImGui::BeginGroup();
    const Tg* ST=nullptr;
    if(has_sel) for(const auto& T : tgs) if(T.tg==sel_tg){ ST=&T; break; }
    static std::vector<int> rvis; rvis.clear();      // 세션 인덱스, 음수 = 조용 구간 구분선(-1-초)
    std::vector<std::pair<uint32_t,int>> top_src;
    ImGui::AlignTextToFramePadding();
    if(ST){
        bool voiced = ST->calls>0 || ST->data;           // 음성/데이터 있는 TG 는 그것만, 없으면 전부
        const Sess* prev=nullptr;
        std::unordered_map<uint32_t,int> cnt;
        for(int i : ST->si){
            const Sess& S=sess[i];
            if(voiced && !S.voice && !S.data()) continue;
            if(prev && S.up-prev->down > QUIET_MS) rvis.push_back(-1-(int)std::min<int64_t>((S.up-prev->down)/1000, 2000000000));
            rvis.push_back(i); prev=&S;
            if(S.voice) cnt[S.src]++;
        }
        top_src.assign(cnt.begin(), cnt.end());
        std::sort(top_src.begin(), top_src.end(), [](const auto& a,const auto& b){ return a.second>b.second; });
        tg_text("TG ", ST->tg, ST->ctype);
        ImGui::SameLine(0,16); ImGui::TextColored(C_DIM, "%s", ST->ctype==1?"Individual":"Group");
        if(ST->cc>=0){ ImGui::SameLine(0,14); ImGui::TextColored(C_DIM, "CC %d", ST->cc); }
        if(ST->fid>=0){ const char* fn=dmr_fid_name(ST->fid); ImGui::SameLine(0,14);
            if(fn[0]) ImGui::TextColored(C_DIM,"%s",fn); else ImGui::TextColored(C_DIM,"0x%02X",ST->fid); }
        char d[16]; dur_str(ST->talk,d,sizeof(d));
        ImGui::SameLine(0,14); ImGui::TextColored(C_DIM, "%d calls", ST->calls);
        ImGui::SameLine(0,14); ImGui::TextColored(C_DIM, "%s talk", d);
        ImGui::SameLine(0,14); ImGui::TextColored(C_DIM, "%d radios", (int)top_src.size());
        // 많이 말한 무전기 (색 = 아래 목록의 화자 색)
        for(int n=0; n<(int)top_src.size() && n<6; n++){
            ImGui::SameLine(0, n?18:28);
            ImVec2 p=ImGui::GetCursorScreenPos();
            dl->AddRectFilled(ImVec2(p.x,p.y+3), ImVec2(p.x+9,p.y+12), ImGui::GetColorU32(src_col(top_src[n].first)), 2.f);
            ImGui::SetCursorScreenPos(ImVec2(p.x+14,p.y));
            ImGui::TextColored(C_TEXT, "%u", top_src[n].first); ImGui::SameLine(0,5); ImGui::TextColored(C_DIM, "%d", top_src[n].second);
        }
    } else {
        ImGui::TextColored(C_FAINT, "TG");
    }
    if(ImGui::BeginTable("##dmr_sess", 6, tf, ImVec2(rightw, upper_h-bar_h))){
        ImGui::TableSetupScrollFreeze(0,1);
        ImGui::TableSetupColumn("Time",  ImGuiTableColumnFlags_WidthFixed, 66);
        ImGui::TableSetupColumn("",      ImGuiTableColumnFlags_WidthFixed, 44);   // Play + 품질 점
        ImGui::TableSetupColumn("Src",   ImGuiTableColumnFlags_WidthFixed, 86);
        ImGui::TableSetupColumn("Dur",   ImGuiTableColumnFlags_WidthStretch);
        ImGui::TableSetupColumn("Slot",  ImGuiTableColumnFlags_WidthFixed, 40);
        ImGui::TableSetupColumn("",      ImGuiTableColumnFlags_WidthFixed, 96);
        ImGui::TableHeadersRow();

        ImGuiListClipper rc; rc.Begin((int)rvis.size());
        while(rc.Step()) for(int r=rc.DisplayStart;r<rc.DisplayEnd;r++){
            ImGui::TableNextRow();
            if(rvis[r]<0){                                  // 조용 구간 구분선
                char g[24]; dur_str((int64_t)(-1-rvis[r])*1000,g,sizeof(g));
                ImGui::TableSetColumnIndex(0); ImGui::TextColored(C_FAINT,"%s quiet",g);
                continue;
            }
            const Sess& S=sess[rvis[r]];
            std::string k=sess_key(S);
            ImGui::TableSetColumnIndex(0);
            ImVec2 rp=ImGui::GetCursorPos();
            if(modview::row_select(rvis[r], sel.count(k)>0)){
                modview::apply_click(sel, anchor, k, r, [&](int i){ return rvis[i]<0?std::string():sess_key(sess[rvis[i]]); },
                                     (int)rvis.size(), io.KeyCtrl, io.KeyShift);
                if(sel.empty()){ focus_key.clear(); focus_idx=-1; } else { focus_key=k; focus_idx=rvis[r]; }
            }
            ImGui::SetCursorPos(rp);
            char up[12]; hms(S.up,up); ImGui::TextColored(C_DIM,"%s",up);
            // col1: Play / 품질 점
            ImGui::TableSetColumnIndex(1);
            std::string rpath; int rst=0; bool playing=false;
            bool can_play = S.rec_id && !S.no_fetch && S.voice;
            if(can_play){
                rst = dmr_rec_state(S.rec_id, rpath);
                playing = rst==2 && !rpath.empty() && v.audio_player && v.audio_player->active() && v.audio_player->path()==rpath;
            }
            ImGui::PushID(rvis[r]);
            if(can_play){
                if(rst==3) ImGui::TextColored(C_FAINT,"-");                        // 호스트에 파일없음
                else if(playing){
                    ImGui::PushStyleColor(ImGuiCol_Button, (ImVec4)ImColor(40,150,70));
                    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(4,0));
                    if(ImGui::Button("##stop", ImVec2(th+4,th))) v.audio_player->stop();
                    { ImVec2 a=ImGui::GetItemRectMin(), b=ImGui::GetItemRectMax();
                      dl->AddRectFilled(ImVec2(a.x+6,a.y+4), ImVec2(b.x-6,b.y-4), IM_COL32(230,235,240,255)); }
                    ImGui::PopStyleVar(); ImGui::PopStyleColor();
                } else if(rec_play_pending==S.rec_id && rst!=2){
                    ImGui::TextColored(C_WARN,"...");
                } else {
                    ImGui::PushStyleColor(ImGuiCol_Button,        (ImVec4)ImColor(45,95,150));
                    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, (ImVec4)ImColor(58,120,185));
                    ImGui::PushStyleColor(ImGuiCol_ButtonActive,  (ImVec4)ImColor(70,140,210));
                    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(4,0));
                    if(ImGui::ArrowButton("##play", ImGuiDir_Right)){
                        if(rst==2 && !rpath.empty()){
                            if(!v.audio_player) v.audio_player=std::make_unique<AudioPlayback>();
                            v.audio_player->start(rpath, AUDIO_SR);
                        } else {
                            bewe_mod_rec_request("dmr", S.station, S.ch, S.rec_id);
                            rec_play_pending = S.rec_id;
                        }
                    }
                    ImGui::PopStyleVar(); ImGui::PopStyleColor(3);
                }
                ImGui::SameLine(0,8);
            }
            if(S.q>=0.f){ ImVec2 p=ImGui::GetCursorScreenPos();
                dl->AddCircleFilled(ImVec2(p.x+4,p.y+th*0.5f), 4.f, ImGui::GetColorU32(q_col(S.q))); }
            ImGui::PopID();
            // col2: 화자
            ImGui::TableSetColumnIndex(2);
            { ImVec2 p=ImGui::GetCursorScreenPos(); ImVec4 c=src_col(S.src);
              dl->AddRectFilled(ImVec2(p.x,p.y+3), ImVec2(p.x+9,p.y+12), ImGui::GetColorU32(c), 2.f);
              ImGui::SetCursorScreenPos(ImVec2(p.x+14,p.y)); ImGui::TextColored(c,"%u",S.src); }
            // col3: 길이 막대 (재생 중이면 진행 막대, 음성 아니면 종류)
            ImGui::TableSetColumnIndex(3);
            { ImVec2 p=ImGui::GetCursorScreenPos(); float w=ImGui::GetContentRegionAvail().x-70; if(w<20) w=20;
              bool lv=is_live(S); int64_t du = lv ? now-S.up : S.down-S.up;
              ImVec4 c=src_col(S.src);
              float bw=w*(float)std::min<int64_t>(du,15000)/15000.f; if(bw<6) bw=6;
              if(playing){
                  float pos=v.audio_player->position_sec(), tot=v.audio_player->total_sec();
                  dl->AddRectFilled(ImVec2(p.x,p.y+3), ImVec2(p.x+bw,p.y+th-3), IM_COL32(40,60,48,255), 3.f);
                  dl->AddRectFilled(ImVec2(p.x,p.y+3), ImVec2(p.x+bw*(tot>0?pos/tot:0.f),p.y+th-3), IM_COL32(64,200,96,255), 3.f);
                  ImGui::SetCursorScreenPos(ImVec2(p.x+bw+6,p.y)); ImGui::TextColored(C_LIVE,"%.1f/%.1fs",pos,tot);
              } else if(S.voice){
                  dl->AddRectFilled(ImVec2(p.x,p.y+3), ImVec2(p.x+bw,p.y+th-3),
                      ImGui::GetColorU32(ImVec4(c.x*0.55f,c.y*0.55f,c.z*0.55f,1.f)), 3.f);
                  ImGui::SetCursorScreenPos(ImVec2(p.x+bw+6,p.y)); ImGui::TextColored(lv?C_LIVE:C_TEXT,"%.1fs",du/1000.0);
              } else {
                  char ty[32]; DmrRecord t{}; t.flco=S.flco; t.csbko=S.csbko; t.data_type=S.dtype; t.sap=S.sap; t.dpf=S.dpf;
                  type_str(t,ty,sizeof(ty)); ImGui::TextColored(C_FAINT,"%s",ty);
              } }
            ImGui::TableSetColumnIndex(4); if(S.slot>0){ char b[16]; snprintf(b,sizeof(b),"TS%d",S.slot); modview::cell(b,C_FAINT); }
            ImGui::TableSetColumnIndex(5);
            if(S.emg())  badge("EMG",C_EMG);
            if(S.enc)    badge("ENC",C_ENC);
            if(S.data()) badge("DATA",C_DATA);
        }
        bool grew = rvis.size()>lastn; lastn=rvis.size();
        modview::tail_follow(atb, grew);
        ImGui::EndTable();
    }
    ImGui::EndGroup();

    // ── 페치한 WAV 도착 시 자동재생 ──
    if(rec_play_pending){
        std::string pp; int s=dmr_rec_state(rec_play_pending, pp);
        if(s==2){ if(!pp.empty()){ if(!v.audio_player) v.audio_player=std::make_unique<AudioPlayback>();
                                   v.audio_player->start(pp, AUDIO_SR); } rec_play_pending=0; }
        else if(s==3) rec_play_pending=0;
    }

    // ── 세부: 선택 통화 ──
    if(focus_idx>=0 && focus_idx<(int)sess.size()){
        draw_call_detail(sess[focus_idx], x0, W, detail_h);
    }
}

} // namespace dmr_mod
