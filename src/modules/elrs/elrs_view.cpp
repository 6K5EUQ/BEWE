// ── ELRS 모듈 GUI: 탐지된 링크 목록 (UID·레이트·락·홉·CRC·텔레메트리) ─────────
// 한 행 = 한 링크(UID4,5 묶음)의 최신 1초 요약. 클릭 → 하단 세부(복구 UID/홉/텔레).
#include "elrs_module.hpp"
#include "../modview.hpp"
#include "../common/modview_map.hpp"
#include "module_api.hpp"
#include "fft_viewer.hpp"
#include "kst_time.hpp"
#include "bewe_paths.hpp"
#include <sys/stat.h>
#include <imgui.h>
#include <cstdio>
#include <cstring>
#include <cmath>
#include <cfloat>
#include <vector>
#include <string>
#include <unordered_map>
#include <algorithm>
#include <chrono>

namespace elrs_mod {
namespace {

void hms(int64_t ms, char* o){ time_t t=(time_t)(ms/1000); struct tm tv; KST::to_tm(t,tv); strftime(o,12,"%H:%M:%S",&tv); }

// 한 링크의 집계 (UID4,5 키)
struct Link {
    uint8_t u2,u3,u4,u5, locked; uint16_t lock_q, rate_idx;
    int64_t first, last;
    uint16_t nhop; uint32_t crc_n, crc_ok;
    ElrsRecord latest; char station[16];
    bool has_pos; double lat, lon; float alt; float yaw_deg;   // 마지막으로 본 위치/방위 (sticky)
    std::vector<float> trail; std::vector<int64_t> trail_t;   // lat,lon 교차 / 수신시각
    ElrsRecord att, bat, rc, hb, vfr, home, tgt, nav, mc;     // has_* 가 마지막으로 선 레코드 (sticky)
    std::vector<double> wp_ll;                                // 포착된 경로점 interleaved lat,lon (sticky)
};
uint32_t lkey(uint8_t u4,uint8_t u5){ return ((uint32_t)u4<<8)|u5; }

// ── 소형 MD5 (ELRS UID = md5("-DMY_BINDING_PHRASE=\"<문구>\"") 앞 6바이트) ────
struct MD5 {
    static uint32_t rol(uint32_t x,int c){ return (x<<c)|(x>>(32-c)); }
    static void hash(const uint8_t* msg, size_t len, uint8_t out[16]){
        static const uint32_t K[64]={
            0xd76aa478,0xe8c7b756,0x242070db,0xc1bdceee,0xf57c0faf,0x4787c62a,0xa8304613,0xfd469501,
            0x698098d8,0x8b44f7af,0xffff5bb1,0x895cd7be,0x6b901122,0xfd987193,0xa679438e,0x49b40821,
            0xf61e2562,0xc040b340,0x265e5a51,0xe9b6c7aa,0xd62f105d,0x02441453,0xd8a1e681,0xe7d3fbc8,
            0x21e1cde6,0xc33707d6,0xf4d50d87,0x455a14ed,0xa9e3e905,0xfcefa3f8,0x676f02d9,0x8d2a4c8a,
            0xfffa3942,0x8771f681,0x6d9d6122,0xfde5380c,0xa4beea44,0x4bdecfa9,0xf6bb4b60,0xbebfbc70,
            0x289b7ec6,0xeaa127fa,0xd4ef3085,0x04881d05,0xd9d4d039,0xe6db99e5,0x1fa27cf8,0xc4ac5665,
            0xf4292244,0x432aff97,0xab9423a7,0xfc93a039,0x655b59c3,0x8f0ccc92,0xffeff47d,0x85845dd1,
            0x6fa87e4f,0xfe2ce6e0,0xa3014314,0x4e0811a1,0xf7537e82,0xbd3af235,0x2ad7d2bb,0xeb86d391};
        static const int R[64]={7,12,17,22,7,12,17,22,7,12,17,22,7,12,17,22,
            5,9,14,20,5,9,14,20,5,9,14,20,5,9,14,20,
            4,11,16,23,4,11,16,23,4,11,16,23,4,11,16,23,
            6,10,15,21,6,10,15,21,6,10,15,21,6,10,15,21};
        uint32_t h0=0x67452301,h1=0xefcdab89,h2=0x98badcfe,h3=0x10325476;
        size_t nb=((len+8)/64+1)*64; std::vector<uint8_t> m(nb,0);
        memcpy(m.data(),msg,len); m[len]=0x80; uint64_t bl=(uint64_t)len*8;
        for(int i=0;i<8;i++) m[nb-8+i]=(uint8_t)(bl>>(8*i));
        for(size_t off=0;off<nb;off+=64){ uint32_t w[16];
            for(int i=0;i<16;i++) memcpy(&w[i],&m[off+i*4],4);
            uint32_t a=h0,b=h1,c=h2,d=h3;
            for(int i=0;i<64;i++){ uint32_t f; int g;
                if(i<16){ f=(b&c)|(~b&d); g=i; }
                else if(i<32){ f=(d&b)|(~d&c); g=(5*i+1)&15; }
                else if(i<48){ f=b^c^d; g=(3*i+5)&15; }
                else { f=c^(b|~d); g=(7*i)&15; }
                uint32_t t=d; d=c; c=b; b=b+rol(a+f+K[i]+w[g],R[i]); a=t; }
            h0+=a; h1+=b; h2+=c; h3+=d; }
        uint32_t hh[4]={h0,h1,h2,h3}; for(int i=0;i<4;i++) memcpy(out+i*4,&hh[i],4);
    }
};

// 바인딩 문구 사전: modules/elrs/phrases.txt (기지 공용 — 기지 폴더 밖) (1줄=1문구). md5 앞 6바이트 → UID.
// 전파로 받는 UID2..5 로 매칭하면 문구와 UID0,1 까지 확정된다 (MD5 단방향이라 역산 아님·후보 대조).
struct Phrase { char name[24]; uint8_t uid[6]; };
const std::vector<Phrase>& phrase_db(){
    static std::vector<Phrase> db; static bool loaded=false;
    if(loaded) return db; loaded=true;
    std::string dir=BEWEPaths::data_dir()+"/modules/elrs"; std::string path=dir+"/phrases.txt";
    FILE* f=fopen(path.c_str(),"rb");
    if(!f){ mkdir((BEWEPaths::data_dir()+"/modules").c_str(),0755); mkdir(dir.c_str(),0755);
        f=fopen(path.c_str(),"wb"); if(f){ fputs("# ELRS binding phrases (one per line). Matched phrase shows as the link name.\nshade01\n",f); fclose(f);}
        f=fopen(path.c_str(),"rb"); }
    if(!f) return db;
    char line[128];
    while(fgets(line,sizeof(line),f)){
        char* s=line; while(*s==' '||*s=='\t') s++;
        size_t n=strlen(s); while(n && (s[n-1]=='\n'||s[n-1]=='\r'||s[n-1]==' ')) s[--n]=0;
        if(!n || s[0]=='#') continue;
        std::string def=std::string("-DMY_BINDING_PHRASE=\"")+s+"\"";
        uint8_t dg[16]; MD5::hash((const uint8_t*)def.data(),def.size(),dg);
        Phrase p{}; strncpy(p.name,s,sizeof(p.name)-1); memcpy(p.uid,dg,6); db.push_back(p);
    }
    fclose(f); return db;
}
// u2..5 매칭 → 문구·전체UID. 미매칭이면 nullptr.
const Phrase* phrase_match(uint8_t u2,uint8_t u3,uint8_t u4,uint8_t u5){
    for(const Phrase& p : phrase_db())
        if(p.uid[2]==u2&&p.uid[3]==u3&&p.uid[4]==u4&&p.uid[5]==u5) return &p;
    return nullptr;
}

bool match(const Link& L, const char* f){
    if(!f||!f[0]) return true;
    char u[32]; snprintf(u,sizeof(u),"%d,%d,%d,%d",L.u2,L.u3,L.u4,L.u5);
    return modview::ci_find(u,f)||modview::ci_find(elrs_rate_name((uint8_t)L.rate_idx),f)||modview::ci_find(L.station,f);
}
} // anon

void draw_content(FFTViewer& v, bool just_opened){
    ImGuiIO& io = ImGui::GetIO();
    bool remote = bewe_mod_my_station()[0] != 0;
    if(just_opened && !remote) local_load_today(v);

    bool win_focus = ImGui::IsWindowFocused(ImGuiFocusedFlags_RootAndChildWindows);
    static uint32_t sel=0;        // 선택 링크 (u4<<8|u5), 0=없음
    int total; { std::lock_guard<std::mutex> lk(mtx); total=(int)log.size(); }

    auto on_clear=[&](){ std::lock_guard<std::mutex> lk(mtx); log.clear(); log_gen++; sel=0; };
    modview::space_toggle_recv(v, "elrs", remote, win_focus, on_clear);
    bool focus_filter = win_focus && !io.WantTextInput &&
        ((io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_F,false)) || ImGui::IsKeyPressed(ImGuiKey_Tab,false));
    modview::header_bar(v, "elrs", filter, sizeof(filter), total, remote, focus_filter, on_clear,
                        false, false, nullptr, false, false, nullptr, /*show_filter=*/false);

    // ── 링크 집계 (UID4,5 묶음; 최신 레코드 + 누계) ──
    static std::vector<Link> links;
    static uint64_t c_gen=~0ull; static double c_ms=0;
    double vnow=ImGui::GetTime()*1000.0;
    {
        // 데이터락은 log 스냅샷 복사까지만 잡는다 — 집계(해시맵)는 락 밖에서 (on_data 경합 최소화).
        static std::vector<ElrsRecord> snap; bool do_agg=false;
        { std::lock_guard<std::mutex> lk(mtx);
          if(log_gen!=c_gen && vnow-c_ms>=250){ snap.assign(log.begin(),log.end()); c_gen=log_gen; c_ms=vnow; do_agg=true; } }
        if(do_agg){
            std::unordered_map<uint32_t,int> idx; std::vector<Link> g;
            for(const ElrsRecord& m : snap){
                if(!m.uid4 && !m.uid5 && !m.locked) continue;   // 미식별 레코드는 묶을 키 없음
                uint32_t k=lkey(m.uid4,m.uid5);
                auto it=idx.find(k); int gi;
                if(it==idx.end()){ gi=(int)g.size(); idx[k]=gi;
                    Link L{}; L.yaw_deg=-1.f; L.u4=m.uid4; L.u5=m.uid5; L.first=m.t_ms; g.push_back(L); }
                else gi=it->second;
                Link& L=g[gi];
                L.last=m.t_ms; L.latest=m; strncpy(L.station,m.station,sizeof(L.station)-1);
                L.rate_idx=m.rate_idx; L.nhop=m.nhop; L.crc_n+=m.crc_n; L.crc_ok+=m.crc_ok;
                if(m.has_pos){ L.has_pos=true; L.lat=m.lat; L.lon=m.lon; L.alt=m.alt;
                    size_t n=L.trail.size();
                    if(n<2 || fabs(L.trail[n-2]-m.lat)>1e-5 || fabs(L.trail[n-1]-m.lon)>1e-5){
                        if(L.trail_t.size()>=400){ L.trail.erase(L.trail.begin(),L.trail.begin()+200); L.trail_t.erase(L.trail_t.begin(),L.trail_t.begin()+100); }
                        L.trail.push_back((float)m.lat); L.trail.push_back((float)m.lon); L.trail_t.push_back(m.t_ms); } }
                if(m.has_att) L.att=m;
                if(m.has_bat) L.bat=m;
                if(m.has_rc)  L.rc=m;
                if(m.has_hb)  L.hb=m;
                if(m.has_vfr) L.vfr=m;
                if(m.has_home) L.home=m;
                if(m.has_tgt) L.tgt=m;
                if(m.has_nav) L.nav=m;
                if(m.has_mc)  L.mc=m;
                if(m.has_wp){ L.wp_ll.clear(); for(int i=0;i<m.wp_n&&i<8;i++){ L.wp_ll.push_back(m.wp_lat[i]); L.wp_ll.push_back(m.wp_lon[i]); } }
                if(m.has_att){ float y=m.yaw*57.2958f; y=fmodf(y,360.f); if(y<0) y+=360.f; L.yaw_deg=y; }
                if(m.locked){ L.locked=1; L.u2=m.uid2; L.u3=m.uid3; L.lock_q=m.lock_q; }
            }
            links.swap(g);
        }
    }

    // ── 좌(카드+세부) | 우(지도) ──
    ImVec4 K(0.55f,0.62f,0.72f,1.f), V(0.85f,0.85f,0.9f,1.f), D(0.45f,0.47f,0.52f,1.f);
    const ImU32 C_LIVE=IM_COL32(90,200,110,255), C_ID=IM_COL32(215,190,100,255),
                C_LOST=IM_COL32(110,110,118,255), C_ARM=IM_COL32(240,110,80,255);
    const int64_t LOST_MS=10000;
    int64_t now_ms=(int64_t)std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
    static modview_map::MapView mv;
    static float split_tw=-1.f;
    float W=ImGui::GetContentRegionAvail().x, H=ImGui::GetContentRegionAvail().y;
    float tw = split_tw>0.f ? split_tw : 400.f;
    if(tw>W-50) tw=W-50; if(tw<300) tw=300;
    float mapw=W-tw-6; if(mapw<10) mapw=10;
    // 불투명 배경 — 모듈 패널이 메인 워터폴/스펙트럼 위를 완전히 덮는다 (비침 방지)
    { ImVec2 p0=ImGui::GetCursorScreenPos();
      ImGui::GetWindowDrawList()->AddRectFilled(p0,ImVec2(p0.x+W,p0.y+H),IM_COL32(18,20,25,255)); }

    // 드론별 상태: 0=수신 1=식별중 2=끊김
    enum { ST_LIVE=0, ST_ID=1, ST_LOST=2 };
    auto st_of=[&](const Link& L){ if(now_ms-L.last>LOST_MS) return (int)ST_LOST; return L.locked?(int)ST_LIVE:(int)ST_ID; };
    auto armed=[&](const Link& L){ return st_of(L)!=ST_LOST && L.rc.has_rc && L.rc.rc_arm && now_ms-L.rc.t_ms<LOST_MS; };
    auto quality=[&](const Link& L)->float{
        if(st_of(L)==ST_LOST) return 0.f;
        float q = L.locked ? L.lock_q/1000.f : 0.2f;
        const ElrsRecord& m=L.latest; if(m.crc_n) q*= (float)m.crc_ok/m.crc_n;
        return q; };
    auto sname=[](const Link& L, char* o, size_t n){
        const Phrase* p = L.locked ? phrase_match(L.u2,L.u3,L.u4,L.u5) : nullptr;
        if(p) snprintf(o,n,"%s",p->name); else snprintf(o,n,"%d-%d",L.u4,L.u5); };
    auto mode_str=[&](const Link& L)->const char*{
        if(!L.hb.has_hb || now_ms-L.hb.t_ms>LOST_MS) return nullptr;
        const char* s=elrs_mode_name(L.hb.ap_type,L.hb.custom_mode); return s[0]=='?'?nullptr:s; };

    std::vector<const Link*> vis;
    for(const Link& L : links) if(match(L,filter)) vis.push_back(&L);
    std::sort(vis.begin(),vis.end(),[&](const Link*a,const Link*b){
        bool la=st_of(*a)==ST_LOST, lb=st_of(*b)==ST_LOST;
        if(la!=lb) return lb; return a->last>b->last; });

    ImGui::BeginChild("##elrs_left", ImVec2(tw,H), ImGuiChildFlags_None, ImGuiWindowFlags_NoScrollbar);
    // ── 드론 카드 ──
    float card_h=64.f, gap=8.f;
    float list_h=(float)vis.size()*(card_h+gap)+4.f;
    if(list_h>H*0.5f) list_h=H*0.5f; if(list_h<card_h+8.f) list_h=card_h+8.f;
    ImGui::BeginChild("##elrs_cards", ImVec2(0,list_h));
    {
        ImDrawList* dl=ImGui::GetWindowDrawList(); ImFont* fnt=ImGui::GetFont(); float fs=ImGui::GetFontSize();
        float cw=ImGui::GetContentRegionAvail().x;
        for(const Link* Lp : vis){ const Link& L=*Lp;
            uint32_t key=lkey(L.u4,L.u5); bool selc=(sel==key); int st=st_of(L); bool arm=armed(L);
            ImGui::PushID((int)key);
            ImVec2 p=ImGui::GetCursorScreenPos();
            if(ImGui::InvisibleButton("##c", ImVec2(cw,card_h))) sel = selc?0:key;
            bool hov=ImGui::IsItemHovered();
            ImGui::PopID();
            ImVec2 q2(p.x+cw,p.y+card_h);
            dl->AddRectFilled(p,q2, selc?IM_COL32(34,40,52,255):hov?IM_COL32(30,33,40,255):IM_COL32(26,28,34,255));
            dl->AddRect(p,q2, selc?IM_COL32(60,140,220,255):IM_COL32(40,44,52,255));
            ImU32 sc = st==ST_LOST?C_LOST : st==ST_ID?C_ID : C_LIVE;
            dl->AddRectFilled(p,ImVec2(p.x+5,q2.y),sc);
            ImU32 tc = st==ST_LOST?C_LOST:IM_COL32(215,215,225,255), kc=IM_COL32(120,132,150,255);
            char nm[24]; sname(L,nm,sizeof(nm));
            float big=fs*1.6f;
            dl->AddText(fnt,big,ImVec2(p.x+16,p.y+6),tc,nm);
            float nx=p.x+16+fnt->CalcTextSizeA(big,FLT_MAX,0,nm).x+12;
            bool armed_hb = L.hb.has_hb && now_ms-L.hb.t_ms<LOST_MS && L.hb.armed;
            const char* badge = st==ST_LOST?"LOST" : st==ST_ID?"IDENTIFYING" : (arm||armed_hb)?"ARMED" : (L.rc.has_rc||L.hb.has_hb)?"DISARMED":nullptr;
            float by=p.y+6+(big-fs)*0.5f-2;
            if(badge){
                bool armed = arm||armed_hb;
                ImU32 bc = st==ST_LOST?C_LOST : st==ST_ID?C_ID : armed?C_ARM : C_LOST;
                float bw=ImGui::CalcTextSize(badge).x+12;
                if(armed) dl->AddRectFilled(ImVec2(nx,by),ImVec2(nx+bw,by+fs+4),IM_COL32(70,32,26,255));
                dl->AddRect(ImVec2(nx,by),ImVec2(nx+bw,by+fs+4),bc);
                dl->AddText(ImVec2(nx+6,by+2),bc,badge);
                nx+=bw+8;
            }
            if(const char* md=mode_str(L)){
                const ImU32 C_MODE=IM_COL32(120,190,235,255);
                float bw=ImGui::CalcTextSize(md).x+12;
                dl->AddRectFilled(ImVec2(nx,by),ImVec2(nx+bw,by+fs+4),IM_COL32(26,40,54,255));
                dl->AddRect(ImVec2(nx,by),ImVec2(nx+bw,by+fs+4),C_MODE);
                dl->AddText(ImVec2(nx+6,by+2),C_MODE,md);
            }
            char ago[24]; int64_t dt=(now_ms-L.last)/1000; if(dt<0) dt=0;
            if(dt<2) snprintf(ago,sizeof(ago),"now");
            else if(dt<60) snprintf(ago,sizeof(ago),"%llds",(long long)dt);
            else if(dt<3600) snprintf(ago,sizeof(ago),"%lldm %llds",(long long)(dt/60),(long long)(dt%60));
            else { char h[12]; hms(L.last,h); snprintf(ago,sizeof(ago),"%s",h); }
            dl->AddText(ImVec2(q2.x-10-ImGui::CalcTextSize(ago).x,p.y+8),kc,ago);
            float ry=p.y+card_h-fs-10, x=p.x+16; char v1[24];
            auto kv=[&](const char* k,const char* val){ dl->AddText(ImVec2(x,ry),kc,k); dl->AddText(ImVec2(x+ImGui::CalcTextSize(k).x+8,ry),tc,val); x+=120; };
            if(L.has_pos) snprintf(v1,sizeof(v1),"%.0f m",L.alt); else snprintf(v1,sizeof(v1),"-"); kv("ALT",v1);
            if(L.bat.has_bat) snprintf(v1,sizeof(v1),"%.1f V",L.bat.volt); else snprintf(v1,sizeof(v1),"-"); kv("BAT",v1);
            dl->AddText(ImVec2(x,ry),kc,"LINK");
            float bx=x+ImGui::CalcTextSize("LINK").x+8, qv=quality(L);
            for(int i=0;i<5;i++){ bool on=qv>=(i+1)/5.f-0.01f; float bh=3.f*(i+1);
                dl->AddRectFilled(ImVec2(bx+i*8,ry+fs-bh),ImVec2(bx+i*8+5,ry+fs), on?sc:IM_COL32(55,58,66,255)); }
            ImGui::Dummy(ImVec2(0,gap-ImGui::GetStyle().ItemSpacing.y));
        }
    }
    ImGui::EndChild();

    // ── 선택 드론 세부 ──
    const Link* SL=nullptr;
    if(sel){ for(const Link& x : links) if(lkey(x.u4,x.u5)==sel){ SL=&x; break; } }
    if(SL){
        const Link& L=*SL; char s[96];
        ImGui::Separator(); ImGui::Spacing();
        ImDrawList* dl=ImGui::GetWindowDrawList(); ImFont* fnt=ImGui::GetFont();
        const float PAD=16.f;   // 좌우 여백 — 값/라벨이 패널 벽에 붙지 않게
        float px=ImGui::GetCursorScreenPos().x+PAD, pr=ImGui::GetCursorScreenPos().x+ImGui::GetContentRegionAvail().x-PAD;
        float y=ImGui::GetCursorScreenPos().y;
        ImU32 kc=IM_COL32(120,132,150,255), vc=IM_COL32(225,225,232,255);
        // ── 상단: 비행모드(우). 수신시각은 생략 (카드 now 배지로 충분) ──
        const char* md=mode_str(L);
        float bigf=ImGui::GetFontSize()*2.0f; const char* hero = md?md:(L.locked?"LOCKED":"ACQUIRING");
        float hw=fnt->CalcTextSizeA(bigf,FLT_MAX,0,hero).x;
        dl->AddText(fnt,bigf,ImVec2(pr-hw,y+16),vc,hero);
        y+=16+bigf+14;
        // ── 큰 값 행: 라벨(좌,소) + 값(우,대) + 단위 ──
        float vf=ImGui::GetFontSize()*1.7f, step=vf+24;
        auto bigrow=[&](const char* lab,const char* val,const char* unit){
            dl->AddText(ImVec2(px,y+(vf-ImGui::GetFontSize())*0.5f+2),kc,lab);
            float uw = unit&&unit[0] ? ImGui::CalcTextSize(unit).x+3 : 0;
            float vw = fnt->CalcTextSizeA(vf,FLT_MAX,0,val).x;
            dl->AddText(fnt,vf,ImVec2(pr-uw-vw,y),vc,val);
            if(uw) dl->AddText(ImVec2(pr-uw+3,y+vf-ImGui::GetFontSize()-1),kc,unit);
            y+=step;
        };
        if(L.has_pos){ snprintf(s,sizeof(s),"%.0f",L.alt); bigrow("ALT",s,"m"); }
        if(L.bat.has_bat){ snprintf(s,sizeof(s),"%.1f",L.bat.volt); bigrow("BAT",s,"V");
                           snprintf(s,sizeof(s),"%.1f",L.bat.cur); bigrow("CUR",s,"A"); }
        if(L.att.has_att){ float yw=L.att.yaw*57.2958f; yw=fmodf(yw,360.f); if(yw<0)yw+=360.f;
                           snprintf(s,sizeof(s),"%.0f",yw); bigrow("HDG",s,"\xC2\xB0"); }
        if(L.vfr.has_vfr){ snprintf(s,sizeof(s),"%.1f",L.vfr.gspd); bigrow("SPD",s,"m/s"); }
        if(L.mc.has_mc){ snprintf(s,sizeof(s),"%d",L.mc.cur_wp); bigrow("WP#",s,""); }
        if(L.nav.has_nav){ snprintf(s,sizeof(s),"%d",L.nav.wp_dist); bigrow("WPD",s,"m"); }
        if(L.has_pos){ snprintf(s,sizeof(s),"%.5f",L.lat); bigrow("LAT",s,"");
                       snprintf(s,sizeof(s),"%.5f",L.lon); bigrow("LON",s,""); }
        if(L.home.has_home){ snprintf(s,sizeof(s),"%.5f",L.home.home_lat); bigrow("HLAT",s,"");
                             snprintf(s,sizeof(s),"%.5f",L.home.home_lon); bigrow("HLON",s,""); }
        // 커서를 값 블록 끝으로
        ImGui::SetCursorScreenPos(ImVec2(px,y)); ImGui::Spacing();
        // ── 스틱 2칸 (중앙) ──
        if(L.rc.has_rc){
            const float B=76.f, gap=36.f; float stot=2*B+gap, cw2=ImGui::GetContentRegionAvail().x;
            ImVec2 o=ImGui::GetCursorScreenPos(); o.x+=(cw2-stot)*0.5f;
            auto nv=[](uint16_t v){ float f=v/1023.f; return f<0?0:f>1?1:f; };
            const float sx[2]={nv(L.rc.rc[3]), nv(L.rc.rc[0])}, sy[2]={nv(L.rc.rc[2]), nv(L.rc.rc[1])};
            const char* sl[2]={"THR / YAW","PIT / ROL"};
            for(int j=0;j<2;j++){
                ImVec2 a(o.x+j*(B+gap),o.y), b(a.x+B,a.y+B);
                dl->AddRect(a,b,IM_COL32(70,74,84,255));
                dl->AddLine(ImVec2(a.x+B/2,a.y),ImVec2(a.x+B/2,b.y),IM_COL32(40,44,52,255));
                dl->AddLine(ImVec2(a.x,a.y+B/2),ImVec2(b.x,a.y+B/2),IM_COL32(40,44,52,255));
                dl->AddCircleFilled(ImVec2(a.x+sx[j]*B,b.y-sy[j]*B),5.f,IM_COL32(60,200,255,255));
                float lw=ImGui::CalcTextSize(sl[j]).x; dl->AddText(ImVec2(a.x+(B-lw)*0.5f,b.y+5),kc,sl[j]);
            }
            ImGui::Dummy(ImVec2(0,B+ImGui::GetFontSize()+12));
        }
        ImGui::Spacing();
        // ── 하단: 링크 / UID(문구+전체바이트) ──  (값 블록과 같은 좌측 여백)
        ImGui::Indent(PAD);
        auto frow=[&](const char* k,const char* val){ ImGui::TextColored(K,"%s",k); ImGui::SameLine(56+PAD); ImGui::TextColored(D,"%s",val); };
        const ElrsRecord& m=L.latest;
        int crcp = m.crc_n? (int)(100.0*m.crc_ok/m.crc_n+0.5) : -1;
        const char* lm = m.link_mode==2?"CRSF" : m.link_mode==1?"MAV2" : "--";
        if(crcp>=0) snprintf(s,sizeof(s),"%s   %s   CRC %d%%",elrs_rate_name((uint8_t)L.rate_idx),lm,crcp);
        else        snprintf(s,sizeof(s),"%s   %s",elrs_rate_name((uint8_t)L.rate_idx),lm);
        { double iv = (L.rate_idx<6)? ELRS_RATES[L.rate_idx].iv_ms : 0.0;
          if(iv>0 && m.crc_n>0){ int exp=(int)(1000.0/iv+0.5);
              int pct=(int)(100.0*m.crc_ok/ (exp>0?exp:1) +0.5); if(pct>100)pct=100;
              size_t o2=strlen(s); snprintf(s+o2,sizeof(s)-o2,"   %d%%/s",pct); } }
        frow("Link",s);
        const Phrase* ph = L.locked ? phrase_match(L.u2,L.u3,L.u4,L.u5) : nullptr;
        if(ph) snprintf(s,sizeof(s),"%s   %d,%d,%d,%d,%d,%d   lock %.0f%%",ph->name,
                        ph->uid[0],ph->uid[1],ph->uid[2],ph->uid[3],ph->uid[4],ph->uid[5],L.lock_q/10.0);
        else if(L.locked) snprintf(s,sizeof(s),"?,?,%d,%d,%d,%d   lock %.0f%%",L.u2,L.u3,L.u4,L.u5,L.lock_q/10.0);
        else snprintf(s,sizeof(s),"?,?,?,?,%d,%d",L.u4,L.u5);
        frow("UID",s);
        ImGui::Unindent(PAD);
    }
    ImGui::EndChild();

    // ── 스플리터 ──
    ImGui::SameLine(0,0);
    ImGui::InvisibleButton("##elrs_split", ImVec2(6,H));
    { bool sphov=ImGui::IsItemHovered(), spact=ImGui::IsItemActive();
      if(spact){ float ntw=tw+io.MouseDelta.x; if(ntw<300)ntw=300; if(ntw>W-50)ntw=W-50; split_tw=ntw; }
      if(sphov||spact){
          ImVec2 a=ImGui::GetItemRectMin(), bb=ImGui::GetItemRectMax();
          ImGui::GetWindowDrawList()->AddRectFilled(ImVec2((a.x+bb.x)*0.5f-1,a.y),ImVec2((a.x+bb.x)*0.5f+1,bb.y),IM_COL32(120,140,160,200));
          ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW);
      } }
    ImGui::SameLine(0,0);

    // ── 지도 (카드와 같은 상태색; 선택 드론만 항적) ──
    static std::vector<modview_map::MapPoint> pts;
    static std::vector<std::string> tip1, tip2, lbl;
    pts.clear(); tip1.clear(); tip2.clear(); lbl.clear();
    size_t np=0; for(const Link* Lp : vis) if(Lp->has_pos) np++;
    tip1.resize(np); tip2.resize(np); lbl.resize(np);
    size_t pi=0;
    for(const Link* Lp : vis){ const Link& L=*Lp; if(!L.has_pos) continue;
        char b[64]; sname(L,b,sizeof(b)); lbl[pi]=b; tip1[pi]=b;
        snprintf(b,sizeof(b),"%.0f m",L.alt); tip2[pi]=b;
        int st=st_of(L);
        modview_map::MapPoint mp; mp.lat=L.lat; mp.lon=L.lon;
        mp.heading = st==ST_LOST ? -1.f : L.yaw_deg;
        mp.color = st==ST_LOST?C_LOST : st==ST_ID?C_ID : armed(L)?C_ARM : C_LIVE;
        mp.selected=(sel==lkey(L.u4,L.u5)); mp.id=(uint64_t)lkey(L.u4,L.u5)|0x10000ull;
        mp.label=lbl[pi].c_str(); mp.tip_l1=tip1[pi].c_str(); mp.tip_l2=tip2[pi].c_str();
        if(mp.selected && !L.trail_t.empty()){ mp.trail=L.trail.data(); mp.trail_n=(int)L.trail_t.size(); mp.trail_t=L.trail_t.data(); }
        pts.push_back(mp); pi++;
    }
    // 수신 기지 마커 + 선택 드론 점선
    static std::vector<modview_map::MapStation> stns; static std::vector<std::string> stn_names;
    static std::vector<modview_map::MapLink> mlinks;
    stns.clear(); stn_names.clear(); mlinks.clear();
    {
        std::vector<std::string> seen;
        std::lock_guard<std::mutex> ck(v.station_geo_cache_mtx);
        for(const Link* Lp : vis){ if(!Lp->has_pos) continue;
            std::string sn=(Lp->station[0]&&strcmp(Lp->station,"LOCAL"))?Lp->station:v.station_name;
            if(std::find(seen.begin(),seen.end(),sn)!=seen.end()) continue;
            seen.push_back(sn);
            float la=0.f, lo=0.f; auto it=v.station_geo_cache.find(sn);
            if(it!=v.station_geo_cache.end()){ la=it->second.first; lo=it->second.second; }
            else if(sn==v.station_name && (v.station_lat!=0.f||v.station_lon!=0.f)){ la=v.station_lat; lo=v.station_lon; }
            if(la==0.f&&lo==0.f) continue;
            if(lo<0.f) lo=-lo; if(la<0.f) la=-la;
            stn_names.push_back(sn);
            modview_map::MapStation ms; ms.lat=la; ms.lon=lo;
            if(SL && SL->has_pos){ std::string ss=(SL->station[0]&&strcmp(SL->station,"LOCAL"))?SL->station:v.station_name;
                if(ss==sn){ ms.selected=true; mlinks.push_back({la,lo,SL->lat,SL->lon}); } }
            stns.push_back(ms);
        }
        for(size_t i=0;i<stns.size();i++) stns[i].name=stn_names[i].c_str();
    }
    // 선택 드론의 의도 오버레이: 홈(242)·타깃(87)·경로점(73) 마커 + 점선 경로
    static std::vector<modview_map::MapMarker> mk; static std::vector<modview_map::MapPath> mpaths;
    static std::vector<std::string> wplb; static std::vector<double> tgt_line;
    mk.clear(); mpaths.clear(); wplb.clear(); tgt_line.clear();
    if(SL){
        if(SL->home.has_home) mk.push_back({SL->home.home_lat,SL->home.home_lon,IM_COL32(90,230,120,255),0,"HOME"});
        int wn=(int)(SL->wp_ll.size()/2);
        if(wn>=2){ mpaths.push_back({SL->wp_ll.data(),wn,IM_COL32(235,205,70,200),true,1.6f});   // 계획경로(노랑 점선)
            wplb.reserve(wn);
            for(int i=0;i<wn;i++) wplb.push_back(std::to_string(i));
            for(int i=0;i<wn;i++){ bool cur=SL->mc.has_mc && SL->mc.cur_wp==(uint16_t)i;
                mk.push_back({SL->wp_ll[2*i],SL->wp_ll[2*i+1], cur?IM_COL32(255,170,40,255):IM_COL32(235,205,70,230),2,wplb[i].c_str()}); } }
        if(SL->tgt.has_tgt){ mk.push_back({SL->tgt.tgt_lat,SL->tgt.tgt_lon,IM_COL32(255,140,60,255),1,"TGT"});
            if(SL->has_pos){ tgt_line={SL->lat,SL->lon,SL->tgt.tgt_lat,SL->tgt.tgt_lon};   // 기체→타깃(주황 점선)
                mpaths.push_back({tgt_line.data(),2,IM_COL32(255,140,60,200),true,1.6f}); } }
    }
    mv.show_all_trails=false;
    auto mres = modview_map::draw_map("##elrs_map", mv, pts, ImVec2(mapw,H), just_opened, &stns, &mlinks, &mk, &mpaths);
    if(mres.clicked_id){ uint32_t k=(uint32_t)(mres.clicked_id&0xFFFF); sel=(sel==k)?0:k; }
}

} // namespace elrs_mod
