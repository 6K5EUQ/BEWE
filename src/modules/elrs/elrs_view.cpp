// ── ELRS 모듈 GUI: 탐지된 링크 목록 (UID·레이트·락·홉·CRC·텔레메트리) ─────────
// 한 행 = 한 링크(UID4,5 묶음)의 최신 1초 요약. 클릭 → 하단 세부(복구 UID/홉/텔레).
#include "elrs_module.hpp"
#include "../modview.hpp"
#include "module_api.hpp"
#include "fft_viewer.hpp"
#include "kst_time.hpp"
#include <imgui.h>
#include <cstdio>
#include <cstring>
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
};
uint32_t lkey(uint8_t u4,uint8_t u5){ return ((uint32_t)u4<<8)|u5; }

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
    modview::header_bar(v, "elrs", filter, sizeof(filter), total, remote, focus_filter, on_clear);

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
                    Link L{}; L.u4=m.uid4; L.u5=m.uid5; L.first=m.t_ms; g.push_back(L); }
                else gi=it->second;
                Link& L=g[gi];
                L.last=m.t_ms; L.latest=m; strncpy(L.station,m.station,sizeof(L.station)-1);
                L.rate_idx=m.rate_idx; L.nhop=m.nhop; L.crc_n+=m.crc_n; L.crc_ok+=m.crc_ok;
                if(m.locked){ L.locked=1; L.u2=m.uid2; L.u3=m.uid3; L.lock_q=m.lock_q; }
            }
            links.swap(g);
        }
    }

    // ── 표 ──
    ImGuiTableFlags tf = ImGuiTableFlags_ScrollY|ImGuiTableFlags_RowBg|ImGuiTableFlags_BordersInnerV|ImGuiTableFlags_Resizable;
    float H=ImGui::GetContentRegionAvail().y;
    float tbl_h = H*0.62f; if(tbl_h<120) tbl_h=120;
    if(ImGui::BeginTable("##elrs_tbl", 8, tf, ImVec2(0, tbl_h))){
        ImGui::TableSetupScrollFreeze(1,1);
        ImGui::TableSetupColumn("Last",   ImGuiTableColumnFlags_WidthFixed, 72);
        ImGui::TableSetupColumn("UID",    ImGuiTableColumnFlags_WidthFixed, 130);
        ImGui::TableSetupColumn("Rate",   ImGuiTableColumnFlags_WidthFixed, 72);
        ImGui::TableSetupColumn("Lock",   ImGuiTableColumnFlags_WidthFixed, 78);
        ImGui::TableSetupColumn("Hops",   ImGuiTableColumnFlags_WidthFixed, 52);
        ImGui::TableSetupColumn("CRC",    ImGuiTableColumnFlags_WidthFixed, 80);
        ImGui::TableSetupColumn("Station",ImGuiTableColumnFlags_WidthFixed, 78);
        ImGui::TableSetupColumn("Telem",  ImGuiTableColumnFlags_WidthStretch);
        static int sc=-1; static bool sa=true;
        modview::sortable_headers(8, sc, sa, 7);

        std::vector<const Link*> vis;
        for(const Link& L : links) if(match(L,filter)) vis.push_back(&L);
        std::sort(vis.begin(),vis.end(),[](const Link*a,const Link*b){ return a->last>b->last; });

        char b[64];
        for(const Link* Lp : vis){ const Link& L=*Lp;
            ImGui::TableNextRow();
            char ts[12]; hms(L.last,ts);
            bool selrow=(sel==lkey(L.u4,L.u5));
            if(modview::row_col0((int)lkey(L.u4,L.u5), selrow, ts)) sel = selrow?0:lkey(L.u4,L.u5);
            ImGui::TableSetColumnIndex(1);
            if(L.locked) snprintf(b,sizeof(b),"%d,%d,%d,%d",L.u2,L.u3,L.u4,L.u5);
            else         snprintf(b,sizeof(b),"?,?,%d,%d",L.u4,L.u5);
            modview::cell(b, L.locked?ImVec4(0.6f,0.85f,0.6f,1.f):ImVec4(0.8f,0.78f,0.5f,1.f));
            ImGui::TableSetColumnIndex(2); modview::cell(elrs_rate_name((uint8_t)L.rate_idx));
            ImGui::TableSetColumnIndex(3);
            if(L.locked){ snprintf(b,sizeof(b),"%.0f%%",L.lock_q/10.0); modview::cell(b, ImVec4(0.5f,0.85f,0.55f,1.f)); }
            else modview::cell("acquiring", ImVec4(0.8f,0.75f,0.45f,1.f));
            ImGui::TableSetColumnIndex(4); snprintf(b,sizeof(b),"%d",L.nhop); modview::cell(b);
            ImGui::TableSetColumnIndex(5);
            if(L.crc_n){ snprintf(b,sizeof(b),"%d/%d",L.crc_ok,L.crc_n); modview::cell(b); } else modview::cell("-");
            ImGui::TableSetColumnIndex(6); modview::cell(L.station[0]?L.station:"LOCAL");
            ImGui::TableSetColumnIndex(7);
            const ElrsRecord& m=L.latest; char tl[120]; tl[0]=0; size_t o=0;
            if(m.has_pos) o+=snprintf(tl+o,sizeof(tl)-o,"%.5f,%.5f %.0fm ",m.lat,m.lon,m.alt);
            if(m.has_bat && o<sizeof(tl)) o+=snprintf(tl+o,sizeof(tl)-o,"%.1fV ",m.volt);
            if(m.has_rc && o<sizeof(tl)) o+=snprintf(tl+o,sizeof(tl)-o,"RC%s ",m.rc_arm?"[ARM]":"");
            if(tl[0]) ImGui::TextUnformatted(tl);
        }
        ImGui::EndTable();
    }

    // ── 세부 패널 ──
    if(sel){
        const Link* L=nullptr; for(const Link& x : links) if(lkey(x.u4,x.u5)==sel){ L=&x; break; }
        if(L){
            ImGui::Separator();
            ImVec4 K(0.55f,0.62f,0.72f,1.f), V(0.85f,0.85f,0.9f,1.f);
            auto row=[&](const char* k,const char* val,ImVec4 vc){ ImGui::TextColored(K,"%s",k); ImGui::SameLine(); ImGui::TextColored(vc,"%s",val); };
            char s[64];
            if(L->locked){ snprintf(s,sizeof(s),"UID2..5 = %d,%d,%d,%d  (lock %.1f%%)",L->u2,L->u3,L->u4,L->u5,L->lock_q/10.0);
                row("Link", s, ImVec4(0.6f,0.85f,0.6f,1.f)); }
            else { snprintf(s,sizeof(s),"UID4,5 = %d,%d  (FHSS 시드 복구 중)",L->u4,L->u5); row("Link", s, ImVec4(0.8f,0.75f,0.45f,1.f)); }
            row("Rate", elrs_rate_name((uint8_t)L->rate_idx), V);
            snprintf(s,sizeof(s),"%d / 80", L->nhop); row("Hop channels", s, V);
            snprintf(s,sizeof(s),"%u / %u", L->crc_ok, L->crc_n); row("CRC ok / tried", s, V);
            const ElrsRecord& m=L->latest;
            if(m.has_pos){ ImGui::Separator();
                snprintf(s,sizeof(s),"%.6f",m.lat); row("Lat",s,V); snprintf(s,sizeof(s),"%.6f",m.lon); row("Lon",s,V);
                snprintf(s,sizeof(s),"%.1f m",m.alt); row("Alt",s,V); }
            if(m.has_att){ snprintf(s,sizeof(s),"roll %.1f  pitch %.1f  yaw %.1f deg",m.roll*57.3f,m.pitch*57.3f,m.yaw*57.3f); row("Attitude",s,V); }
            if(m.has_bat){ snprintf(s,sizeof(s),"%.2f V  %.2f A",m.volt,m.cur); row("Battery",s,V); }
            if(m.has_rc){ ImGui::Separator();
                snprintf(s,sizeof(s),"A %d  E %d  T %d  R %d  (%s)",m.rc[0],m.rc[1],m.rc[2],m.rc[3],m.rc_arm?"ARM":"disarm");
                row("RC(approx)", s, m.rc_arm?ImVec4(1.f,0.6f,0.4f,1.f):V);
                snprintf(s,sizeof(s),"%d pkt/s", m.rc_cnt); row("Control link", s, V); }
        }
    }
}

} // namespace elrs_mod
