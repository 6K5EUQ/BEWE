#include "fft_viewer.hpp"
#include "frame_analyze.hpp"   // Bits 뷰 프레임 구조 자동 추출
#include "detect_base.hpp"
#include "sigmf.hpp"
#include <clocale>   // setlocale — 한글 IME(XIM) 활성화
#include "login.hpp"
#include "net_server.hpp"
#include "net_client.hpp"
#include "bewe_paths.hpp"
#include <stb/stb_image.h>   // 창 아이콘 로드 (STB_IMAGE_IMPLEMENTATION 은 globe.cpp)
#include "globe.hpp"
#include "sat_view.hpp"
#include "central_client.hpp"
#include "host_band_plan.hpp"
#include "host_band_categories.hpp"
#include "long_waterfall.hpp"
#include "doppler/doppler_view.hpp"
#include "sat_tle.hpp"
#include "hist_check.hpp"
#include "sig_lib_view.hpp"
#include "session_args.hpp"
#include "session_spawn.hpp"
#include "local_station.hpp"
#include "module_api.hpp"
#include <imgui_internal.h>   // GetCurrentContext()->HoveredWindow (float_win_capturing_mouse)
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>
#include <algorithm>
#include <chrono>
#include <map>
#include <unordered_map>
#include <set>
#include <cstring>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <thread>
#include <mutex>
#include <cstdarg>
#include <sys/statvfs.h>
#include <dirent.h>
#include <signal.h>
#include <sys/stat.h>
#include <unistd.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <netdb.h>

void bewe_log(const char* fmt, ...){
    char buf[256];
    va_list ap; va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    bewe_log_push(0, "%s", buf);
}

// Open flag for the band category management modal (toggled from band Add/Edit modal).
bool g_band_cat_modal_open = false;

// JOIN: 내가 채널 범위를 마지막으로 보낸 시각 (ms) — CH_SYNC 의 채널 교체 감지에서
// 내 이동/리사이즈를 제외한다. 렌더 스레드가 쓰고 recv 스레드가 읽는다.
static std::atomic<int64_t> g_my_range_edit_ms[MAX_CHANNELS];
static int64_t steady_ms_now(){
    return std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

// 메인창(##main) 위에 얹힌 별도 ImGui 창(MSN 모달·서브모달·팝업 등)이 마우스를
// 먹고 있는가. 메인페이지의 직접 좌표 검사 입력 경로들이 이걸 보고 스스로 물러난다.
bool FFTViewer::float_win_capturing_mouse(){
    ImGuiContext* g = ImGui::GetCurrentContext();
    if(!g || !g->HoveredWindow) return false;
    ImGuiWindow* root = g->HoveredWindow->RootWindow;
    return root && strcmp(root->Name, "##main") != 0;
}

// ── 밴드플랜/카테고리 UI 세대 카운터 ─────────────────────────────────────
// on_band_plan/on_band_cat 수신 시 bump → band bar 렌더가 이때만 스냅샷 재복사.
// (종전엔 매 프레임 벡터 딥카피 + 256-엔트리 색테이블 재구성)
static std::atomic<uint32_t> g_band_ui_gen{1};

// ── 표시용 파일명 (확장자 제거) ───────────────────────────────────────────
// STATUS-RECORD 목록은 이름만 보여준다. 확장자는 종류가 이미 IQ/DEMOD 소제목으로
// 갈려 있어 정보가 없고, ".sigmf-data" 는 11자라 긴 파일명을 그만큼 더 잘라먹는다.
//
// **표시에만 쓴다.** re.filename 원본은 삭제·전송·경로조립이 그대로 쓰므로 절대
// 바꾸지 않는다. 마지막 점부터 끝까지만 자르되, 점이 없거나 맨 앞이면(숨김파일)
// 그대로 둔다.
static std::string disp_name(const std::string& fn){
    const size_t dot = fn.find_last_of('.');
    if(dot == std::string::npos || dot == 0) return fn;
    return fn.substr(0, dot);
}

// ── 파일 크기 포맷 ────────────────────────────────────────────────────────

static std::string fmt_filesize(const std::string& dir, const std::string& fname){
    std::string path = dir.empty() ? fname : (dir + "/" + fname);
    struct stat st{};
    if(stat(path.c_str(), &st) != 0) return "";
    double sz = (double)st.st_size;
    char buf[32];
    // 통일 형식: "%.1f MB" — IQ/DEMOD 영역 모두 같은 표시.
    if(sz >= 1024.0*1024.0*1024.0) snprintf(buf,sizeof(buf),"%.1f GB", sz/(1024.0*1024.0*1024.0));
    else if(sz >= 1024.0*1024.0)   snprintf(buf,sizeof(buf),"%.1f MB", sz/(1024.0*1024.0));
    else if(sz >= 1024.0)          snprintf(buf,sizeof(buf),"%.1f KB", sz/1024.0);
    else                            snprintf(buf,sizeof(buf),"%d B", (int)sz);
    return buf;
}

// ── Channel overlays ──────────────────────────────────────────────────────
void FFTViewer::handle_new_channel_drag(float gx, float gw){
    ImVec2 m=ImGui::GetIO().MousePos;
    bool in_graph=(m.x>=gx&&m.x<=gx+gw);
    // Ctrl 누른 상태에서는 채널 필터 생성 차단 (영역 녹음 모드)
    if(ImGui::GetIO().KeyCtrl) return;

    if(in_graph&&ImGui::IsMouseClicked(ImGuiMouseButton_Right)){
        float af=x_to_abs(m.x,gx,gw);
        new_drag.active=true; new_drag.anch=af; new_drag.s=af; new_drag.e=af;
        bewe_log_push(2,"[CH_DRAG] start af=%.3f net_cli=%p\n", af, (void*)net_cli);
    }
    if(new_drag.active){
        if(ImGui::IsMouseDown(ImGuiMouseButton_Right)){
            float f=x_to_abs(m.x,gx,gw);
            float s=std::min(new_drag.anch,f), e=std::max(new_drag.anch,f);
            float cf=(s+e)/2.0f;
            float bw_khz=roundf((e-s)*1000.0f);
            bw_khz=std::max(1.0f,bw_khz);
            new_drag.s=cf-bw_khz/2000.0f; new_drag.e=cf+bw_khz/2000.0f;
        }
        if(ImGui::IsMouseReleased(ImGuiMouseButton_Right)){
            new_drag.active=false;
            float bw=fabsf(new_drag.e-new_drag.s);
            bewe_log_push(2,"[CH_DRAG] release bw=%.4f s=%.3f e=%.3f\n", bw, new_drag.s, new_drag.e);
            if(bw>0.001f){
                int slot=-1;
                for(int i=0;i<MAX_CHANNELS;i++) if(!channels[i].filter_active){slot=i;break;}
                bewe_log_push(2,"[CH_DRAG] slot=%d net_cli=%p\n", slot, (void*)net_cli);
                if(slot>=0){
                    if(net_cli){
                        // JOIN: 서버에 CMD_CREATE_CH 전송 (서버가 처리 후 sync)
                        net_cli->cmd_create_ch(slot, new_drag.s, new_drag.e);
                        ch_created_by_me[slot] = true; // 내가 만든 채널 > 초기 Mute 제외
                        ch_pending_create[slot] = true; // HOST 확인 전까지 stale sync 무시
                        // 중앙 릴레이의 recv_audio[] 잔존 상태(이전 세션/다른 JOIN에 의한 mute)를
                        // 명시적으로 ON으로 초기화. 없으면 UI L+R 녹색인데 소리 안 나는 버그 발생.
                        net_cli->cmd_toggle_recv(slot, true);
                        // 로컬에도 즉시 값 설정 (CH_SYNC 도착 전까지 UI 일관성 유지)
                        channels[slot].reset_slot();
                        channels[slot].s = new_drag.s;
                        channels[slot].e = new_drag.e;
                        channels[slot].filter_active = true;
                    }
                    if(selected_ch>=0) channels[selected_ch].selected=false;
                    selected_ch=slot; channels[slot].selected=true;
                }
            }
        }
    }
}

void FFTViewer::handle_channel_interactions(float gx, float gw, float gy, float gh){
    ImVec2 m=ImGui::GetIO().MousePos;
    if(m.x<gx-8||m.x>gx+gw+8) return;
    bool in_graph=(m.y>=gy&&m.y<=gy+gh);
    const float EDGE_GRAB=6.0f; // px
    // 가장자리 잡기 영역: 바깥 EDGE_GRAB, 안쪽은 min(EDGE_GRAB, 폭 25%) → 좁은 필터도 가운데는 이동
    auto edge_hit=[&](float x0, float x1)->int{
        float in=std::min(EDGE_GRAB,(x1-x0)*0.25f);
        if(m.x>=x0-EDGE_GRAB && m.x<=x0+in) return -1;
        if(m.x>=x1-in && m.x<=x1+EDGE_GRAB) return 1;
        return 0;
    };

    // ── Active resize drag ────────────────────────────────────────────────
    bool any_resize=false;
    for(int i=0;i<MAX_CHANNELS;i++) if(channels[i].resize_drag){any_resize=true;break;}

    if(any_resize){
        ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW);
        if(ImGui::IsMouseDown(ImGuiMouseButton_Left)){
            float cur_abs=x_to_abs(m.x,gx,gw);
            for(int i=0;i<MAX_CHANNELS;i++){
                if(!channels[i].resize_drag) continue;
                float ss=std::min(channels[i].s,channels[i].e);
                float se=std::max(channels[i].s,channels[i].e);
                // snap to 1kHz
                float snapped=roundf(cur_abs*1000.0f)/1000.0f;
                const float MIN_BW=0.001f; // 1kHz min
                if(channels[i].resize_side==-1){
                    // left edge
                    channels[i].s=std::min(snapped, se-MIN_BW);
                    channels[i].e=se;
                } else {
                    // right edge
                    channels[i].s=ss;
                    channels[i].e=std::max(snapped, ss+MIN_BW);
                }
            }
        } else {
            // drag ended > restart demod if active
            bool any_resized = false;
            for(int i=0;i<MAX_CHANNELS;i++){
                if(!channels[i].resize_drag) continue;
                channels[i].resize_drag=false;
                any_resized = true;
                // (detect 탐색대역 추종은 HOST 가 한다 — JOIN 은 아래 cmd_update_ch_range
                //  로 새 폭을 보내고 HOST 가 det_s/det_e 갱신 + 기준선 재수집을 수행한다.)
                // JOIN: send new range to HOST (복조 재시작은 HOST 가 한다)
                if(net_cli) net_cli->cmd_update_ch_range(i, channels[i].s, channels[i].e);
                g_my_range_edit_ms[i].store(steady_ms_now(), std::memory_order_relaxed);
            }
        }
        return;
    }

    // ── Active move drag ──────────────────────────────────────────────────
    bool any_move=false;
    for(int i=0;i<MAX_CHANNELS;i++) if(channels[i].move_drag){any_move=true;break;}

    if(any_move){
        if(ImGui::IsMouseDown(ImGuiMouseButton_Left)){
            float cur_abs=x_to_abs(m.x,gx,gw);
            for(int i=0;i<MAX_CHANNELS;i++){
                if(!channels[i].move_drag) continue;
                float delta_abs=cur_abs-channels[i].move_anchor;
                float snapped=roundf(delta_abs*1000.0f)/1000.0f;
                float half_bw=(channels[i].move_e0-channels[i].move_s0)/2.0f;
                float new_cf=(channels[i].move_s0+channels[i].move_e0)/2.0f+snapped;
                channels[i].s=new_cf-half_bw; channels[i].e=new_cf+half_bw;
            }
        } else {
            bool any_moved = false;
            for(int i=0;i<MAX_CHANNELS;i++){
                if(!channels[i].move_drag) continue;
                bool moved=(channels[i].s!=channels[i].move_s0||channels[i].e!=channels[i].move_e0);
                channels[i].move_drag=false;
                if(moved){
                    any_moved = true;
                    // JOIN: send new range to HOST (복조 재시작은 HOST 가 한다)
                    if(net_cli) net_cli->cmd_update_ch_range(i, channels[i].s, channels[i].e);
                    g_my_range_edit_ms[i].store(steady_ms_now(), std::memory_order_relaxed);
                }
            }
        }
        return;
    }

    // ── Hover: edge detection for cursor change ───────────────────────────
    if(in_graph){
        bool near_edge=false;
        for(int i=0;i<MAX_CHANNELS;i++){
            if(!channels[i].filter_active) continue;
            float x0=abs_to_x(std::min(channels[i].s,channels[i].e),gx,gw);
            float x1=abs_to_x(std::max(channels[i].s,channels[i].e),gx,gw);
            if(edge_hit(x0,x1)){
                near_edge=true; break;
            }
        }
        if(near_edge) ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW);
    }

    // ── Double-click: delete channel ──────────────────────────────────────
    if(in_graph&&ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left)){
        int ci=channel_at_x(m.x,gx,gw);
        if(ci>=0){
            if(net_cli){
                // JOIN: 서버에 삭제 요청 > 서버가 broadcast 처리
                net_cli->cmd_delete_ch(ci);
            }
            // 녹음 중이면 중지 (R키 로컬 오디오). IQ 녹음은 HOST 가 하므로
            // 채널 삭제 요청을 받은 HOST 가 자기 쪽에서 정리한다.
            if(channels[ci].audio_rec_on.load()) stop_join_audio_rec(ci);
            // 로컬 즉시 반영 (서버 sync가 확인해줌)
            channels[ci].reset_slot();
            if(net_cli) net_cli->audio[ci].clear();
            local_ch_out[ci] = 1;
            ch_created_by_me[ci] = false; ch_pending_create[ci] = false;
            auto_df_on[ci] = false; auto_df_last_t[ci] = 0.f;
            if(selected_ch==ci) selected_ch=-1;
        }
        return;
    }

    // ── Single click: resize edge or move ────────────────────────────────
    if(in_graph&&ImGui::IsMouseClicked(ImGuiMouseButton_Left)){
        // Ctrl+click: 선택만 — 가장자리 잡기·이동 드래그 모두 안 함
        bool ctrl_held = ImGui::GetIO().KeyCtrl;
        int edge_ch=-1; int edge_side=0;
        if(!ctrl_held){
            for(int i=0;i<MAX_CHANNELS;i++){
                if(!channels[i].filter_active) continue;
                float x0=abs_to_x(std::min(channels[i].s,channels[i].e),gx,gw);
                float x1=abs_to_x(std::max(channels[i].s,channels[i].e),gx,gw);
                if(int sd=edge_hit(x0,x1)){ edge_ch=i; edge_side=sd; break; }
            }
        }
        if(edge_ch>=0){
            // Select + start resize
            if(selected_ch>=0) channels[selected_ch].selected=false;
            selected_ch=edge_ch; channels[edge_ch].selected=true;
            channels[edge_ch].resize_drag=true;
            channels[edge_ch].resize_side=edge_side;
        } else {
            // Normal move
            int ci=channel_at_x(m.x,gx,gw);
            // Ctrl+click + 매우 협대역: 엄밀 hit-test 실패 시 ±EDGE_GRAB 마진으로 재시도
            if(ci < 0 && ctrl_held){
                for(int i=0;i<MAX_CHANNELS;i++){
                    if(!channels[i].filter_active) continue;
                    float x0=abs_to_x(std::min(channels[i].s,channels[i].e),gx,gw);
                    float x1=abs_to_x(std::max(channels[i].s,channels[i].e),gx,gw);
                    if(m.x >= x0 - EDGE_GRAB && m.x <= x1 + EDGE_GRAB){ ci=i; break; }
                }
            }
            if(selected_ch>=0) channels[selected_ch].selected=false;
            if(ci>=0 && ctrl_held){
                selected_ch=ci; channels[ci].selected=true;
            } else if(ci>=0){
                selected_ch=ci; channels[ci].selected=true;
                channels[ci].move_drag=true;
                channels[ci].move_anchor=x_to_abs(m.x,gx,gw);
                channels[ci].move_s0=std::min(channels[ci].s,channels[ci].e);
                channels[ci].move_e0=std::max(channels[ci].s,channels[ci].e);
            } else {
                selected_ch=-1;
            }
        }
    }
}

void FFTViewer::draw_all_channels(ImDrawList* dl, float gx, float gw, float gy, float gh, bool show_label){
    float cf=header.center_frequency/1e6f;
    float ds,de; get_disp(ds,de); float dw=de-ds;

    if(new_drag.active){
        float x0=gx+(new_drag.s-cf-ds)/dw*gw, x1=gx+(new_drag.e-cf-ds)/dw*gw;
        float c0=std::max(gx,x0), c1=std::min(gx+gw,x1);
        if(c1>c0){
            dl->AddRectFilled(ImVec2(c0,gy),ImVec2(c1,gy+gh),IM_COL32(255,255,255,20));
            dl->AddLine(ImVec2(x0,gy),ImVec2(x0,gy+gh),IM_COL32(200,200,200,160),1.5f);
            dl->AddLine(ImVec2(x1,gy),ImVec2(x1,gy+gh),IM_COL32(200,200,200,160),1.5f);
        }
    }

    for(int i=0;i<MAX_CHANNELS;i++){
        Channel& ch=channels[i];
        if(!ch.filter_active) continue;
        float ss=std::min(ch.s,ch.e), se=std::max(ch.s,ch.e);
        float x0=gx+(ss-cf-ds)/dw*gw, x1=gx+(se-cf-ds)/dw*gw;
        float c0=std::max(gx,x0), c1=std::min(gx+gw,x1);
        if(c1<=c0) continue;

        // ── Mode-based colors ─────────────────────────────────────────────
        // fill alpha: normal=25, selected=60
        ImU32 fill, bord;
        bool is_rec=(rec_on.load()&&i==rec_ch);
        bool dem = (ch.mode != Channel::DM_NONE);

        bool has_dec = bewe_mod_ch_decode_on(remote_mode, i);
        if(is_rec){
            // 녹음 중: 빨간색
            bord=IM_COL32(255, 60, 60,220);
            fill=IM_COL32(255, 60, 60, ch.selected?70:30);
        } else if(ch.det_locked.load()){
            // Detect 가 신호를 잡아 대역을 좁힌 상태: 핑크
            // (감시 중인 detect 채널은 아래 "복조 없음" 분기로 떨어져 회색 유지)
            bord=IM_COL32(255, 90,190,230);
            fill=IM_COL32(255, 90,190, ch.selected?80:35);
        } else if(has_dec){
            // 디코더 활성(DEMOD): 보라색 — mode 무관 우선
            bord=IM_COL32(180, 80,255,220);
            fill=IM_COL32(180, 80,255, ch.selected?70:25);
        } else if(!dem || ch.mode==Channel::DM_NONE){
            // 복조 없음: 회색 투명
            bord=IM_COL32(160,160,160,160);
            fill=IM_COL32(160,160,160, ch.selected?40:15);
        } else if(ch.mode==Channel::DM_AM){
            // AM: 하늘색
            bord=IM_COL32( 80,200,255,220);
            fill=IM_COL32( 80,200,255, ch.selected?70:25);
        } else if(ch.mode==Channel::DM_FM){
            // FM: 노란색
            bord=IM_COL32(255,220, 50,220);
            fill=IM_COL32(255,220, 50, ch.selected?70:25);
        } else {
            bord=CH_BORD[i];
            fill=ch.selected?CH_SFIL[i]:CH_FILL[i];
        }

        dl->AddRectFilled(ImVec2(c0,gy),ImVec2(c1,gy+gh),fill);
        ImU32 dash_col=(bord&0x00FFFFFF)|((ImU32)70<<24);  // 점선만 연하게(알파70) — 협대역 신호 가림 방지
        auto dash=[&](float x){
            if(x<gx-1||x>gx+gw+1) return;
            for(float y=gy;y<gy+gh;y+=10){
                float ye=std::min(y+5.0f,gy+gh);
                dl->AddLine(ImVec2(x,y),ImVec2(x,ye),dash_col,1.5f);
            }
        };
        dash(x0); dash(x1);
        if(ch.selected){
            dl->AddLine(ImVec2(std::max(gx,x0),gy),ImVec2(std::max(gx,x0),gy+gh),bord,2.0f);
            dl->AddLine(ImVec2(std::min(gx+gw,x1),gy),ImVec2(std::min(gx+gw,x1),gy+gh),bord,2.0f);
        }
        if(!show_label) continue;
        char lb[16]; snprintf(lb,sizeof(lb),"%d",freq_sorted_display_num(i));
        ImVec2 ts=ImGui::CalcTextSize(lb);
        float cx=std::max(gx,std::min(gx+gw-ts.x,(c0+c1)/2-ts.x/2));
        float ly=gy+4;
        dl->AddRectFilled(ImVec2(cx-2,ly),ImVec2(cx+ts.x+2,ly+ts.y+2),IM_COL32(0,0,0,190));
        dl->AddText(ImVec2(cx,ly+1),ch.sq_gate.load()?bord:IM_COL32(160,160,160,200),lb);
    }
}

void FFTViewer::draw_freq_axis(ImDrawList* dl, float gx, float gw, float gy, float gh, bool ticks_only){
    float cf=header.center_frequency/1e6f;
    float ds,de; get_disp(ds,de); float dr=de-ds;

    // 항상 1MHz 단위 고정
    const float step_mhz = 1.0f;
    float abs_start = cf+ds;
    float first = ceilf(abs_start/step_mhz)*step_mhz;
    for(float af=first; af<=cf+de+1e-5f; af+=step_mhz){
        float x=gx+(af-cf-ds)/dr*gw;
        if(x<gx||x>gx+gw) continue;
        if(!ticks_only) dl->AddLine(ImVec2(x,gy),ImVec2(x,gy+gh),IM_COL32(60,60,60,100),1);
        dl->AddLine(ImVec2(x,gy+gh-5),ImVec2(x,gy+gh),IM_COL32(100,100,100,200),1);
        if(!ticks_only){
            dl->AddLine(ImVec2(x,gy+gh),ImVec2(x,gy+gh+5),IM_COL32(100,100,100,200),1);
            char lb[16]; snprintf(lb,sizeof(lb),"%.0f",af);
            ImVec2 ts=ImGui::CalcTextSize(lb);
            dl->AddText(ImVec2(x-ts.x/2,gy+gh+8),IM_COL32(0,255,0,255),lb);
        }
    }
}

void FFTViewer::handle_zoom_scroll(float gx, float gw, float mouse_x){
    float wheel=ImGui::GetIO().MouseWheel;
    if(wheel==0) return;

    // Ctrl+휠: TM 모드일 때만 오프셋 조작 (자동 진입/해제 없음)
    if(ImGui::GetIO().KeyCtrl){
        if(!tm_active.load()) return;
        float delta=(wheel>0)?-1.0f:1.0f;
        tm_offset=std::max(0.0f, tm_offset+delta);
        tm_update_display();
        return;
    }

    // 일반 휠: 주파수 줌. full nyquist 범위 (get_disp 와 일치).
    float nyq=header.sample_rate/2.0f/1e6f, rng=2*nyq;
    float mx=(mouse_x-gx)/gw; mx=std::max(0.0f,std::min(1.0f,mx));
    float fmx=-nyq+freq_pan*rng+mx*(rng/freq_zoom);
    freq_zoom*=(1+wheel*0.15f); freq_zoom=std::max(1.0f,std::min(200.0f,freq_zoom));
    float nw=rng/freq_zoom, ns=fmx-mx*nw;
    freq_pan=(ns+nyq)/rng; freq_pan=std::max(0.0f,std::min(1-1/freq_zoom,freq_pan));
}

void FFTViewer::draw_spectrum_area(ImDrawList* dl, float full_x, float full_y, float total_w, float total_h){
    if(total_w < AXIS_LABEL_WIDTH + 2.0f || total_h < 4.0f) return;
    float gx=full_x+AXIS_LABEL_WIDTH, gy=full_y;
    float gw=total_w-AXIS_LABEL_WIDTH, gh=total_h-BOTTOM_LABEL_HEIGHT;
    // Band plan 14px 띠를 위에서 떼어내기 (band_show가 true일 때만)
    constexpr float BAND_BAR_H = 14.f;
    bool band_bar_active = band_show && !band_segments.empty();
    float band_bar_y = gy;
    if(band_bar_active){ gy += BAND_BAR_H; gh -= BAND_BAR_H; }
    dl->AddRectFilled(ImVec2(full_x,full_y),ImVec2(full_x+total_w,full_y+total_h),IM_COL32(10,10,10,255));
    // /rx stop 시 검은 화면만 표시
    if(rx_stopped.load()) { draw_freq_axis(dl,gx,gw,gy,gh,false); return; }

    float ds,de; get_disp(ds,de);
    float sr_mhz=header.sample_rate/1e6f; int np=(int)gw;
    // 타임머신 모드: tm_display_fft_idx 기준, 아니면 current_fft_idx
    int sp_idx=tm_active.load() ? tm_display_fft_idx : current_fft_idx;

    // ── Max Decay: cf/fft_size 변경 시 리셋, 5 dB/s 감쇠 ──────────────────
    // max_hold_spectrum 변경 추적용 gen 카운터 (아래 Pass1/Pass2 캐시 무효화)
    static thread_local uint64_t mh_gen = 0;
    if(max_hold_mode != 0){
        bool need_reset = (header.center_frequency != last_maxhold_cf ||
                           fft_size != last_maxhold_fft_size ||
                           (int)max_hold_spectrum.size() != fft_size);
        if(need_reset){
            max_hold_spectrum.assign(fft_size, -200.0f);
            last_maxhold_sp_idx = -1;
            last_maxhold_cf = header.center_frequency;
            last_maxhold_fft_size = fft_size;
            mh_gen++;
        }
        // 새 FFT row가 들어왔을 때만 업데이트
        if(total_ffts > 0 && fft_size > 0 && sp_idx != last_maxhold_sp_idx){
            std::lock_guard<std::mutex> lk_mh(data_mtx);
            int mi = sp_idx % MAX_FFTS_MEMORY;
            const float* rp = fft_data.data() + mi * fft_size;
            // 5 dB/s @ ~37.5 rows/s → 약 0.133 dB/frame
            constexpr float DECAY_PER_FRAME = 5.0f / 37.5f;
            // 노치 bin 검사용 스냅샷 + bin→MHz 헬퍼
            std::vector<NotchFilter> nlocal_mh;
            {
                std::lock_guard<std::mutex> nlk(notches_mtx);
                nlocal_mh = notches;
            }
            float cf_mhz_mh = (float)(header.center_frequency/1e6);
            float nyq_mh    = sr_mhz / 2.0f;
            int   hf_mh     = fft_size / 2;
            auto bin_in_notch_mh = [&](int b) -> bool {
                if(nlocal_mh.empty()) return false;
                float fd  = (b < hf_mh) ? (float)b/hf_mh*nyq_mh : (float)(b-fft_size)/hf_mh*nyq_mh;
                float mhz = cf_mhz_mh + fd;
                for(auto& n : nlocal_mh)
                    if(mhz >= n.freq_lo_mhz && mhz <= n.freq_hi_mhz) return true;
                return false;
            };
            // 노치 → bin 구간 사전계산 (행당 1회) — 전 bin × 전 노치 MHz 변환 제거.
            // 보수적 역변환(±2 bin)으로 후보 구간을 잡고 경계는 원판정으로 확정 → 포함
            // 집합이 per-bin 검사와 동일.
            static thread_local std::vector<std::pair<int,int>> mh_rng;
            mh_rng.clear();
            if(!nlocal_mh.empty() && hf_mh > 0 && nyq_mh > 0){
                auto add_rng = [&](int b0, int b1){
                    while(b0 <= b1 && !bin_in_notch_mh(b0)) b0++;
                    while(b1 >= b0 && !bin_in_notch_mh(b1)) b1--;
                    if(b0 <= b1) mh_rng.push_back({b0, b1});
                };
                for(auto& n : nlocal_mh){
                    float fdlo = n.freq_lo_mhz - cf_mhz_mh;
                    float fdhi = n.freq_hi_mhz - cf_mhz_mh;
                    if(fdhi >= 0.0f)
                        add_rng(std::max(0, (int)std::floor(std::max(fdlo,0.0f)/nyq_mh*hf_mh) - 2),
                                std::min(hf_mh-1, (int)std::ceil(std::min(fdhi,nyq_mh)/nyq_mh*hf_mh) + 2));
                    if(fdlo < 0.0f)
                        add_rng(std::max(hf_mh, (int)std::floor(fft_size + std::max(fdlo,-nyq_mh)/nyq_mh*hf_mh) - 2),
                                std::min(fft_size-1, (int)std::ceil(fft_size + std::min(fdhi,0.0f)/nyq_mh*hf_mh) + 2));
                }
                std::sort(mh_rng.begin(), mh_rng.end());
            }
            size_t ri = 0;
            for(int b = 0; b < fft_size; b++){
                while(ri < mh_rng.size() && b > mh_rng[ri].second) ri++;
                if(ri < mh_rng.size() && b >= mh_rng[ri].first) continue;  // 노치 bin은 갱신 스킵
                float v = rp[b];
                float p = max_hold_spectrum[b] - DECAY_PER_FRAME;
                max_hold_spectrum[b] = (v > p) ? v : p;
            }
            last_maxhold_sp_idx = sp_idx;
            mh_gen++;
        }
    }

    bool cv=(cached_sp_idx==sp_idx&&cached_pan==freq_pan&&cached_zoom==freq_zoom&&
             cached_px==np&&cached_pmin==display_power_min&&cached_pmax==display_power_max);
    if(!cv){
        // assign() 대신 resize() - fill 불필요 (아래 루프가 전부 덮어씀)
        if((int)current_spectrum.size() != np) current_spectrum.resize(np, -80.0f);
        std::lock_guard<std::mutex> lk(data_mtx);
        float nyq=sr_mhz/2.0f; int hf=header.fft_size/2;
        int mi=sp_idx%MAX_FFTS_MEMORY;
        const float* rowp=fft_data.data()+mi*fft_size;
        // Peak detection: 각 픽셀에 매핑되는 빈 범위의 최대값 사용
        auto freq_to_bin=[&](float fd)->int{
            int b=(fd>=0)?(int)((fd/nyq)*hf+0.5f):fft_size+(int)((fd/nyq)*hf-0.5f);
            return std::max(0,std::min(fft_size-1,b));
        };
        // pad=1 HOST(헤드리스) 프레임은 zero-pad sinc 보간이 없어 bin 당 픽셀이 1 미만인
        // 깊은 줌에서 계단이 보인다 → Catmull-Rom 으로 bin 사이를 메워 pad=4 의 시각적
        // 부드러움을 근사. pad=4 프레임(fft_size>fft_input_size)은 이 분기를 타지 않아
        // 기존 픽셀값과 완전히 동일.
        bool pad1 = (fft_input_size > 0 && fft_input_size == fft_size);
        float bins_per_px = ((de-ds)/(2.0f*nyq)) * (float)fft_size / (float)np;
        if(pad1 && bins_per_px < 1.0f){
            int hfl = fft_size/2;
            auto row_at=[&](int k)->float{        // k = 주파수순 인덱스 (0 = -nyq)
                k = std::max(0, std::min(fft_size-1, k));
                return rowp[(k + hfl) % fft_size];
            };
            for(int px=0;px<np;px++){
                float fd = ds + ((float)px + 0.5f)/np*(de-ds);
                float kf = (fd + nyq)/(2.0f*nyq)*(float)fft_size;   // freq_to_bin 과 동일 규약 (half-bin 오프셋 없음)
                int   k1 = (int)floorf(kf);
                float t  = kf - (float)k1;
                float p0=row_at(k1-1), p1=row_at(k1), p2=row_at(k1+1), p3=row_at(k1+2);
                current_spectrum[px] = p1 + 0.5f*t*((p2-p0)
                                       + t*((2.0f*p0-5.0f*p1+4.0f*p2-p3)
                                       + t*(3.0f*(p1-p2)+p3-p0)));
            }
        } else {
            for(int px=0;px<np;px++){
                float fd0=ds+(float)px/np*(de-ds);
                float fd1=ds+(float)(px+1)/np*(de-ds);
                int b0=freq_to_bin(fd0), b1=freq_to_bin(fd1);
                if(b0>b1) std::swap(b0,b1);
                float mx=-200.0f;
                for(int b=b0;b<=b1;b++) if(rowp[b]>mx) mx=rowp[b];
                current_spectrum[px]=mx;
            }
        }
        cached_sp_idx=sp_idx; cached_pan=freq_pan; cached_zoom=freq_zoom;
        cached_px=np; cached_pmin=display_power_min; cached_pmax=display_power_max;
    }
    // ── 노치필터 오버라이드: fft_data는 pristine 유지, 렌더용으로만 치환 ──
    // 각 노치의 좌/우 인접 bin median + spread를 EMA로 블렌딩 > 프레임 간 안정.
    // 렌더에서 직선 보간 + 노치 폭·FFT bin 비례 sine 변동으로 자연스럽게 부드럽게.
    // 노치 픽셀 판정은 MHz 구간 overlap > DC(센터) 걸치는 bin wrap 오탐 차단.
    static thread_local std::vector<NotchFilter> nlocal;
    {
        std::lock_guard<std::mutex> lk(notches_mtx);
        nlocal = notches;
    }
    static thread_local std::vector<int> px_notch;
    px_notch.assign(np, -1);
    float cf_mhz_loc = (float)(header.center_frequency/1e6);
    float sr_mhz_loc = sr_mhz;
    // bin > 절대 MHz (IQ FFT: 양수 주파수=[0, hf-1], 음수=[hf, fft_size-1])
    const int   hf_sp  = fft_size/2;
    const float nyq_sp = sr_mhz_loc/2.0f;
    auto bin_to_mhz_sp = [&](int b) -> float {
        float fd = (b < hf_sp) ? (float)b/hf_sp*nyq_sp : (float)(b-fft_size)/hf_sp*nyq_sp;
        return cf_mhz_loc + fd;
    };
    // median (정렬 없이 O(N))
    auto median_of = [](std::vector<float>& v) -> float {
        if(v.empty()) return -80.0f;
        if(v.size() == 1) return v[0];
        size_t k = v.size()/2;
        std::nth_element(v.begin(), v.begin()+k, v.end());
        return v[k];
    };
    // spread (15~85 percentile 폭의 절반, 강한 outlier 배제된 변동 폭)
    // full sort 대신 nth_element 2회 — 반드시 q85 먼저, 그 다음 좌측 파티션에서 q15
    // (순서 바꾸면 두 번째 호출이 첫 결과를 흐트러뜨림). 값은 정렬본과 동일.
    auto spread_of = [](std::vector<float>& v) -> float {
        if(v.size() < 4) return 2.0f;
        size_t q15 = v.size() * 15 / 100;
        size_t q85 = v.size() * 85 / 100;
        if(q85 <= q15) return 2.0f;
        std::nth_element(v.begin(), v.begin()+q85, v.end());
        float v85 = v[q85];
        std::nth_element(v.begin(), v.begin()+q15, v.begin()+q85);
        return std::max(0.5f, (v85 - v[q15]) * 0.5f);
    };
    if(!nlocal.empty()){
        std::lock_guard<std::mutex> lk(data_mtx);
        int mi = sp_idx % MAX_FFTS_MEMORY;
        const float* rowp = fft_data.data() + mi*fft_size;
        bool mh_valid = (max_hold_mode != 0 && (int)max_hold_spectrum.size() == fft_size && fft_size > 0);
        float bin_width_mhz = (sr_mhz_loc > 0 && fft_size > 0) ? (sr_mhz_loc / (float)fft_size) : 1e-6f;
        constexpr float EMA_ALPHA = 0.15f;  // 새 값 반영 비율 (1-α는 이전 값 유지)
        bool tm_on = tm_active.load();
        for(size_t ni=0; ni<nlocal.size(); ni++){
            float lo = nlocal[ni].freq_lo_mhz;
            float hi = nlocal[ni].freq_hi_mhz;
            float nbr_mhz = std::max((hi - lo) * 2.0f, bin_width_mhz * 64.0f);
            // 프레임×노치당 힙할당 방지 (같은 함수 내 다른 스크래치와 동일 패턴)
            static thread_local std::vector<float> left_bins, right_bins, left_mh, right_mh;
            left_bins.clear(); right_bins.clear(); left_mh.clear(); right_mh.clear();
            // fd 구간 > 보수적 bin 윈도우 매핑 (±64 bin 마진) - 윈도우만 스캔,
            // per-bin float 비교는 기존과 동일하게 유지
            auto scan_bins = [&](int b0, int b1){
                if(b0 > b1) return;  // 빈 세그먼트 skip
                for(int b=b0; b<=b1; b++){
                    float mhz = bin_to_mhz_sp(b);
                    if(mhz >= lo - nbr_mhz && mhz < lo){
                        left_bins.push_back(rowp[b]);
                        if(mh_valid) left_mh.push_back(max_hold_spectrum[b]);
                    } else if(mhz > hi && mhz <= hi + nbr_mhz){
                        right_bins.push_back(rowp[b]);
                        if(mh_valid) right_mh.push_back(max_hold_spectrum[b]);
                    }
                }
            };
            {
                constexpr int BIN_MARGIN = 64;  // float 반올림 대비 보수적 마진
                int   hf_w  = fft_size/2;
                float nyq_w = sr_mhz_loc/2.0f;
                float fdA = (lo - nbr_mhz) - cf_mhz_loc;
                float fdB = (hi + nbr_mhz) - cf_mhz_loc;
                if(nyq_w > 0 && hf_w > 0){
                    // 양수 fd 세그먼트: bins [0, hf-1] (DC 걸침 시 음수 fd와 분할 스캔)
                    if(fdB >= 0.0f){
                        int b0 = (int)std::floor(std::max(fdA, 0.0f)/nyq_w*hf_w) - BIN_MARGIN;
                        int b1 = (int)std::ceil (std::min(fdB, nyq_w)/nyq_w*hf_w) + BIN_MARGIN;
                        scan_bins(std::max(0, b0), std::min(hf_w-1, b1));
                    }
                    // 음수 fd 세그먼트: bins [hf, fft_size-1]
                    if(fdA < 0.0f){
                        int b0 = (int)std::floor(fft_size + std::max(fdA, -nyq_w)/nyq_w*hf_w) - BIN_MARGIN;
                        int b1 = (int)std::ceil (fft_size + std::min(fdB, 0.0f)/nyq_w*hf_w) + BIN_MARGIN;
                        scan_bins(std::max(hf_w, b0), std::min(fft_size-1, b1));
                    }
                } else {
                    scan_bins(0, fft_size-1);  // 비정상 헤더 시 전체 스캔 (기존 동작)
                }
            }
            // 즉시값 계산 (median + spread)
            float ll = median_of(left_bins), lr = median_of(right_bins);
            float ls = spread_of(left_bins), rs = spread_of(right_bins);
            if(left_bins.empty()  && !right_bins.empty()){ ll = lr; ls = rs; }
            if(right_bins.empty() && !left_bins.empty()){  lr = ll; rs = ls; }
            // EMA 블렌딩: 첫 프레임은 즉시값으로 초기화, 이후는 누적. TM 모드에서는 업데이트 스킵(freeze).
            if(!nlocal[ni].inited){
                nlocal[ni].lo_lvl = ll; nlocal[ni].hi_lvl = lr;
                nlocal[ni].lo_spread = ls; nlocal[ni].hi_spread = rs;
                nlocal[ni].inited = true;
            } else if(!tm_on){
                nlocal[ni].lo_lvl    = (1-EMA_ALPHA)*nlocal[ni].lo_lvl    + EMA_ALPHA*ll;
                nlocal[ni].hi_lvl    = (1-EMA_ALPHA)*nlocal[ni].hi_lvl    + EMA_ALPHA*lr;
                nlocal[ni].lo_spread = (1-EMA_ALPHA)*nlocal[ni].lo_spread + EMA_ALPHA*ls;
                nlocal[ni].hi_spread = (1-EMA_ALPHA)*nlocal[ni].hi_spread + EMA_ALPHA*rs;
            }
            if(mh_valid){
                float mll = median_of(left_mh), mlr = median_of(right_mh);
                float mls = spread_of(left_mh), mrs = spread_of(right_mh);
                if(left_mh.empty()  && !right_mh.empty()){ mll = mlr; mls = mrs; }
                if(right_mh.empty() && !left_mh.empty()){  mlr = mll; mrs = mls; }
                if(!nlocal[ni].mh_inited){
                    nlocal[ni].mh_lo_lvl = mll; nlocal[ni].mh_hi_lvl = mlr;
                    nlocal[ni].mh_lo_spread = mls; nlocal[ni].mh_hi_spread = mrs;
                    nlocal[ni].mh_inited = true;
                } else if(!tm_on){
                    nlocal[ni].mh_lo_lvl    = (1-EMA_ALPHA)*nlocal[ni].mh_lo_lvl    + EMA_ALPHA*mll;
                    nlocal[ni].mh_hi_lvl    = (1-EMA_ALPHA)*nlocal[ni].mh_hi_lvl    + EMA_ALPHA*mlr;
                    nlocal[ni].mh_lo_spread = (1-EMA_ALPHA)*nlocal[ni].mh_lo_spread + EMA_ALPHA*mls;
                    nlocal[ni].mh_hi_spread = (1-EMA_ALPHA)*nlocal[ni].mh_hi_spread + EMA_ALPHA*mrs;
                }
            }
        }
    }
    // EMA 결과를 원본 notches에 write-back
    if(!nlocal.empty()){
        std::lock_guard<std::mutex> lk(notches_mtx);
        if(notches.size() == nlocal.size()){
            for(size_t ni=0; ni<nlocal.size(); ni++){
                notches[ni].lo_lvl    = nlocal[ni].lo_lvl;
                notches[ni].hi_lvl    = nlocal[ni].hi_lvl;
                notches[ni].lo_spread = nlocal[ni].lo_spread;
                notches[ni].hi_spread = nlocal[ni].hi_spread;
                notches[ni].inited    = nlocal[ni].inited;
                notches[ni].mh_lo_lvl    = nlocal[ni].mh_lo_lvl;
                notches[ni].mh_hi_lvl    = nlocal[ni].mh_hi_lvl;
                notches[ni].mh_lo_spread = nlocal[ni].mh_lo_spread;
                notches[ni].mh_hi_spread = nlocal[ni].mh_hi_spread;
                notches[ni].mh_inited    = nlocal[ni].mh_inited;
                notches[ni].edge_lvl_L   = nlocal[ni].edge_lvl_L;
                notches[ni].edge_lvl_R   = nlocal[ni].edge_lvl_R;
                notches[ni].edge_inited  = nlocal[ni].edge_inited;
            }
        }
    }
    // px_notch 세팅: 픽셀 주파수 구간 [fd0, fd1]이 노치 구간과 overlap하면 마크
    // (bin 변환 거치지 않음 > DC 가로지름 오탐 차단)
    // 동시에 노치별 픽셀 범위 [p_start, p_end] 추적 > 경계 anchor 탐색에 사용
    static thread_local std::vector<std::pair<int,int>> notch_px_range;
    notch_px_range.assign(nlocal.size(), {np, -1});  // {first_px, last_px}
    if(!nlocal.empty()){
        for(int px=0; px<np; px++){
            float fd0 = ds + (float)px    /np * (de-ds);
            float fd1 = ds + (float)(px+1)/np * (de-ds);
            for(size_t ni=0; ni<nlocal.size(); ni++){
                float n_lo_rel = nlocal[ni].freq_lo_mhz - cf_mhz_loc;
                float n_hi_rel = nlocal[ni].freq_hi_mhz - cf_mhz_loc;
                if(fd1 >= n_lo_rel && fd0 <= n_hi_rel){
                    px_notch[px] = (int)ni;
                    auto& r = notch_px_range[ni];
                    if(px < r.first) r.first = px;
                    if(px > r.second) r.second = px;
                    break;
                }
            }
        }
    }
    // 경계 anchor 값: 노치 바로 옆 non-notch 인접 5 픽셀의 median + EMA 블렌딩
    // (단일 픽셀은 1프레임 transient에 취약 > median으로 robust, EMA로 추가 안정)
    // 인접이 또 다른 노치이면 바깥으로 탐색, 끝까지 없으면 EMA median fallback.
    static thread_local std::vector<float> edge_val_L, edge_val_R;
    edge_val_L.assign(nlocal.size(), -80.0f);
    edge_val_R.assign(nlocal.size(), -80.0f);
    constexpr int EDGE_WINDOW = 5;
    constexpr float EDGE_EMA_ALPHA = 0.2f;
    bool tm_on_edge = tm_active.load();
    auto collect_median_outward = [&](int start_px, int dir) -> float {
        // start_px에서 시작해 dir(-1=왼쪽, +1=오른쪽)으로 non-notch 픽셀 EDGE_WINDOW개 수집 후 median
        static thread_local std::vector<float> samples;
        samples.clear();
        int p = start_px;
        while(p >= 0 && p < np && (int)samples.size() < EDGE_WINDOW){
            if(px_notch[p] < 0 && p < (int)current_spectrum.size()){
                samples.push_back(current_spectrum[p]);
            } else if(px_notch[p] >= 0){
                // 노치 영역 만나면 건너뛰지 말고 바깥 계속 탐색
            }
            p += dir;
        }
        if(samples.empty()) return std::numeric_limits<float>::quiet_NaN();
        size_t k = samples.size()/2;
        std::nth_element(samples.begin(), samples.begin()+k, samples.end());
        return samples[k];
    };
    for(size_t ni=0; ni<nlocal.size(); ni++){
        auto& r = notch_px_range[ni];
        float raw_L, raw_R;
        if(r.second < r.first){
            raw_L = nlocal[ni].lo_lvl;
            raw_R = nlocal[ni].hi_lvl;
        } else {
            // 좌측: p_start-1부터 왼쪽으로 탐색해서 5개 non-notch 픽셀 median
            int pl = r.first - 1;
            while(pl >= 0 && px_notch[pl] >= 0) pl--;
            float mL = collect_median_outward(pl, -1);
            raw_L = std::isnan(mL) ? nlocal[ni].lo_lvl : mL;
            // 우측: p_end+1부터 오른쪽으로 탐색해서 5개 non-notch 픽셀 median
            int pr = r.second + 1;
            while(pr < np && px_notch[pr] >= 0) pr++;
            float mR = collect_median_outward(pr, +1);
            raw_R = std::isnan(mR) ? nlocal[ni].hi_lvl : mR;
        }
        // EMA 블렌딩 (첫 프레임 초기화, TM 모드에서는 업데이트 스킵)
        if(!nlocal[ni].edge_inited){
            nlocal[ni].edge_lvl_L = raw_L;
            nlocal[ni].edge_lvl_R = raw_R;
            nlocal[ni].edge_inited = true;
        } else if(!tm_on_edge){
            nlocal[ni].edge_lvl_L = (1-EDGE_EMA_ALPHA)*nlocal[ni].edge_lvl_L + EDGE_EMA_ALPHA*raw_L;
            nlocal[ni].edge_lvl_R = (1-EDGE_EMA_ALPHA)*nlocal[ni].edge_lvl_R + EDGE_EMA_ALPHA*raw_R;
        }
        edge_val_L[ni] = nlocal[ni].edge_lvl_L;
        edge_val_R[ni] = nlocal[ni].edge_lvl_R;
    }

    // AddPolyline 1회 호출 - cache 히트 시 ImVec2 재계산 스킵
    {
        float pr_inv=1.0f/std::max(1.0f,display_power_max-display_power_min);
        static thread_local std::vector<ImVec2> sp_pts;
        // cache miss 이거나 gx/gy/gh가 바뀐 경우에만 재계산
        static thread_local float sp_cached_gx=0,sp_cached_gy=0,sp_cached_gh=0;
        // Max Decay Pass 2에서 노치 영역을 base 곡선과 일치시키기 위한 dB 캐시
        static thread_local std::vector<float> sp_dB;
        bool pts_dirty = !cv || (int)sp_pts.size()!=np
                      || sp_cached_gx!=gx || sp_cached_gy!=gy || sp_cached_gh!=gh
                      || (!nlocal.empty() && !tm_active.load());  // 노치 활성 시 매 프레임 재계산 (TM 모드에서는 freeze 유지 위해 제외)
        if(pts_dirty){
            sp_pts.resize(np);
            sp_dB.resize(np);
            constexpr float TWO_PI = 6.28318530718f;
            constexpr float PI_CONST = 3.14159265359f;
            constexpr float AMP_SCALE = 0.3f;           // 진폭 배수 (sin taper로 경계는 자동 0)
            constexpr float WAVE_BIN_PER_CYCLE = 40.0f; // 40 bin당 1 파장 (더 완만, 덜 오밀조밀)
            float bin_width_mhz = (sr_mhz_loc > 0 && fft_size > 0) ? (sr_mhz_loc / (float)fft_size) : 1e-6f;
            // 노치별 상수(cycles/위상 3개) 사전계산 — 픽셀마다 fmod 3회 재계산 방지 (동일식·동일값)
            struct NotchWave { float cycles, ph1, ph2, ph3; };
            static thread_local std::vector<NotchWave> nwave;
            nwave.resize(nlocal.size());
            for(size_t k=0;k<nlocal.size();k++){
                float bw = nlocal[k].freq_hi_mhz - nlocal[k].freq_lo_mhz;
                float notch_bin_cnt = std::max(1.0f, bw / bin_width_mhz);
                nwave[k].cycles = std::max(0.5f, notch_bin_cnt / WAVE_BIN_PER_CYCLE);
                nwave[k].ph1 = std::fmod(nlocal[k].freq_lo_mhz * 1234.567f, TWO_PI);
                nwave[k].ph2 = std::fmod(nlocal[k].freq_lo_mhz * 2345.678f + 1.3f, TWO_PI);
                nwave[k].ph3 = std::fmod(nlocal[k].freq_lo_mhz * 3456.789f + 2.7f, TWO_PI);
            }
            for(int px=0;px<np;px++){
                int ni = px_notch[px];
                float v;
                if(ni < 0){
                    v = current_spectrum[px];
                } else {
                    // ─ Layer 1: 경계 정확 매칭 ─ edge 픽셀 실값을 anchor로
                    float v_L = edge_val_L[ni];
                    float v_R = edge_val_R[ni];
                    // ─ Layer 2: cubic smoothstep base (S자 곡선, 양 끝 접선 0) ─
                    int p_start = notch_px_range[ni].first;
                    int p_end   = notch_px_range[ni].second;
                    float span = (float)std::max(1, p_end - p_start);
                    float tt = (float)(px - p_start) / span;
                    tt = std::max(0.0f, std::min(1.0f, tt));
                    float h = tt*tt*(3.0f - 2.0f*tt);  // smoothstep
                    float base = v_L + h * (v_R - v_L);
                    // ─ Layer 3: sin(πt) 테이퍼 × 3-sine 합성 변동 (상수는 nwave 사전계산) ─
                    float cycles = nwave[ni].cycles;
                    float wave = 0.55f * std::sin(tt * cycles * TWO_PI       + nwave[ni].ph1)
                               + 0.30f * std::sin(tt * cycles * TWO_PI * 1.7f + nwave[ni].ph2)
                               + 0.15f * std::sin(tt * cycles * TWO_PI * 2.3f + nwave[ni].ph3);
                    float taper = std::sin(tt * PI_CONST);  // 0 at t=0,1; 1 at t=0.5
                    float amp = (nlocal[ni].lo_spread + (nlocal[ni].hi_spread - nlocal[ni].lo_spread) * tt) * AMP_SCALE;
                    v = base + wave * amp * taper;
                }
                sp_dB[px] = v;  // Max Decay Pass 2가 노치 영역에서 동일 값 차용
                float t=(v-display_power_min)*pr_inv;
                t=t<0.0f?0.0f:t>1.0f?1.0f:t;
                sp_pts[px]=ImVec2(gx+(float)px, gy+(1.0f-t)*gh);
            }
            sp_cached_gx=gx; sp_cached_gy=gy; sp_cached_gh=gh;
        }
        // 노치 없으면 단일 폴리라인, 있으면 녹색/빨간 세그먼트 분할 그리기
        // 세그먼트 경계에서 gap 방지 위해 다음 세그먼트의 첫 점 1개를 포함해서 연결
        if(nlocal.empty()){
            dl->AddPolyline(sp_pts.data(), np, IM_COL32(0,255,0,255), ImDrawFlags_None, 1.5f);
        } else {
            int i=0;
            while(i<np){
                int cur = px_notch[i];
                int j=i+1;
                while(j<np && px_notch[j]==cur) j++;
                int end = std::min(np, j+1);  // 다음 세그먼트 첫 점까지 포함해 gap 방지
                if(end-i >= 2){
                    ImU32 col = (cur>=0) ? IM_COL32(255,60,60,255) : IM_COL32(0,255,0,255);
                    dl->AddPolyline(&sp_pts[i], end-i, col, ImDrawFlags_None, 1.5f);
                }
                i=j;
            }
        }

        // ── Max Decay 노란 선 ───────────────────────────────────────────
        if(max_hold_mode != 0 && (int)max_hold_spectrum.size() == fft_size && fft_size > 0){
            static thread_local std::vector<ImVec2> mh_pts;
            static thread_local std::vector<float>  mh_vals;  // dB 값 (2-pass용)
            mh_pts.resize(np);
            // Pass1+Pass2 캐시: max_hold_spectrum gen + 표시 파라미터가 그대로면 스킵
            // (노치 활성 시에는 캐시 비활성 - sp_dB가 매 프레임 바뀜)
            static thread_local uint64_t mh_cached_gen = (uint64_t)-1;
            static thread_local int   mh_cached_np = -1, mh_cached_fft = -1;
            static thread_local float mh_cached_ds = 0, mh_cached_de = 0, mh_cached_sr = 0;
            bool mh_cache_ok = nlocal.empty()
                            && mh_cached_gen == mh_gen && mh_cached_np == np
                            && mh_cached_ds == ds && mh_cached_de == de
                            && mh_cached_fft == fft_size && mh_cached_sr == sr_mhz
                            && (int)mh_vals.size() == np;
            if(!mh_cache_ok){
                mh_vals.resize(np);
                float nyq2 = sr_mhz / 2.0f;
                int hf2 = fft_size / 2;
                auto freq_to_bin2 = [&](float fd) -> int {
                    int b = (fd >= 0) ? (int)((fd/nyq2)*hf2 + 0.5f)
                                      : fft_size + (int)((fd/nyq2)*hf2 - 0.5f);
                    return std::max(0, std::min(fft_size-1, b));
                };
                // ─ Pass 1: 모든 픽셀을 기존 peak-detection으로 계산 (노치 영역 포함)
                // > 노치 밖 값 확정 + 노치 영역의 "edge 인접 픽셀 값"도 이 결과에서 조회
                // (pad=1 프레임 깊은 줌에서는 base 스펙트럼과 동일하게 Catmull-Rom 보간)
                bool mh_pad1 = (fft_input_size > 0 && fft_input_size == fft_size);
                float mh_bpp = ((de-ds)/(2.0f*nyq2)) * (float)fft_size / (float)np;
                if(mh_pad1 && mh_bpp < 1.0f){
                    int hfl2 = fft_size/2;
                    auto mh_at=[&](int k)->float{
                        k = std::max(0, std::min(fft_size-1, k));
                        return max_hold_spectrum[(k + hfl2) % fft_size];
                    };
                    for(int px = 0; px < np; px++){
                        float fd = ds + ((float)px + 0.5f)/np*(de-ds);
                        float kf = (fd + nyq2)/(2.0f*nyq2)*(float)fft_size;   // freq_to_bin2 와 동일 규약
                        int   k1 = (int)floorf(kf);
                        float t  = kf - (float)k1;
                        float p0=mh_at(k1-1), p1=mh_at(k1), p2=mh_at(k1+1), p3=mh_at(k1+2);
                        mh_vals[px] = p1 + 0.5f*t*((p2-p0)
                                      + t*((2.0f*p0-5.0f*p1+4.0f*p2-p3)
                                      + t*(3.0f*(p1-p2)+p3-p0)));
                    }
                } else {
                    for(int px = 0; px < np; px++){
                        float fd0 = ds + (float)px    / np * (de-ds);
                        float fd1 = ds + (float)(px+1)/ np * (de-ds);
                        int b0 = freq_to_bin2(fd0), b1 = freq_to_bin2(fd1);
                        if(b0 > b1) std::swap(b0, b1);
                        float mx = -200.0f;
                        for(int b = b0; b <= b1; b++)
                            if(max_hold_spectrum[b] > mx) mx = max_hold_spectrum[b];
                        mh_vals[px] = mx;
                    }
                }
                // ─ Pass 2: 노치 영역은 base 보간 곡선(sp_dB)과 동일하게 덮어써서
                //   Max Decay 노란 선이 사실상 안 보이게 (잔상 제거)
                if(!nlocal.empty() && (int)sp_dB.size() == np){
                    for(int px = 0; px < np; px++){
                        if(px_notch[px] >= 0) mh_vals[px] = sp_dB[px];
                    }
                }
                if(nlocal.empty()){
                    mh_cached_gen = mh_gen; mh_cached_np = np;
                    mh_cached_ds = ds; mh_cached_de = de;
                    mh_cached_fft = fft_size; mh_cached_sr = sr_mhz;
                } else {
                    mh_cached_gen = (uint64_t)-1;  // 노치 활성 시 캐시 비활성 유지
                }
            }
            // ─ mh_vals > mh_pts (화면 좌표 변환) - 캐시와 무관하게 항상 실행
            for(int px = 0; px < np; px++){
                float t = (mh_vals[px] - display_power_min) * pr_inv;
                t = t < 0.0f ? 0.0f : (t > 1.0f ? 1.0f : t);
                mh_pts[px] = ImVec2(gx + (float)px, gy + (1.0f - t) * gh);
            }
            // 노치 없으면 단일 노란 폴리라인, 있으면 노란/빨간 세그먼트 분할 (1 px 오버랩)
            if(nlocal.empty()){
                dl->AddPolyline(mh_pts.data(), np, IM_COL32(255,220,0,255),
                                ImDrawFlags_None, 1.5f);
            } else {
                int i=0;
                while(i<np){
                    int cur = px_notch[i];
                    int j=i+1;
                    while(j<np && px_notch[j]==cur) j++;
                    int end = std::min(np, j+1);
                    if(end-i >= 2){
                        ImU32 col = (cur>=0) ? IM_COL32(255,60,60,255)
                                             : IM_COL32(255,220,0,255);
                        dl->AddPolyline(&mh_pts[i], end-i, col, ImDrawFlags_None, 1.5f);
                    }
                    i=j;
                }
            }
            dl->AddText(ImVec2(gx + 4, gy + 2),
                        IM_COL32(255,220,0,255), "MAX DECAY");
        }
    }
    // 파워 축 그리드 라인 + 레이블 (모든 값 읽기 전용 — 클릭/편집 없음)
    // 드래그는 여전히 가능 (아래 pax InvisibleButton에서 처리)
    // 라벨 문자열/폭은 표시범위가 바뀔 때만 재계산 (프레임당 snprintf+CalcTextSize 11회 제거)
    {
        static thread_local char  ax_lb[11][16];
        static thread_local float ax_tsx[11], ax_tsy = 0.0f;
        static thread_local float ax_pmin = 1e9f, ax_pmax = 1e9f;
        if(ax_pmin != display_power_min || ax_pmax != display_power_max){
            ax_pmin = display_power_min; ax_pmax = display_power_max;
            for(int i=0;i<=10;i++){
                float db = display_power_max - (display_power_max - display_power_min) * (float)i / 10.0f;
                snprintf(ax_lb[i], sizeof(ax_lb[i]), "%.0f", db);
                ImVec2 ts = ImGui::CalcTextSize(ax_lb[i]);
                ax_tsx[i] = ts.x; ax_tsy = ts.y;
            }
        }
        for(int i=0;i<=10;i++){
            float y = gy + (float)i/10.0f * gh;
            if(i > 0 && i < 10)
                dl->AddLine(ImVec2(gx,y),ImVec2(gx+gw,y),IM_COL32(60,60,60,100),1);
            dl->AddLine(ImVec2(gx-5,y),ImVec2(gx,y),IM_COL32(100,100,100,200),1);
            float lx = gx - 10 - ax_tsx[i];
            // i=0: 최상단 max 값 (상단 바 겹침 방지 위해 아래로 살짝 이동)
            float ly = (i == 0) ? y + 4 : y - ax_tsy * 0.5f;
            dl->AddText(ImVec2(lx, ly), IM_COL32(200,200,200,255), ax_lb[i]);
        }
    }

    draw_freq_axis(dl,gx,gw,gy,gh,false);
    draw_all_channels(dl,gx,gw,gy,gh,true);

    // ── Band Plan 14px 라벨 띠 (스펙트럼 상단) ───────────────────────────
    if(band_bar_active){
        // 세대 게이트: 밴드플랜/카테고리 sync 수신 시에만 스냅샷 재구성.
        static thread_local uint32_t band_seen_gen = 0;
        static thread_local ImU32 cat_col[256];
        static thread_local bool  cat_have[256];
        static thread_local std::vector<BandSegment> bands;
        uint32_t cur_gen = g_band_ui_gen.load(std::memory_order_acquire);
        if(band_seen_gen != cur_gen){
            band_seen_gen = cur_gen;
            memset(cat_col, 0, sizeof(cat_col));
            memset(cat_have, 0, sizeof(cat_have));
            {   // Snapshot category id → RGB so we don't lock per band entry.
                std::lock_guard<std::mutex> lk(HostBandCategories::g_mtx);
                for(auto& c : HostBandCategories::g_cats){
                    if(!c.valid) continue;
                    cat_col[c.id]  = IM_COL32(c.r, c.g, c.b, 110);
                    cat_have[c.id] = true;
                }
            }
            std::lock_guard<std::mutex> lk(band_mtx);
            bands = band_segments;
        }
        ImU32 fallback_col = IM_COL32(160,160,160,110);
        // 뒤배경 (어두운 회색)
        dl->AddRectFilled(ImVec2(gx, band_bar_y),
                          ImVec2(gx+gw, band_bar_y+BAND_BAR_H),
                          IM_COL32(25,25,30,255));
        float cf_mhz_b = (float)(header.center_frequency/1e6);
        float vis_lo = cf_mhz_b + ds, vis_hi = cf_mhz_b + de;
        for(auto& b : bands){
            float lo = std::max(b.freq_lo_mhz, vis_lo);
            float hi = std::min(b.freq_hi_mhz, vis_hi);
            if(hi <= lo) continue;
            float x0 = gx + (lo - vis_lo) / (vis_hi - vis_lo) * gw;
            float x1 = gx + (hi - vis_lo) / (vis_hi - vis_lo) * gw;
            ImU32 col = cat_have[b.category] ? cat_col[b.category] : fallback_col;
            dl->AddRectFilled(ImVec2(x0, band_bar_y+1),
                              ImVec2(x1, band_bar_y+BAND_BAR_H-1), col);
            // 라벨이 폭 안에 들어갈 때만 그리기
            if(b.label[0]){
                ImVec2 ts = ImGui::CalcTextSize(b.label);
                if(x1 - x0 >= ts.x + 6){
                    float lx = x0 + ((x1 - x0) - ts.x) * 0.5f;
                    float ly = band_bar_y + (BAND_BAR_H - ts.y) * 0.5f;
                    dl->AddText(ImVec2(lx, ly), IM_COL32(245,245,245,255), b.label);
                }
            }
        }
        // 띠 위 hover/click — 별도 InvisibleButton
        ImGui::SetCursorScreenPos(ImVec2(gx, band_bar_y));
        ImGui::InvisibleButton("##band_bar", ImVec2(gw, BAND_BAR_H));
        bool bar_hov = ImGui::IsItemHovered() && !main_mouse_blocked();
        if(bar_hov){
            ImVec2 mp = ImGui::GetIO().MousePos;
            float mhz_at = vis_lo + (mp.x - gx) / gw * (vis_hi - vis_lo);
            // 마우스 위치 segment 찾기
            const BandSegment* hit = nullptr;
            for(auto& b : bands)
                if(mhz_at >= b.freq_lo_mhz && mhz_at <= b.freq_hi_mhz){ hit = &b; break; }
            if(hit){
                ImGui::SetTooltip("%s\n%.4f - %.4f MHz\n%s",
                    hit->label[0]?hit->label:"(unnamed)",
                    hit->freq_lo_mhz, hit->freq_hi_mhz,
                    hit->description[0]?hit->description:"");
            }
            // 우클릭 → 컨텍스트 메뉴 (Add/Info/Delete, 위치별 분기)
            if(ImGui::IsMouseClicked(ImGuiMouseButton_Right)){
                ImGui::OpenPopup("##band_ctx");
            }
        }

        // ── Add/Edit 모달 상태 (band_bar 영역 안에서 OpenPopup, 모달 자체는 항상 렌더) ─
        struct BandModalState {
            bool open = false;
            bool is_edit = false;       // false=Add, true=Info(Edit)
            float orig_lo = 0, orig_hi = 0;  // update key (편집 전 원본)
            float freq_lo = 0, freq_hi = 0;
            int   category = 10;
            char  label[24] = {};
            char  description[128] = {};
            bool  focus_set = false;
        };
        static BandModalState bm;

        // 컨텍스트 메뉴
        if(ImGui::BeginPopup("##band_ctx")){
            ImVec2 mp = ImGui::GetIO().MousePos;
            float mhz_at = vis_lo + (mp.x - gx) / gw * (vis_hi - vis_lo);
            const BandSegment* hit2 = nullptr;
            for(auto& b : bands)
                if(mhz_at >= b.freq_lo_mhz && mhz_at <= b.freq_hi_mhz){ hit2 = &b; break; }

            bool has_hit = (hit2 != nullptr);

            // [빈 위치] Add 활성, Info/Delete 비활성
            // [있는 위치] Add 없음, Info/Delete 활성
            if(!has_hit){
                if(ImGui::MenuItem("Add")){
                    bm = BandModalState{};
                    bm.open = true; bm.is_edit = false;
                    bm.freq_lo = mhz_at;
                    bm.freq_hi = mhz_at + 0.025f;  // 기본 25 kHz
                    bm.category = 10;
                    bm.focus_set = false;
                }
                ImGui::BeginDisabled();
                ImGui::MenuItem("Info");
                ImGui::PushStyleColor(ImGuiCol_Text, IM_COL32(255,80,80,255));
                ImGui::MenuItem("Delete");
                ImGui::PopStyleColor();
                ImGui::EndDisabled();
            } else {
                if(ImGui::MenuItem("Info")){
                    bm = BandModalState{};
                    bm.open = true; bm.is_edit = true;
                    bm.orig_lo = hit2->freq_lo_mhz;
                    bm.orig_hi = hit2->freq_hi_mhz;
                    bm.freq_lo = hit2->freq_lo_mhz;
                    bm.freq_hi = hit2->freq_hi_mhz;
                    bm.category = (int)hit2->category;
                    strncpy(bm.label,       hit2->label,       sizeof(bm.label)-1);
                    strncpy(bm.description, hit2->description, sizeof(bm.description)-1);
                    bm.focus_set = false;
                }
                ImGui::PushStyleColor(ImGuiCol_Text, IM_COL32(255,80,80,255));
                if(ImGui::MenuItem("Delete")){
                    if(net_cli){
                        net_cli->cmd_band_remove(hit2->freq_lo_mhz, hit2->freq_hi_mhz);
                    }
                }
                ImGui::PopStyleColor();
            }
            ImGui::EndPopup();
        }

        // ── Add/Edit 모달 본체 (info_modal 양식 차용, 5필드로 축소) ──────
        if(bm.open){
            ImGui::SetNextWindowSize(ImVec2(420.f, 0.f));
            ImGui::SetNextWindowPos(ImVec2(ImGui::GetIO().DisplaySize.x*0.5f - 210.f,
                                           ImGui::GetIO().DisplaySize.y*0.30f),
                                    ImGuiCond_Appearing);
            ImGui::SetNextWindowBgAlpha(0.97f);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 8.f);
            ImGui::PushStyleColor(ImGuiCol_WindowBg, ImVec4(0.08f,0.10f,0.16f,1.f));
            const char* title = bm.is_edit ? "Band Info##band_modal" : "Add Band##band_modal";
            ImGui::Begin(title, &bm.open,
                ImGuiWindowFlags_NoResize|ImGuiWindowFlags_AlwaysAutoResize|ImGuiWindowFlags_NoCollapse);

            const float LBL_W = 96.f;
            // Label
            ImGui::AlignTextToFramePadding();
            ImGui::Text("Label");      ImGui::SameLine(LBL_W);
            ImGui::SetNextItemWidth(280);
            if(!bm.focus_set){ ImGui::SetKeyboardFocusHere(); bm.focus_set = true; }
            ImGui::InputText("##bm_label", bm.label, sizeof(bm.label));

            // Frequency Lo
            ImGui::AlignTextToFramePadding();
            ImGui::Text("Freq Lo");    ImGui::SameLine(LBL_W);
            ImGui::SetNextItemWidth(140);
            ImGui::InputFloat("##bm_lo", &bm.freq_lo, 0.f, 0.f, "%.4f MHz");

            // Frequency Hi
            ImGui::AlignTextToFramePadding();
            ImGui::Text("Freq Hi");    ImGui::SameLine(LBL_W);
            ImGui::SetNextItemWidth(140);
            ImGui::InputFloat("##bm_hi", &bm.freq_hi, 0.f, 0.f, "%.4f MHz");

            // Category combo (host-owned dynamic list)
            std::vector<PktBandCategory> cats_snapshot;
            {
                std::lock_guard<std::mutex> lk(HostBandCategories::g_mtx);
                for(auto& c : HostBandCategories::g_cats)
                    if(c.valid) cats_snapshot.push_back(c);
            }
            ImGui::AlignTextToFramePadding();
            ImGui::Text("Category");   ImGui::SameLine(LBL_W);
            ImGui::SetNextItemWidth(180);
            // 현재 선택된 cat id의 이름 찾기
            const char* cur_name = "(none)";
            for(auto& c : cats_snapshot) if(c.id == (uint8_t)bm.category){ cur_name = c.name; break; }
            if(ImGui::BeginCombo("##bm_cat", cur_name)){
                for(auto& c : cats_snapshot){
                    ImGui::PushID((int)c.id);
                    // 컬러 스와치 + 이름
                    ImVec4 col4(c.r/255.f, c.g/255.f, c.b/255.f, 1.f);
                    ImGui::ColorButton("##sw", col4, ImGuiColorEditFlags_NoTooltip|ImGuiColorEditFlags_NoBorder, ImVec2(12,12));
                    ImGui::SameLine();
                    bool sel = ((uint8_t)bm.category == c.id);
                    if(ImGui::Selectable(c.name, sel)) bm.category = (int)c.id;
                    if(sel) ImGui::SetItemDefaultFocus();
                    ImGui::PopID();
                }
                ImGui::Separator();
                if(ImGui::Selectable("Manage categories...")) {
                    extern bool g_band_cat_modal_open;
                    g_band_cat_modal_open = true;
                }
                ImGui::EndCombo();
            }

            // Description (multi-line)
            ImGui::AlignTextToFramePadding();
            ImGui::Text("Description");ImGui::SameLine(LBL_W);
            ImGui::SetNextItemWidth(280);
            ImGui::InputText("##bm_desc", bm.description, sizeof(bm.description));

            ImGui::Spacing();
            // OK / Cancel
            bool valid = (bm.freq_hi > bm.freq_lo) && bm.label[0];
            // Enter 키로 OK (모달 안에서 입력 중 Enter 누르면 OK 누른 효과)
            bool enter_submit = ImGui::IsWindowFocused(ImGuiFocusedFlags_RootAndChildWindows) &&
                                ImGui::IsKeyPressed(ImGuiKey_Enter, false) &&
                                !ImGui::IsKeyDown(ImGuiMod_Shift);
            float bw = 80.f*2 + ImGui::GetStyle().ItemSpacing.x;
            ImGui::SetCursorPosX((ImGui::GetWindowWidth() - bw) * 0.5f);
            if(!valid) ImGui::BeginDisabled();
            if(ImGui::Button("OK", ImVec2(80,0)) || (valid && enter_submit)){
                if(bm.is_edit){
                    // freq_lo/hi 식별자 변경됐을 수 있어 remove + add 조합 사용
                    if(net_cli){
                        if(fabsf(bm.orig_lo - bm.freq_lo) > 1e-4f
                        || fabsf(bm.orig_hi - bm.freq_hi) > 1e-4f){
                            net_cli->cmd_band_remove(bm.orig_lo, bm.orig_hi);
                            net_cli->cmd_band_add(bm.freq_lo, bm.freq_hi,
                                                  (uint8_t)bm.category, bm.label, bm.description);
                        } else {
                            net_cli->cmd_band_update(bm.freq_lo, bm.freq_hi,
                                                     (uint8_t)bm.category, bm.label, bm.description);
                        }
                    }
                } else {
                    if(net_cli){
                        net_cli->cmd_band_add(bm.freq_lo, bm.freq_hi,
                                              (uint8_t)bm.category, bm.label, bm.description);
                    }
                }
                bm.open = false;
            }
            if(!valid) ImGui::EndDisabled();
            ImGui::SameLine();
            if(ImGui::Button("Cancel", ImVec2(80,0)) || ImGui::IsKeyPressed(ImGuiKey_Escape, false)){
                bm.open = false;
            }
            ImGui::End();
            ImGui::PopStyleColor();
            ImGui::PopStyleVar();
        }

        // ── Category Manage modal ────────────────────────────────────────
        if(g_band_cat_modal_open){
            ImGui::SetNextWindowSize(ImVec2(440.f, 0.f));
            ImGui::SetNextWindowPos(ImVec2(ImGui::GetIO().DisplaySize.x*0.5f - 220.f,
                                           ImGui::GetIO().DisplaySize.y*0.25f),
                                    ImGuiCond_Appearing);
            ImGui::SetNextWindowBgAlpha(0.97f);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 8.f);
            ImGui::PushStyleColor(ImGuiCol_WindowBg, ImVec4(0.08f,0.10f,0.16f,1.f));
            ImGui::Begin("Manage Band Categories##band_cat_modal", &g_band_cat_modal_open,
                ImGuiWindowFlags_NoResize|ImGuiWindowFlags_AlwaysAutoResize|ImGuiWindowFlags_NoCollapse);

            std::vector<PktBandCategory> cats_snap;
            {
                std::lock_guard<std::mutex> lk(HostBandCategories::g_mtx);
                for(auto& c : HostBandCategories::g_cats)
                    if(c.valid) cats_snap.push_back(c);
            }
            std::sort(cats_snap.begin(), cats_snap.end(),
                [](const PktBandCategory& a, const PktBandCategory& b){ return a.id < b.id; });

            // 기존 카테고리 목록 — 행마다 색/이름/삭제
            for(auto& c : cats_snap){
                ImGui::PushID((int)c.id);
                ImVec4 col4(c.r/255.f, c.g/255.f, c.b/255.f, 1.f);
                if(ImGui::ColorEdit3("##col", &col4.x,
                    ImGuiColorEditFlags_NoInputs|ImGuiColorEditFlags_NoLabel|ImGuiColorEditFlags_NoTooltip)){
                    PktBandCategory upd = c;
                    upd.r = (uint8_t)(col4.x*255); upd.g = (uint8_t)(col4.y*255); upd.b = (uint8_t)(col4.z*255);
                    if(net_cli) net_cli->cmd_band_cat_upsert(upd.id, upd.name, upd.r, upd.g, upd.b);
                }
                ImGui::SameLine();
                char idbuf[16]; snprintf(idbuf, sizeof(idbuf), "#%u", (unsigned)c.id);
                ImGui::TextDisabled("%s", idbuf);
                ImGui::SameLine();
                char nm_edit[24]; memset(nm_edit, 0, sizeof(nm_edit));
                strncpy(nm_edit, c.name, sizeof(nm_edit)-1);
                ImGui::SetNextItemWidth(220);
                if(ImGui::InputText("##nm", nm_edit, sizeof(nm_edit),
                                    ImGuiInputTextFlags_EnterReturnsTrue) && nm_edit[0]){
                    PktBandCategory upd = c;
                    strncpy(upd.name, nm_edit, sizeof(upd.name)-1);
                    if(net_cli) net_cli->cmd_band_cat_upsert(upd.id, upd.name, upd.r, upd.g, upd.b);
                }
                ImGui::SameLine();
                ImGui::PushStyleColor(ImGuiCol_Text, IM_COL32(255,80,80,255));
                if(ImGui::SmallButton("X")){
                    if(net_cli) net_cli->cmd_band_cat_delete(c.id);
                }
                ImGui::PopStyleColor();
                ImGui::PopID();
            }

            ImGui::Separator();
            ImGui::Text("Add new category:");
            static char  s_new_name[24] = {};
            static float s_new_col[3]   = {0.6f, 0.6f, 0.6f};
            ImGui::SetNextItemWidth(200);
            ImGui::InputText("##newnm", s_new_name, sizeof(s_new_name));
            ImGui::SameLine();
            ImGui::ColorEdit3("##newcol", s_new_col,
                ImGuiColorEditFlags_NoInputs|ImGuiColorEditFlags_NoLabel|ImGuiColorEditFlags_NoTooltip);
            ImGui::SameLine();
            bool can_add = s_new_name[0] != 0;
            if(!can_add) ImGui::BeginDisabled();
            if(ImGui::Button("Add")){
                // 사용 가능한 가장 작은 id (11~255 중 비어있는 첫 번째)
                std::set<uint8_t> used;
                for(auto& c : cats_snap) used.insert(c.id);
                int new_id = 11;
                while(new_id < 256 && used.count((uint8_t)new_id)) new_id++;
                if(new_id < 256){
                    uint8_t r = (uint8_t)(s_new_col[0]*255);
                    uint8_t g = (uint8_t)(s_new_col[1]*255);
                    uint8_t b = (uint8_t)(s_new_col[2]*255);
                    if(net_cli) net_cli->cmd_band_cat_upsert((uint8_t)new_id, s_new_name, r, g, b);
                    s_new_name[0] = 0;
                }
            }
            if(!can_add) ImGui::EndDisabled();

            ImGui::Spacing();
            if(ImGui::Button("Close", ImVec2(80,0))
                || ImGui::IsKeyPressed(ImGuiKey_Escape, false)){
                g_band_cat_modal_open = false;
            }

            ImGui::End();
            ImGui::PopStyleColor();
            ImGui::PopStyleVar();
        }
    }

    ImGui::SetCursorScreenPos(ImVec2(gx,gy));
    ImGui::InvisibleButton("sp_graph",ImVec2(gw,gh));
    // 오버레이 열려있으면 hover 자체를 부정 — max hold/툴팁/줌휠/노치 더블클릭 일괄 차단.
    bool hov=ImGui::IsItemHovered() && !main_mouse_blocked();

    // ── Ctrl+우클릭 드래그: 노치필터 생성 (파워스펙트럼 전용, 채널 생성보다 우선) ─
    {
        ImVec2 mp = ImGui::GetIO().MousePos;
        bool ctrl = ImGui::GetIO().KeyCtrl;
        bool in_sp = (mp.x>=gx && mp.x<=gx+gw && mp.y>=gy && mp.y<=gy+gh);
        if(!main_mouse_blocked() && ctrl && in_sp &&
           ImGui::IsMouseClicked(ImGuiMouseButton_Right)){
            notch_drag.selecting = true;
            notch_drag.drag_x0 = notch_drag.drag_x1 = mp.x;
        }
        if(notch_drag.selecting && ImGui::IsMouseDown(ImGuiMouseButton_Right)){
            notch_drag.drag_x1 = mp.x;
            ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW);
            float x0 = std::min(notch_drag.drag_x0, notch_drag.drag_x1);
            float x1 = std::max(notch_drag.drag_x0, notch_drag.drag_x1);
            dl->AddRectFilled(ImVec2(x0,gy), ImVec2(x1,gy+gh), IM_COL32(220,60,60,60));
            dl->AddRect(ImVec2(x0,gy), ImVec2(x1,gy+gh), IM_COL32(220,60,60,200));
        }
        if(notch_drag.selecting && ImGui::IsMouseReleased(ImGuiMouseButton_Right)){
            notch_drag.selecting = false;
            float x0 = std::min(notch_drag.drag_x0, notch_drag.drag_x1);
            float x1 = std::max(notch_drag.drag_x0, notch_drag.drag_x1);
            if(x1-x0 > 4.0f){
                NotchFilter n;
                n.freq_lo_mhz = x_to_abs(x0, gx, gw);
                n.freq_hi_mhz = x_to_abs(x1, gx, gw);
                if(n.freq_hi_mhz < n.freq_lo_mhz) std::swap(n.freq_lo_mhz, n.freq_hi_mhz);
                {
                    std::lock_guard<std::mutex> lk(notches_mtx);
                    // 겹치는 기존 노치들과 합집합으로 병합 (체인 병합을 위해 반복)
                    bool merged = true;
                    while(merged){
                        merged = false;
                        for(auto it = notches.begin(); it != notches.end(); ){
                            if(n.freq_hi_mhz >= it->freq_lo_mhz && n.freq_lo_mhz <= it->freq_hi_mhz){
                                n.freq_lo_mhz = std::min(n.freq_lo_mhz, it->freq_lo_mhz);
                                n.freq_hi_mhz = std::max(n.freq_hi_mhz, it->freq_hi_mhz);
                                it = notches.erase(it);
                                merged = true;
                            } else ++it;
                        }
                    }
                    notches.push_back(n);
                }  // notches_mtx 풀림
                // 추가된 노치 범위의 Max Decay 누적값 리셋 — 옛 신호 잔상 제거
                if(max_hold_mode != 0){
                    std::lock_guard<std::mutex> lk_mh(data_mtx);
                    if((int)max_hold_spectrum.size() == fft_size && fft_size > 0){
                        float cf_mhz_r = (float)(header.center_frequency/1e6);
                        float nyq_r    = sr_mhz / 2.0f;
                        int   hf_r     = fft_size / 2;
                        for(int b = 0; b < fft_size; b++){
                            float fd  = (b < hf_r) ? (float)b/hf_r*nyq_r : (float)(b-fft_size)/hf_r*nyq_r;
                            float mhz = cf_mhz_r + fd;
                            if(mhz >= n.freq_lo_mhz && mhz <= n.freq_hi_mhz)
                                max_hold_spectrum[b] = -200.0f;
                        }
                        mh_gen++;
                    }
                }
                cached_sp_idx = -1;  // TM 모드에서도 다음 프레임에 1회 재계산 유발
            }
        }
    }

    {
        ImVec2 _mp = ImGui::GetIO().MousePos;
        bool in_band_bar = band_bar_active &&
                           _mp.y >= band_bar_y && _mp.y <= band_bar_y + BAND_BAR_H;
        if(!main_mouse_blocked() && !in_band_bar) handle_new_channel_drag(gx,gw);
    }
    int sel_before = selected_ch;
    if(!region.active && !main_mouse_blocked()) handle_channel_interactions(gx,gw,gy,gh);

    // ── 좌클릭 토글 > Max Hold (채널 위가 아닌 빈 영역 클릭에서만) ──────
    // NOTE: 더블클릭 제거보다 먼저 실행해야 함 - 더블클릭 두 번째 클릭에서
    //       노치가 먼저 제거되면 in_notch 가드가 풀려 Max Hold가 잘못 토글됨
    if(hov && !eid_panel_open && !log_panel_open
       && ImGui::IsMouseClicked(ImGuiMouseButton_Left)
       && !ImGui::GetIO().KeyCtrl && !ImGui::GetIO().KeyShift){
        ImVec2 m = ImGui::GetIO().MousePos;
        float af = x_to_abs(m.x, gx, gw);
        // 노치 영역 안에서 좌클릭 > Max Hold 토글 스킵 (더블클릭 제거 UX와 간섭 방지)
        bool in_notch = false;
        {
            std::lock_guard<std::mutex> lk(notches_mtx);
            for(auto& n : notches) if(af>=n.freq_lo_mhz && af<=n.freq_hi_mhz){ in_notch=true; break; }
        }
        float mhz_per_px = (de - ds) / std::max(1.0f, gw);
        float edge_mhz = 6.0f * mhz_per_px;
        bool on_channel = false;
        for(int i = 0; i < MAX_CHANNELS; i++){
            if(!channels[i].filter_active) continue;
            float cs = std::min(channels[i].s, channels[i].e);
            float ce = std::max(channels[i].s, channels[i].e);
            if(af >= cs - edge_mhz && af <= ce + edge_mhz){ on_channel = true; break; }
        }
        // handle_channel_interactions에서 채널을 선택했다면 빈 영역 아님
        bool sel_changed = (selected_ch != sel_before);
        bool any_drag = new_drag.active;
        for(int i = 0; i < MAX_CHANNELS && !any_drag; i++)
            if(channels[i].resize_drag || channels[i].move_drag) any_drag = true;
        if(!on_channel && !sel_changed && !any_drag && !in_notch){
            // Off(0) <> Max Decay(1)
            max_hold_mode = max_hold_mode ? 0 : 1;
            if(max_hold_mode != 0){
                max_hold_spectrum.assign(fft_size, -200.0f);
                last_maxhold_sp_idx = -1;
                last_maxhold_cf = header.center_frequency;
                last_maxhold_fft_size = fft_size;
                mh_gen++;
            }
        }
    }

    // ── 좌클릭 더블클릭 > 노치필터 제거 (Max Hold 블록 뒤에 배치) ─────────
    if(hov && !eid_panel_open && !log_panel_open
       && ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left)
       && !ImGui::GetIO().KeyCtrl && !ImGui::GetIO().KeyShift){
        float af = x_to_abs(ImGui::GetIO().MousePos.x, gx, gw);
        std::lock_guard<std::mutex> lk(notches_mtx);
        for(auto it=notches.begin(); it!=notches.end(); ++it){
            if(af>=it->freq_lo_mhz && af<=it->freq_hi_mhz){
                notches.erase(it);
                cached_sp_idx = -1;  // TM 모드에서도 다음 프레임에 1회 재계산 유발
                break;
            }
        }
    }
    if(hov && !eid_panel_open && !log_panel_open){
        ImVec2 mm=ImGui::GetIO().MousePos;
        float af=x_to_abs(mm.x,gx,gw);
        char info[48]; snprintf(info,48,"%.3f MHz",af);
        ImVec2 ts=ImGui::CalcTextSize(info);
        float tx=gx+gw-ts.x-4, ty=gy+2;
        dl->AddRectFilled(ImVec2(tx-2,ty),ImVec2(tx+ts.x+2,ty+ts.y+4),IM_COL32(20,20,20,220));
        dl->AddRect(ImVec2(tx-2,ty),ImVec2(tx+ts.x+2,ty+ts.y+4),IM_COL32(100,100,100,255));
        dl->AddText(ImVec2(tx,ty+2),IM_COL32(0,255,0,255),info);
        if(!main_mouse_blocked()) handle_zoom_scroll(gx,gw,mm.x);
    }
    // ── 선택 채널 SNR 최댓값: 채널 BW 안 전력 합 vs 채널 좌우 바깥 bin 하위 25% (실시간 행) ──
    // 감쇠 없이 최댓값 유지. 채널·CF·SR·FFT·필터 경계가 바뀌면 리셋. 표시는 상단바 SQL 옆.
    {
        static thread_local int   snr_idx=-1, snr_ch=-1, snr_fft=0;
        static thread_local uint64_t snr_cf=0; static thread_local float snr_sr=0, snr_s=0, snr_e=0;
        const bool valid=(selected_ch>=0 && selected_ch<MAX_CHANNELS && channels[selected_ch].filter_active
                          && total_ffts>0 && fft_size>0 && sr_mhz>0);
        const float cs=valid?channels[selected_ch].s:0, ce=valid?channels[selected_ch].e:0;
        if(!valid || selected_ch!=snr_ch || header.center_frequency!=snr_cf || sr_mhz!=snr_sr
           || fft_size!=snr_fft || cs!=snr_s || ce!=snr_e){
            sel_snr_ok=false; snr_idx=-1;
            snr_ch=valid?selected_ch:-1; snr_cf=header.center_frequency; snr_sr=sr_mhz;
            snr_fft=fft_size; snr_s=cs; snr_e=ce;
        }
        if(valid && sp_idx!=snr_idx){
            snr_idx=sp_idx;
            const float cf=(float)(header.center_frequency/1e6);
            const int   hf=fft_size/2;
            const float lo=std::min(cs,ce)-cf, hi=std::max(cs,ce)-cf;
            const int k0=(int)std::ceil(lo/sr_mhz*fft_size), k1=(int)std::floor(hi/sr_mhz*fft_size);
            const int nb=k1-k0+1, side=std::max(nb,8);
            if(nb>=1 && k0>=-hf && k1<hf){
                std::lock_guard<std::mutex> lk(data_mtx);
                const float* rp=fft_data.data()+(sp_idx%MAX_FFTS_MEMORY)*fft_size;
                auto bin=[&](int k){ return (k+fft_size)%fft_size; };
                std::vector<float> nz;
                for(int k=k0-side;k<k0;k++) if(k>=-hf) nz.push_back(rp[bin(k)]);
                for(int k=k1+1;k<=k1+side;k++) if(k<hf) nz.push_back(rp[bin(k)]);
                if(nz.size()>=4){
                    std::nth_element(nz.begin(),nz.begin()+nz.size()/4,nz.end());
                    double n=pow(10.0,nz[nz.size()/4]/10.0)*nb, s=0;
                    for(int k=k0;k<=k1;k++) s+=pow(10.0,rp[bin(k)]/10.0);
                    float db=(float)(10.0*log10(std::max(s/n-1.0,0.01)));
                    if(!sel_snr_ok || db>sel_snr_db) sel_snr_db=db;
                    sel_snr_ok=true;
                }
            }
        }
    }
    // 파워 축 드래그
    // 드래그 방향: 위로 > 값 증가, 아래로 > 값 감소
    // 상반부 드래그 > max 조절, 하반부 > min 조절
    {
        ImGui::SetCursorScreenPos(ImVec2(full_x,gy));
        ImGui::InvisibleButton("pax",ImVec2(AXIS_LABEL_WIDTH,gh));
        static float drag_start_y=0, drag_start_val=0;
        static bool  drag_is_max=false;
        if(ImGui::IsItemActive() && !main_mouse_blocked()){
            if(ImGui::IsMouseClicked(ImGuiMouseButton_Left)){
                ImVec2 m2=ImGui::GetMousePos();
                float mid_y=gy+gh*0.5f;
                drag_is_max = (m2.y <= mid_y);
                drag_start_y   = m2.y;
                drag_start_val = drag_is_max ? display_power_max : display_power_min;
            }
            if(ImGui::IsMouseDragging(ImGuiMouseButton_Left,0)){
                float dy   = ImGui::GetMousePos().y - drag_start_y;
                float range= display_power_max - display_power_min;
                float delta= -dy * (range / std::max(1.0f, gh));
                if(drag_is_max){
                    display_power_max = drag_start_val + delta;
                    if(display_power_max - display_power_min < 5.f)
                        display_power_max = display_power_min + 5.f;
                } else {
                    display_power_min = drag_start_val + delta;
                    if(display_power_max - display_power_min < 5.f)
                        display_power_min = display_power_max - 5.f;
                }
                join_manual_scale = true;
                cached_sp_idx=-1;
            }
        }
    }

    // ── 주파수 축 드래그 > center frequency 이동 (SDR++ 스타일) ──────────
    {
        float fax_y = gy + gh;  // 주파수 레이블 영역 상단
        float fax_h = BOTTOM_LABEL_HEIGHT;
        ImGui::SetCursorScreenPos(ImVec2(gx, fax_y));
        ImGui::InvisibleButton("freq_axis_drag", ImVec2(gw, fax_h));
        // 오버레이 중엔 hover 부정 — 창 밖 클릭이 SDR 재튜닝시키던 문제 차단.
        bool fax_hov = ImGui::IsItemHovered() && !main_mouse_blocked();
        if(fax_hov) ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW);

        if(fax_hov && ImGui::IsMouseClicked(ImGuiMouseButton_Left)){
            freq_drag_active = true;
            freq_drag_start_x = ImGui::GetIO().MousePos.x;
            freq_drag_start_cf = (float)(header.center_frequency / 1e6);
        }
        if(freq_drag_active){
            ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW);
            if(ImGui::IsMouseDown(ImGuiMouseButton_Left)){
                float dx = ImGui::GetIO().MousePos.x - freq_drag_start_x;
                // 화면 픽셀 > MHz 변환: 현재 표시 범위 기준
                float ds2, de2; get_disp(ds2, de2);
                float mhz_per_px = (de2 - ds2) / gw;
                float new_cf = freq_drag_start_cf - dx * mhz_per_px;
                if(new_cf < 0.1f) new_cf = 0.1f;
                // 캡처 스레드에 주파수 변경 요청 (블로킹 방지).
                // 값이 실제로 바뀐 프레임에만 올린다 — 마우스를 안 움직여도 매 프레임
                // 재요청하면 캡처루프가 그때마다 autoscale 을 리셋해 완주를 못 한다.
                if(fabsf(new_cf - pending_cf.load(std::memory_order_relaxed)) > 1e-4f){
                    pending_cf.store(new_cf, std::memory_order_relaxed);
                    freq_req.store(true, std::memory_order_release);
                }
            } else {
                freq_drag_active = false;
            }
        }
    }
}

void FFTViewer::draw_waterfall_area(ImDrawList* dl, float full_x, float full_y, float total_w, float total_h){
    if(total_w < AXIS_LABEL_WIDTH + 2.0f || total_h < 4.0f) return;
    float gx=full_x+AXIS_LABEL_WIDTH, gy=full_y;
    float gw=total_w-AXIS_LABEL_WIDTH, gh=total_h;
    dl->AddRectFilled(ImVec2(full_x,full_y),ImVec2(full_x+total_w,full_y+total_h),IM_COL32(10,10,10,255));
    // /rx stop 시 검은 화면만 표시
    if(rx_stopped.load()) { draw_freq_axis(dl,gx,gw,gy,gh,true); return; }
    if(!waterfall_texture) create_waterfall_texture();
    // 타임머신 모드 아닐 때만 텍스처 업데이트
    // 워터폴 텍스처 업데이트: TM 모드 중에도 계속 갱신 (복귀 시 검은화면 방지)
    // catch-up 루프: 프레임 사이 새 행이 2개 이상 생겨도(행 18/s > 저프레임)
    // 빠짐없이 업로드 — 최소화 15fps 스로틀·순간 프레임드랍 시 줄무늬 방지.
    if(total_ffts>0&&last_wf_update_idx!=current_fft_idx){
        int cur = current_fft_idx;
        int from = last_wf_update_idx + 1;
        // from>cur: SR/FFT size 변경으로 카운터 리셋 → 현재 행만 업로드
        if(last_wf_update_idx < 0 || from > cur || cur - from >= MAX_FFTS_MEMORY) from = cur;
        for(int fi = from; fi <= cur; fi++) update_wf_row(fi);
        last_wf_update_idx = cur;
    }
    if(waterfall_texture){
        float ds,de; get_disp(ds,de);
        float nyq=header.sample_rate/2.0f/1e6f;
        int dr2=std::min(total_ffts,MAX_FFTS_MEMORY);
        int tex_w=std::min(fft_size, 16384);
        if(tex_w<1) tex_w=1;
        float half_texel=0.5f/tex_w;
        float us=(ds+nyq)/(2*nyq)+half_texel, ue=(de+nyq)/(2*nyq)+half_texel;
        float dh=(dr2>=(int)gh)?gh:(float)dr2;
        // 타임머신: tm_display_fft_idx 기준, 일반: current_fft_idx 기준
        // 매 프레임 tm_update_display() 호출 → 60초 한계 follow 동작 반영
        if(tm_active.load()) tm_update_display();
        int disp_idx=tm_active.load() ? tm_display_fft_idx : current_fft_idx;
        float half_texel_v=0.5f/MAX_FFTS_MEMORY;
        float vn=(float)(disp_idx%MAX_FFTS_MEMORY)/MAX_FFTS_MEMORY;
        float vt=vn+1.0f/MAX_FFTS_MEMORY-half_texel_v;
        float vb=vt-dh/MAX_FFTS_MEMORY+half_texel_v;
        ImTextureID tid=(ImTextureID)(intptr_t)waterfall_texture;
        dl->AddImage(tid,ImVec2(gx,gy),ImVec2(gx+gw,gy+dh),ImVec2(us,vt),ImVec2(ue,vb),IM_COL32(255,255,255,255));
    }
    draw_freq_axis(dl,gx,gw,gy,gh,true);
    draw_all_channels(dl,gx,gw,gy,gh,false);

    // ── 좌측 시간/이벤트 태그 렌더링 ─────────────────────────────────────
    {
        float rps=(float)header.sample_rate/(float)fft_input_size/(float)time_average;
        if(rps<=0) rps=37.5f;
        int disp_idx=tm_active.load() ? tm_display_fft_idx : current_fft_idx;
        float label_x=full_x; // AXIS_LABEL_WIDTH 영역 내
        float label_w=gx-full_x;

        std::lock_guard<std::mutex> lk(wf_events_mtx);
        for(auto& ev : wf_events){
            // 현재 뷰 기준 몇 행 위인지
            int row=disp_idx - ev.fft_idx;
            if(row<0||row>=(int)gh) continue; // 화면 밖

            float ey=gy+(float)row;

            if(ev.type==0){
                // 5초 단위 시간 태그: 텍스트만
                ImVec2 tsz=ImGui::CalcTextSize(ev.label);
                float tx=label_x+(label_w-tsz.x)/2.0f;
                if(tx<label_x) tx=label_x;
                dl->AddText(ImVec2(tx,ey-ImGui::GetFontSize()/2),
                            IM_COL32(180,180,180,200), ev.label);
            } else {
                // TM_IQ Start(1) / Stop(2): 가로 선 + 텍스트
                ImU32 col=(ev.type==1)?IM_COL32(80,200,255,200):IM_COL32(255,100,100,200);
                // 가로 선: 좌측 태그 영역부터 워터폴 전체 폭까지
                dl->AddLine(ImVec2(label_x,ey),ImVec2(gx+gw,ey),col,1.0f);
                ImVec2 tsz=ImGui::CalcTextSize(ev.label);
                float tx=label_x+1;
                // 텍스트가 레이블 영역 넘치면 잘라서 표시
                dl->AddText(ImVec2(tx,ey-ImGui::GetFontSize()),col,ev.label);
            }
        }
    }
    ImGui::SetCursorScreenPos(ImVec2(gx,gy));
    ImGui::InvisibleButton("wf_graph",ImVec2(gw,gh));
    // 오버레이 열려있으면 hover 부정 — 툴팁/줌휠/region 편집 일괄 차단.
    bool hov=ImGui::IsItemHovered() && !main_mouse_blocked();
    {
        // 마우스가 워터폴 영역 안에 있을 때만 채널 드래그 시작 허용 (band bar 우클릭 보호)
        ImVec2 _mp = ImGui::GetIO().MousePos;
        bool in_wf_area = (_mp.y >= gy && _mp.y <= gy + gh);
        if(!main_mouse_blocked() && in_wf_area) handle_new_channel_drag(gx,gw);
    }
    if(!region.active && !main_mouse_blocked()) handle_channel_interactions(gx,gw,gy,gh);

    // ── Ctrl+우클릭 드래그: 영역 IQ 녹음 선택 ────────────────────────────
    {
        ImGuiIO& mio=ImGui::GetIO();
        ImVec2 mp=mio.MousePos;
        bool ctrl=mio.KeyCtrl;
        // 오버레이 중엔 in_wf 를 부정 — region 신규선택/편집/더블클릭 해제 일괄 차단.
        bool in_wf=(mp.x>=gx&&mp.x<=gx+gw&&mp.y>=gy&&mp.y<=gy+gh)&&!main_mouse_blocked();

        // ── 신규 선택: Ctrl+우클릭 드래그 ──────────────────────────────
        if(!main_mouse_blocked()
           &&ctrl&&ImGui::IsMouseClicked(ImGuiMouseButton_Right)&&in_wf){
            region.selecting=true; region.active=false;
            region.edit_mode=RegionSel::EDIT_NONE;
            region.drag_x0=mp.x; region.drag_y0=mp.y;
            region.drag_x1=mp.x; region.drag_y1=mp.y;
        }
        if(region.selecting&&ImGui::IsMouseDown(ImGuiMouseButton_Right)){
            region.drag_x1=mp.x; region.drag_y1=mp.y;
            ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeAll);
        }
        if(region.selecting&&ImGui::IsMouseReleased(ImGuiMouseButton_Right)){
            region.selecting=false;
            float rx0=std::min(region.drag_x0,region.drag_x1);
            float rx1=std::max(region.drag_x0,region.drag_x1);
            float ry0=std::min(region.drag_y0,region.drag_y1);
            float ry1=std::max(region.drag_y0,region.drag_y1);
            if(rx1-rx0>4&&ry1-ry0>4){
                region.freq_lo=x_to_abs(rx0,gx,gw);
                region.freq_hi=x_to_abs(rx1,gx,gw);
                int disp_idx=tm_active.load()?tm_display_fft_idx:current_fft_idx;
                region.fft_top=disp_idx-(int)(ry0-gy);
                region.fft_bot=disp_idx-(int)(ry1-gy);
                if(region.fft_top<0) region.fft_top=0;   // 데이터 없는 아래쪽 행 → 음수 slot 방지
                if(region.fft_bot<0) region.fft_bot=0;
                // wall_time_ms 기반 타임스탬프 (JOIN 포함 정확한 시간, ms 정밀도)
                {
                    int64_t wt_top_ms = fft_idx_to_wall_time_ms(region.fft_top);
                    int64_t wt_bot_ms = fft_idx_to_wall_time_ms(region.fft_bot);
                    if(wt_top_ms > 0 && wt_bot_ms > 0){
                        region.time_end_ms   = wt_top_ms;
                        region.time_start_ms = wt_bot_ms;
                    } else {
                        // fallback: rps 기반 (ms 단위)
                        float rps=(float)header.sample_rate/(float)fft_input_size/(float)time_average;
                        if(rps<=0) rps=37.5f;
                        int64_t now_ms=(int64_t)(std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::system_clock::now().time_since_epoch()).count());
                        region.time_end_ms  =now_ms-(int64_t)((current_fft_idx-region.fft_top)*1000.0f/rps);
                        region.time_start_ms=now_ms-(int64_t)((current_fft_idx-region.fft_bot)*1000.0f/rps);
                    }
                    int64_t sp_top = row_write_pos[region.fft_top % MAX_FFTS_MEMORY];
                    int64_t sp_bot = row_write_pos[region.fft_bot % MAX_FFTS_MEMORY];
                    if(sp_top > 0 && sp_bot > 0){
                        region.samp_end   = sp_top;
                        region.samp_start = sp_bot;
                    } else {
                        region.samp_start = region.samp_end = 0;
                    }
                }
                region.active=true;
                region.lclick_count=0; region.lclick_timer=0;
            }
        }

        // ── 활성 영역 이동/리사이즈 ─────────────────────────────────────
        if(region.active&&!region.selecting){
            int disp_idx=tm_active.load()?tm_display_fft_idx:current_fft_idx;
            float ry0=gy+(float)(disp_idx-region.fft_top);
            float ry1=gy+(float)(disp_idx-region.fft_bot);
            float rx0=abs_to_x(region.freq_lo,gx,gw);
            float rx1=abs_to_x(region.freq_hi,gx,gw);
            // 화면 클램프 (렌더용)
            float dry0=std::max(gy,std::min(gy+gh,ry0));
            float dry1=std::max(gy,std::min(gy+gh,ry1));
            float drx0=std::max(gx,std::min(gx+gw,rx0));
            float drx1=std::max(gx,std::min(gx+gw,rx1));

            const float E=6.0f; // 엣지 감지 픽셀
            // 픽셀 > 주파수 변환 배율 (MHz/px)
            float mhz_per_px=(region.freq_hi-region.freq_lo)/(rx1-rx0+1e-5f);
            // 주파수 최소 폭: 0.001MHz(1kHz)
            const float MIN_BW=0.001f;

            // 마우스가 어느 엣지에 있는지 판단 (편집 시작 전)
            bool on_edge_l=fabsf(mp.x-rx0)<E&&mp.y>=ry0&&mp.y<=ry1;
            bool on_edge_r=fabsf(mp.x-rx1)<E&&mp.y>=ry0&&mp.y<=ry1;
            bool on_edge_t=fabsf(mp.y-ry0)<E&&mp.x>=rx0&&mp.x<=rx1;
            bool on_edge_b=fabsf(mp.y-ry1)<E&&mp.x>=rx0&&mp.x<=rx1;
            bool inside_box=(mp.x>rx0+E&&mp.x<rx1-E&&mp.y>ry0+E&&mp.y<ry1-E);

            // 커서 모양
            if(region.edit_mode==RegionSel::EDIT_NONE&&in_wf&&!ctrl){
                if(on_edge_l||on_edge_r)         ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW);
                else if(on_edge_t||on_edge_b)     ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeNS);
                else if(inside_box)               ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeAll);
            }

            // 편집 시작: 엣지는 클릭 즉시, 내부 이동은 드래그 시작 시점에
            if(ImGui::IsMouseClicked(ImGuiMouseButton_Left)&&in_wf&&!ctrl&&
               region.edit_mode==RegionSel::EDIT_NONE){
                if(on_edge_l||on_edge_r||on_edge_t||on_edge_b){
                    region.edit_mx0=mp.x; region.edit_my0=mp.y;
                    region.edit_flo0=region.freq_lo; region.edit_fhi0=region.freq_hi;
                    region.edit_ftop0=region.fft_top; region.edit_fbot0=region.fft_bot;
                    if(on_edge_l)      region.edit_mode=RegionSel::EDIT_RESIZE_L;
                    else if(on_edge_r) region.edit_mode=RegionSel::EDIT_RESIZE_R;
                    else if(on_edge_t) region.edit_mode=RegionSel::EDIT_RESIZE_T;
                    else               region.edit_mode=RegionSel::EDIT_RESIZE_B;
                } else if(inside_box){
                    // 내부 클릭: 일단 이동 준비만 (드래그 시작 전까지 lclick 카운트 유지)
                    region.edit_mx0=mp.x; region.edit_my0=mp.y;
                    region.edit_flo0=region.freq_lo; region.edit_fhi0=region.freq_hi;
                    region.edit_ftop0=region.fft_top; region.edit_fbot0=region.fft_bot;
                    region.edit_mode=RegionSel::EDIT_MOVE; // 드래그 없으면 released에서 취소
                }
            }

            // 편집 중 (마우스 드래그)
            if(region.edit_mode!=RegionSel::EDIT_NONE&&ImGui::IsMouseDown(ImGuiMouseButton_Left)){
                float dx=mp.x-region.edit_mx0;
                float dy=mp.y-region.edit_my0;
                float df=dx*mhz_per_px;
                int   dr=(int)dy;

                switch(region.edit_mode){
                case RegionSel::EDIT_MOVE:
                    region.freq_lo=region.edit_flo0+df;
                    region.freq_hi=region.edit_fhi0+df;
                    region.fft_top=region.edit_ftop0-dr;
                    region.fft_bot=region.edit_fbot0-dr;
                    ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeAll);
                    break;
                case RegionSel::EDIT_RESIZE_L:
                    region.freq_lo=std::min(region.edit_flo0+df, region.freq_hi-MIN_BW);
                    ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW);
                    break;
                case RegionSel::EDIT_RESIZE_R:
                    region.freq_hi=std::max(region.edit_fhi0+df, region.freq_lo+MIN_BW);
                    ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW);
                    break;
                case RegionSel::EDIT_RESIZE_T:
                    region.fft_top=region.edit_ftop0-dr;
                    if(region.fft_top<=region.fft_bot) region.fft_top=region.fft_bot+1;
                    ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeNS);
                    break;
                case RegionSel::EDIT_RESIZE_B:
                    region.fft_bot=region.edit_fbot0-dr;
                    if(region.fft_bot>=region.fft_top) region.fft_bot=region.fft_top-1;
                    ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeNS);
                    break;
                default: break;
                }
            }

            // 편집 종료: time_start/end 재계산
            if(region.edit_mode!=RegionSel::EDIT_NONE&&ImGui::IsMouseReleased(ImGuiMouseButton_Left)){
                region.edit_mode=RegionSel::EDIT_NONE;
                float rps2=(float)header.sample_rate/(float)fft_input_size/(float)time_average;
                if(rps2<=0) rps2=37.5f;
                int64_t now2_ms=(int64_t)(std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::system_clock::now().time_since_epoch()).count());
                region.time_end_ms  =now2_ms-(int64_t)((current_fft_idx-region.fft_top)*1000.0f/rps2);
                region.time_start_ms=now2_ms-(int64_t)((current_fft_idx-region.fft_bot)*1000.0f/rps2);
            }
            // 내부 클릭 카운트 (드래그 없이 release된 경우만)
            if(ImGui::IsMouseReleased(ImGuiMouseButton_Left)&&in_wf&&!ctrl&&inside_box){
                float dmx=mp.x-region.edit_mx0, dmy=mp.y-region.edit_my0;
                if(fabsf(dmx)<4&&fabsf(dmy)<4){
                    region.lclick_count++; region.lclick_timer=0.4f;
                }
            }

            // ── 렌더링 ────────────────────────────────────────────────────
            dl->AddRectFilled(ImVec2(drx0,dry0),ImVec2(drx1,dry1),IM_COL32(255,40,40,50));
            dl->AddRect(ImVec2(drx0,dry0),ImVec2(drx1,dry1),IM_COL32(255,60,60,220),0,0,1.5f);
            // 엣지 하이라이트
            if(in_wf&&!ctrl&&region.edit_mode==RegionSel::EDIT_NONE){
                if(on_edge_l) dl->AddLine(ImVec2(rx0,dry0),ImVec2(rx0,dry1),IM_COL32(255,150,150,255),2.5f);
                if(on_edge_r) dl->AddLine(ImVec2(rx1,dry0),ImVec2(rx1,dry1),IM_COL32(255,150,150,255),2.5f);
                if(on_edge_t) dl->AddLine(ImVec2(drx0,ry0),ImVec2(drx1,ry0),IM_COL32(255,150,150,255),2.5f);
                if(on_edge_b) dl->AddLine(ImVec2(drx0,ry1),ImVec2(drx1,ry1),IM_COL32(255,150,150,255),2.5f);
            }
            char hint[96];
            float bw_mhz = region.freq_hi - region.freq_lo;
            float rps_disp = (float)header.sample_rate / (float)fft_input_size / (float)time_average;
            if(rps_disp <= 0) rps_disp = 37.5f;
            float dur_s = (float)(region.fft_top - region.fft_bot) / rps_disp;
            snprintf(hint, sizeof(hint), "BW : %.4f MHz   Duration : %.3f s", bw_mhz, dur_s);
            ImVec2 ts = ImGui::CalcTextSize(hint);
            float tx = drx0 + 4.f;
            float ty = dry0 - ts.y - 4.f;
            if(ty < gy + 2) ty = dry1 + 4.f;
            dl->AddRectFilled(ImVec2(tx-3, ty-2), ImVec2(tx+ts.x+3, ty+ts.y+2),
                              IM_COL32(0,0,0,170));
            dl->AddText(ImVec2(tx, ty), IM_COL32(255,200,200,255), hint);

            // 영역 해제: 영역 안 클릭 2회 또는 더블클릭
            // lclick 카운트 처리 (편집 중 아닐때)
            {
                region.lclick_timer-=ImGui::GetIO().DeltaTime;
                if(region.lclick_count>=2){ region.active=false; region.lclick_count=0; }
                if(region.lclick_timer<=0)  region.lclick_count=0;
                if(ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left)&&in_wf&&inside_box)
                    region.active=false;
            }
        }

        // ── 선택 중 미리보기 렌더링 ──────────────────────────────────────
        if(region.selecting){
            float rx0=std::min(region.drag_x0,region.drag_x1);
            float rx1=std::max(region.drag_x0,region.drag_x1);
            float ry0=std::min(region.drag_y0,region.drag_y1);
            float ry1=std::max(region.drag_y0,region.drag_y1);
            dl->AddRectFilled(ImVec2(rx0,ry0),ImVec2(rx1,ry1),IM_COL32(255,40,40,50));
            dl->AddRect(ImVec2(rx0,ry0),ImVec2(rx1,ry1),IM_COL32(255,60,60,220),0,0,1.5f);
        }
    }

    if(hov){
        ImVec2 mm=ImGui::GetIO().MousePos;
        float af=x_to_abs(mm.x,gx,gw);
        // 커서 y → fft_idx → wall-clock ms (HIST hover와 동일 포맷)
        int hov_disp_idx = tm_active.load() ? tm_display_fft_idx : current_fft_idx;
        int hov_fft_idx = hov_disp_idx - (int)(mm.y - gy);
        int64_t wt_ms = hov_fft_idx>=0 ? fft_idx_to_wall_time_ms(hov_fft_idx) : 0;
        if(wt_ms <= 0){
            float rps = (float)header.sample_rate / (float)fft_input_size / (float)time_average;
            if(rps <= 0) rps = 37.5f;
            int64_t now_ms = (int64_t)(std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::system_clock::now().time_since_epoch()).count());
            wt_ms = now_ms - (int64_t)((current_fft_idx - hov_fft_idx) * 1000.0f / rps);
        }
        time_t wt_sec = (time_t)(wt_ms / 1000);
        struct tm lt; KST::to_tm(wt_sec, lt);
        char tbuf[16]; strftime(tbuf, sizeof(tbuf), "%H:%M:%S", &lt);
        ImGui::SetTooltip("%s\n%.3f MHz", tbuf, af);
        if(!main_mouse_blocked()) handle_zoom_scroll(gx,gw,mm.x);
    }
}

// g_db_list / g_db_list_mtx: fft_viewer.cpp에서 정의 (CLI에서도 접근 가능)
extern std::vector<DbFileEntry> g_db_list;
extern std::mutex g_db_list_mtx;

// ── 채팅 슬래시 명령 테이블 + 자동완성 팝업 ──────────────────────────────────
// early chat(로그인/글로브)과 메인 chat 이 같은 목록·같은 팝업을 공유한다.
// early_ok=false 인 명령은 early chat 에선 회색으로만 보이고 실행되지 않는다.
struct ChatCmdInfo { const char* cmd; const char* desc; bool early_ok; };
static const ChatCmdInfo CHAT_CMDS[] = {
    {"/rx start",        "Start SDR capture",     false},
    {"/rx stop",         "Stop SDR capture",      false},
    {"/autoscale",       "Re-fit dB to noise floor", false},
    {"/chassis 1 reset", "Re-enumerate SDR USB",  false},
    {"/chassis 2 reset", "Reset network link",    false},
    {"/powercycle partial", "Station: restart BEWE",  false},
    {"/powercycle full", "Station: reboot machine",   false},
    {"/mission start",   "Start mission on HOST", false},
    {"/mission end",     "End mission on HOST",   false},
    {"/mission status",  "Show mission state",    false},
    {"/hist check",      "Verify retained HIST",  false},
    {"/update_tle",      "Update satellite TLEs", true },
    {"/shutdown",        "Exit BEWE",             true },
};
static const int CHAT_CMD_N = (int)(sizeof(CHAT_CMDS)/sizeof(CHAT_CMDS[0]));

// 채팅 InputText 콜백 상태.
// InputText 가 활성(편집 중)일 때는 외부에서 buf 를 직접 써도 화면에 반영되지 않는다
// (ImGui 가 내부 편집 버퍼를 별도로 들고 있기 때문). 그래서 자동완성은 반드시
// CallbackAlways 안에서 DeleteChars/InsertChars 로 적용해야 한다.
struct ChatInputCB {
    bool        cursor_end = false;  // 다음 프레임에 커서를 끝으로 (기존 '/' 입력 처리)
    const char* fill = nullptr;      // 이 문자열로 교체 (자동완성). 적용 후 nullptr 로 리셋
};
static int chat_input_callback(ImGuiInputTextCallbackData* d){
    ChatInputCB* st = (ChatInputCB*)d->UserData;
    if(st->fill){
        d->DeleteChars(0, d->BufTextLen);
        d->InsertChars(0, st->fill);
        d->CursorPos = d->SelectionStart = d->SelectionEnd = d->BufTextLen;
        st->fill = nullptr;
        st->cursor_end = false;
    } else if(st->cursor_end){
        d->CursorPos = d->BufTextLen;
        d->SelectionStart = d->SelectionEnd = d->CursorPos;
        st->cursor_end = false;
    }
    return 0;
}

// InputText 바로 위에 명령 목록을 그린다. **InputText 를 그리기 전에** 호출할 것 —
// 여기서 정한 완성 문자열이 같은 프레임의 InputText 콜백에서 적용된다.
//  buf        : 현재 입력 내용 (읽기 전용으로만 사용 — 필터링)
//  sel        : 선택 인덱스 (호출측 상태, 프레임 간 유지)
//  early_mode : early chat 이면 true (미지원 명령 회색)
//  in_pos/in_w: InputText 가 그려질 좌상단 좌표와 폭 (팝업을 그 위에 띄운다)
//  focused    : 입력칸이 포커스 상태인지 (아니면 팝업 숨김)
// 반환: 완성할 명령 문자열 (없으면 nullptr) — CHAT_CMDS 정적 문자열이라 수명 안전
static const char* draw_chat_cmd_popup(const char* buf, int& sel,
                                       bool early_mode, ImVec2 in_pos, float in_w,
                                       bool focused)
{
    if(!focused || buf[0] != '/') { sel = 0; return nullptr; }

    // prefix 필터 (대소문자 무시)
    size_t pre_n = strlen(buf);
    int match[CHAT_CMD_N]; int nm = 0;
    for(int i=0;i<CHAT_CMD_N;i++){
        if(strncasecmp(CHAT_CMDS[i].cmd, buf, pre_n) == 0) match[nm++] = i;
    }
    if(nm == 0){ sel = 0; return nullptr; }
    if(sel >= nm) sel = nm-1;
    if(sel < 0)   sel = 0;

    // 키 이동. InputText 활성 중에도 single-line 이라 위/아래는 안 쓰이므로 가로챈다.
    if(ImGui::IsKeyPressed(ImGuiKey_DownArrow, true)) sel = (sel+1) % nm;
    if(ImGui::IsKeyPressed(ImGuiKey_UpArrow,   true)) sel = (sel+nm-1) % nm;

    const char* fill = nullptr;
    if(ImGui::IsKeyPressed(ImGuiKey_Tab, false)) fill = CHAT_CMDS[match[sel]].cmd;

    // 별도 ImGui 윈도우로 그리면 채팅창이 매 프레임 SetNextWindowFocus() 로 위에 올라와
    // 반투명 배경에 덮여 흐릿해진다. 그래서 foreground draw list 에 직접 그린다 (항상 최상단).
    ImDrawList* dl = ImGui::GetForegroundDrawList();
    const float row_h = ImGui::GetTextLineHeight() + 4.f;
    const float pad   = 6.f;
    const float ph    = row_h*nm + pad*2.f;
    const ImVec2 p0(in_pos.x, in_pos.y - ph - 4.f);
    const ImVec2 p1(in_pos.x + in_w, in_pos.y - 4.f);

    dl->AddRectFilled(p0, p1, IM_COL32(22,28,42,255), 6.f);
    dl->AddRect      (p0, p1, IM_COL32(70,110,170,255), 6.f, 0, 1.5f);

    const float desc_x = p0.x + pad + in_w*0.42f;
    for(int r=0;r<nm;r++){
        const ChatCmdInfo& ci = CHAT_CMDS[match[r]];
        bool usable = !early_mode || ci.early_ok;
        float ry = p0.y + pad + row_h*r;
        if(r == sel)
            dl->AddRectFilled(ImVec2(p0.x+2.f, ry-1.f), ImVec2(p1.x-2.f, ry+row_h-1.f),
                              IM_COL32(46,96,170,255), 3.f);
        dl->AddText(ImVec2(p0.x+pad, ry+1.f),
                    usable ? IM_COL32(255,255,255,255) : IM_COL32(150,155,168,255), ci.cmd);
        dl->AddText(ImVec2(desc_x, ry+1.f),
                    usable ? IM_COL32(178,196,225,255) : IM_COL32(110,115,128,255), ci.desc);
        // 클릭으로도 완성
        if(ImGui::IsMouseHoveringRect(ImVec2(p0.x, ry), ImVec2(p1.x, ry+row_h), false)){
            sel = r;
            if(ImGui::IsMouseClicked(ImGuiMouseButton_Left)) fill = ci.cmd;
        }
    }
    return fill;
}

// S키로 STATUS 를 처음 열 때의 폭(px). 채널 행에 든 위젯 폭이 창 크기와 무관하게
// 고정이라 비율이 아니라 픽셀로 잡는다. 이후 세로 구분선을 끌면 그 값이 우선한다.
static constexpr float STATUS_DEFAULT_W_PX = 462.0f;

// Save DB / 미션 Upload 워커 스레드 수 — mission_view.cpp 도 같이 센다 (종료 시 net_cli delete 전 대기)
std::atomic<int> g_db_save_busy{0};

// ─────────────────────────────────────────────────────────────────────────────
void run_streaming_viewer(){
    // 한글 IME: GLFW 가 XIM(입력컨텍스트)을 열려면 (1) LC_CTYPE UTF-8 (2) XMODIFIERS 로
    // IM 서버 지정이 glfwInit 전에 돼 있어야 함. 데스크톱 런처 등에서 XMODIFIERS 가 상속
    // 안 되면 IME 미동작 → 없을 때만 ibus 로 지정(있으면 사용자 설정 유지). LC_NUMERIC 불변.
    setlocale(LC_CTYPE, "");
    if(!getenv("XMODIFIERS")) setenv("XMODIFIERS", "@im=ibus", 0);
    // GLFW 오류(입력컨텍스트 생성 실패 등)를 파일에 남겨 IME 문제 진단
    glfwSetErrorCallback([](int code, const char* desc){
        FILE* f=fopen("/tmp/bewe_glfw.log","a"); if(f){ fprintf(f,"GLFW %d: %s\n",code,desc); fclose(f); }
    });
    glfwInit();
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR,3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR,3);
    glfwWindowHint(GLFW_OPENGL_PROFILE,GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_SAMPLES,4);
    glfwWindowHint(GLFW_DECORATED,GLFW_TRUE);
    // 최대화 상태로 뜬다. JOIN 창도 execv 로 같은 바이너리를 다시 띄우는 것이라
    // 이 힌트 하나가 부모·자식 모두에 걸린다. 제목줄은 남으므로 창 전환은 그대로다
    // (모니터를 독점하는 진짜 풀스크린은 F11 이 따로 있다).
    glfwWindowHint(GLFW_MAXIMIZED,GLFW_TRUE);
    GLFWmonitor* primary=glfwGetPrimaryMonitor();
    const GLFWvidmode* vmode=glfwGetVideoMode(primary);
    glfwWindowHint(GLFW_RED_BITS,  vmode->redBits);
    glfwWindowHint(GLFW_GREEN_BITS,vmode->greenBits);
    glfwWindowHint(GLFW_BLUE_BITS, vmode->blueBits);
    glfwWindowHint(GLFW_REFRESH_RATE,vmode->refreshRate);
    glfwWindowHintString(GLFW_X11_CLASS_NAME,    "BEWE");  // 독/작업표시줄 .desktop 매칭용
    glfwWindowHintString(GLFW_X11_INSTANCE_NAME, "BEWE");
    GLFWwindow* win=glfwCreateWindow(1400,900,"BEWE (" BEWE_VERSION ")",nullptr,nullptr);
    // GNOME/mutter 는 GLFW_MAXIMIZED 힌트를 무시하고 요청한 크기 그대로 띄운다.
    // 창을 만든 뒤 한 번 더 요청해야 실제로 최대화된다.
    glfwMaximizeWindow(win);
    glfwMakeContextCurrent(win); glfwSwapInterval(0);
    // 창 아이콘 (원형 지구본) — assets/icon_round.png(모서리 투명)을 RGBA로 로드
    {
        std::string icp = BEWEPaths::assets_dir() + "/icon_round.png";
        int iw=0, ih=0, ich=0;
        unsigned char* ipx = stbi_load(icp.c_str(), &iw, &ih, &ich, 4);
        if(ipx){ GLFWimage gimg{iw, ih, ipx}; glfwSetWindowIcon(win, 1, &gimg); stbi_image_free(ipx); }
    }
    glewExperimental=GL_TRUE; glewInit();
    glEnable(GL_MULTISAMPLE);
    ImGui::CreateContext(); ImGui::StyleColorsDark();
    // Bits탭 전용 26px 폰트 (2x 크기, 선명한 래스터링)
    static ImFont* g_bits_font = nullptr;
    {
        ImGuiIO& fio = ImGui::GetIO();
        fio.Fonts->AddFontDefault(); // 기본 13px
        // 한글 글리프 병합: ASCII 는 기본 폰트 유지, 한글만 나눔에서 (1.92 동적 아틀라스
        // — 필요 글리프만 로드). assets 동봉본 우선, 없으면 시스템 나눔/노토 폴백.
        {
            const char* kr[] = {
                "assets/fonts/NanumBarunGothic.ttf",
                "/usr/share/fonts/truetype/nanum/NanumBarunGothic.ttf",
                "/usr/share/fonts/truetype/nanum/NanumGothic.ttf",
                "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
            };
            ImFontConfig mc; mc.MergeMode = true;
            for(const char* p : kr)
                if(access(p, R_OK)==0){ fio.Fonts->AddFontFromFileTTF(p, 15.0f, &mc); break; }
        }
        ImFontConfig cfg;
        cfg.SizePixels = 26.0f;
        g_bits_font = fio.Fonts->AddFontDefaultVector(&cfg);
    }
    ImGui_ImplGlfw_InitForOpenGL(win,true);
    ImGui_ImplOpenGL3_Init("#version 330");

    // ── Fullscreen toggle (F11) ────────────────────────────────────────────
    static bool is_fullscreen = false;
    static int saved_win_x=0, saved_win_y=0, saved_win_w=1400, saved_win_h=900;
    auto toggle_fullscreen = [&](){
        // F10: 제목줄(window decoration) 토글 — 창 크기/위치 유지 (풀스크린과 무관)
        static bool deco_on = true;
        if(ImGui::IsKeyPressed(ImGuiKey_F10,false)){
            deco_on = !deco_on;
            glfwSetWindowAttrib(win,GLFW_DECORATED, deco_on?GLFW_TRUE:GLFW_FALSE);
        }
        if(!ImGui::IsKeyPressed(ImGuiKey_F11,false)) return;
        // 창은 최대화 상태로 뜨므로, 풀스크린을 빠져나올 때 그 최대화를 되돌려 준다.
        // 좌표/크기만 복원하면 최대화 플래그가 풀려 화면 한구석의 창이 돼 버린다.
        static bool saved_maximized = false;
        if(is_fullscreen){
            glfwSetWindowMonitor(win,nullptr,saved_win_x,saved_win_y,saved_win_w,saved_win_h,0);
            glfwSetWindowAttrib(win,GLFW_DECORATED, deco_on?GLFW_TRUE:GLFW_FALSE);
            if(saved_maximized) glfwMaximizeWindow(win);
            is_fullscreen=false;
        } else {
            saved_maximized = glfwGetWindowAttrib(win,GLFW_MAXIMIZED)==GLFW_TRUE;
            glfwGetWindowPos(win,&saved_win_x,&saved_win_y);
            glfwGetWindowSize(win,&saved_win_w,&saved_win_h);
            GLFWmonitor* mon=glfwGetPrimaryMonitor();
            const GLFWvidmode* vm=glfwGetVideoMode(mon);
            glfwSetWindowMonitor(win,mon,0,0,vm->width,vm->height,vm->refreshRate);
            is_fullscreen=true;
        }
    };

    // ── Early chat state (login + globe loops 공유) ───────────────────────
    struct EarlyChatMsg { char from[32]; char msg[256]; bool is_error=false; };
    std::vector<EarlyChatMsg> early_chat_log;
    bool  early_chat_open   = false;
    bool  early_chat_scroll = false;
    char  early_chat_input[256] = {};

    // early loop 명령 플래그
    bool early_do_shutdown    = false;
    bool early_chat_focus_req  = false; // Enter > 입력칸 포커스 요청
    ChatInputCB early_chat_cb;          // 커서 끝 이동 / 자동완성 적용 상태
    bool early_chat_in_was_active = false; // 직전 프레임 입력칸 활성 (팝업 표시 판정)
    int  early_cmd_sel = 0;             // 슬래시 명령 자동완성 선택 인덱스

    auto draw_early_chat = [&](int fw, int fh){
        // RShift 토글
        ImGuiIO& eio = ImGui::GetIO();
        if(ImGui::IsKeyPressed(ImGuiKey_RightShift, false) && !eio.WantTextInput)
            early_chat_open = !early_chat_open;

        // 채팅창 열린 상태에서 Enter > 입력칸 포커스
        if(early_chat_open &&
           (ImGui::IsKeyPressed(ImGuiKey_Enter, false) ||
            ImGui::IsKeyPressed(ImGuiKey_KeypadEnter, false)) &&
           !eio.WantTextInput)
            early_chat_focus_req = true;

        // '/' 키 > 채팅창 열고 '/' 미리 입력 (빠른 명령 입력)
        if(ImGui::IsKeyPressed(ImGuiKey_Slash, false) && !eio.WantTextInput){
            if(!early_chat_open){ early_chat_open = true; }
            early_chat_input[0] = '/'; early_chat_input[1] = '\0';
            early_chat_focus_req  = true;
            early_chat_cb.cursor_end = true; // 커서를 '/' 뒤에 위치
        }

        if(!early_chat_open) return;

        const float CW=360.f, CH=320.f;
        ImGui::SetNextWindowPos(ImVec2((float)fw-CW-10.f, (float)fh-CH-10.f));
        ImGui::SetNextWindowSize(ImVec2(CW, CH));
        ImGui::SetNextWindowBgAlpha(0.92f);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 8.f);
        ImGui::PushStyleColor(ImGuiCol_WindowBg, ImVec4(0.05f,0.07f,0.12f,1.f));
        ImGui::PushStyleColor(ImGuiCol_FrameBg,  ImVec4(0.10f,0.12f,0.20f,1.f));
        ImGui::Begin("##early_chat", nullptr,
            ImGuiWindowFlags_NoTitleBar|ImGuiWindowFlags_NoResize|
            ImGuiWindowFlags_NoMove|ImGuiWindowFlags_NoScrollbar);

        ImGui::TextColored(ImVec4(0.4f,0.7f,1.f,1.f), "Chat");
        ImGui::Separator();

        float msg_h = CH - 60.f;
        ImGui::BeginChild("##early_chat_msgs", ImVec2(0, msg_h), false);
        for(auto& m : early_chat_log){
            ImVec4 col = m.is_error ? ImVec4(1.f,0.3f,0.3f,1.f) : ImVec4(0.3f,1.f,0.5f,1.f);
            ImGui::PushStyleColor(ImGuiCol_Text, col);
            ImGui::TextWrapped("[%s] %s", m.from, m.msg);
            ImGui::PopStyleColor();
        }
        if(early_chat_scroll){ ImGui::SetScrollHereY(1.f); early_chat_scroll=false; }
        ImGui::EndChild();

        ImGui::Separator();
        bool send = false;
        // 슬래시 명령 자동완성 목록 (입력칸 위). InputText 보다 먼저 그려야 같은 프레임
        // 콜백에서 완성 문자열이 적용된다. 활성 판정은 직전 프레임의 ID 로.
        ImVec2 in_pos_e = ImGui::GetCursorScreenPos();
        bool early_in_active = early_chat_in_was_active || early_chat_focus_req;
        const char* early_fill = draw_chat_cmd_popup(early_chat_input, early_cmd_sel,
                                                     /*early_mode=*/true, in_pos_e, CW-16.f,
                                                     early_in_active);
        // Tab 완성: 포커스 재설정이 buf 로부터 편집버퍼를 다시 만드므로 buf 도 갱신.
        if(early_fill){
            snprintf(early_chat_input, sizeof(early_chat_input), "%s", early_fill);
            early_chat_cb.fill = early_fill;
            early_chat_cb.cursor_end = true;
            early_chat_focus_req = true;
        }
        if(early_chat_focus_req){
            ImGui::SetKeyboardFocusHere(0);
            early_chat_focus_req = false;
        }
        ImGui::SetNextItemWidth(CW - 16.f);
        if(ImGui::InputText("##early_chat_in", early_chat_input, sizeof(early_chat_input),
                            ImGuiInputTextFlags_EnterReturnsTrue | ImGuiInputTextFlags_CallbackAlways,
                            chat_input_callback, &early_chat_cb))
            send = true;
        early_chat_in_was_active = ImGui::IsItemActive(); // 다음 프레임 팝업 표시 판정

        if(send && early_chat_input[0]){
            std::string s = early_chat_input;
            auto push = [&](const char* from, const char* msg, bool err=false){
                EarlyChatMsg m{}; m.is_error=err;
                strncpy(m.from, from, 31); strncpy(m.msg, msg, 255);
                early_chat_log.push_back(m);
                early_chat_scroll = true;
            };
            if(s[0] == '/'){
                if(s == "/shutdown"){
                    early_do_shutdown = true;
                } else if(s == "/Update TLEs" || s == "/update_tle" || s == "/UpdateTLEs"){
                    push("System", sat_view_update_tle_status().c_str(), false);
                } else if(s == "/chassis 1 reset" || s == "/chassis 2 reset"){
                    push("System", "Not available here.", true);
                } else {
                    char errmsg[280];
                    snprintf(errmsg, sizeof(errmsg), "Unknown command: %s", s.c_str());
                    push("System", errmsg, true);
                }
            } else {
                push(login_get_id()[0] ? login_get_id() : "me", s.c_str());
            }
            early_chat_input[0] = '\0';
        }

        ImGui::End();
        ImGui::PopStyleColor(2);
        ImGui::PopStyleVar();
    };

    // ── Login screen loop ─────────────────────────────────────────────────
    {
        glfwSwapInterval(1); // VSync ON - 로그인 화면은 정적, CPU 낭비 방지
        bool logged_in = false;
        while(!logged_in && !glfwWindowShouldClose(win)){
            glfwPollEvents();
            int fw,fh; glfwGetFramebufferSize(win,&fw,&fh);
            glViewport(0,0,fw,fh);
            glClearColor(0.047f,0.071f,0.137f,1.0f);
            glClear(GL_COLOR_BUFFER_BIT);
            ImGui_ImplOpenGL3_NewFrame(); ImGui_ImplGlfw_NewFrame(); ImGui::NewFrame();
            toggle_fullscreen();
            logged_in = draw_login_screen(fw,fh);
            draw_early_chat(fw, fh);
            if(early_do_shutdown){ glfwSetWindowShouldClose(win, GLFW_TRUE); }
            ImGui::Render();
            ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
            glfwSwapBuffers(win);
        }
        if(glfwWindowShouldClose(win)){
            // 로그인 전 창 닫힘: HW 미초기화 상태이므로 ImGui/GLFW만 정리
            ImGui_ImplOpenGL3_Shutdown(); ImGui_ImplGlfw_Shutdown();
            ImGui::DestroyContext(); glfwDestroyWindow(win); glfwTerminate();
            return;
        }
    }

    static std::atomic<bool> reconn_busy{false};
    static std::atomic<int>& db_save_busy = g_db_save_busy;   // Save DB 업로드 스레드 수 (종료 시 net_cli delete 전 대기)
    static std::atomic<int>  iq_writer_busy{0}; // region IQ write 스레드 수 (종료 시 v 해제 전 대기)
    // 함수 레벨 파일 목록 (스코프 공유 필요)
    // Record 탭: 세션 중 실시간 녹음 (record/iq, record/audio)
    static std::vector<std::string> rec_iq_files;
    static std::vector<std::string> rec_audio_files;
    static std::atomic<bool> g_arch_rescan{false}; // 파일 목록 강제 재스캔 플래그 (thread-safe)
    // recv 스레드가 받은 TLE 파일명 → UI 스레드가 DopplerView/sat_view 에 반영 (둘 다 UI 전용 상태)
    static std::mutex tle_arr_mtx;
    static std::vector<std::string> tle_arr_q;
    {
    FFTViewer v;
    extern FFTViewer* g_log_viewer;
    g_log_viewer = &v;
    // 설치된 모듈 초기화 (DB 로드 등) — 모듈 없으면 no-op
    for(auto& bm : bewe_modules()) if(bm.init) bm.init(v);
    // 모듈 파이프 송신 백엔드 (연결 여부는 호출 시점에 판단)
    bewe_mod_set_send_up([&v](const void* pl, uint32_t len){
        return v.net_cli ? v.net_cli->send_module_pipe(pl, len) : false; });
    // (bewe_mod_set_broadcast 는 HOST 전용 — module_registry 가 g_broadcast 를
    //  null-guard 하므로 JOIN 빌드에서는 아예 설정하지 않는다.)
    v.create_waterfall_texture();
    static char  s_connect_id[32]  = {};
    static char  s_connect_pw[64]  = {};
    static uint8_t s_connect_tier  = 1;
    // Central Server 설정 (로그인 화면에서 입력한 값으로 초기화)
    static char s_central_host[128] = {};
    // LOCAL 기지에 붙는 창은 Central 을 아예 쓰지 않는다 (주소를 비워 폴링·접속 전부 생략).
    const bool local_session = g_session_args.mode_set && g_session_args.mode == "local";
    if(s_central_host[0] == '\0' && !local_session)
        strncpy(s_central_host, login_get_server(), 127);
    static constexpr int s_central_port = CENTRAL_PORT;
    // Central Server 경유 JOIN 시 station_id 보존 (재연결용)
    static std::string s_central_join_station_id;
    char (&connect_id)[32]   = s_connect_id;
    char (&connect_pw)[64]   = s_connect_pw;
    uint8_t& connect_tier    = s_connect_tier;
    bool  mode_done = false;
    NetClient* cli = nullptr;

    // ── Globe-based station discovery ─────────────────────────────────────
    // 자식 세션(JOIN/HOST spawn)은 지구본 화면에 진입하지 않으므로 earth 텍스처
    // 로드(수 초)를 통째로 스킵 — /main 제거로 자식이 지구본에 올 경로 없음.
    GlobeRenderer globe;
    bool globe_ok = g_session_args.mode_set ? false : globe.init();
    if(globe_ok) sat_view_init();

    // Relay 클라이언트: Relay 주소가 설정돼 있으면 인터넷 스테이션 폴링
    CentralClient central_cli;
    if(s_central_host[0] != '\0'){
        // 기지 위치·구성은 거의 안 바뀐다 — 빠른 폴링에 실익이 없고, LTE 처럼
        // 지터 큰 회선에서는 응답 하나만 늦어도 마커가 사라졌다 살아나며 깜빡였다.
        // 그래서 parent globe 도 3s 로 늦추고, grace(STATION_GRACE_SEC)를 10s 로
        // 넉넉히 잡아 재연결 공백(backoff 2s + 수신 타임아웃 5s)까지 덮는다.
        central_cli.start_polling(s_central_host, s_central_port,
            [&](const std::vector<CentralClient::Station>& stations){
                std::lock_guard<std::mutex> lk(v.discovered_stations_mtx);
                double now = glfwGetTime();
                // 좌표 있는 기지는 만료없는 캐시에 머지 (JOIN 이 room 진입 후에도 활용)
                { std::lock_guard<std::mutex> ck(v.station_geo_cache_mtx);
                  for(auto& rs : stations)
                      if((rs.lat!=0.f||rs.lon!=0.f) && !rs.name.empty())
                          v.station_geo_cache[rs.name]={rs.lat,rs.lon}; }
                for(auto& rs : stations){
                    bool found = false;
                    for(auto& s : v.discovered_stations){
                        if(!s.station_id.empty() && s.station_id == rs.station_id){
                            s.name       = rs.name;
                            s.lat        = rs.lat;
                            s.lon        = rs.lon;
                            s.user_count = rs.user_count;
                            s.host_tier  = rs.host_tier ? rs.host_tier : 1;
                            s.last_seen  = now + FFTViewer::STATION_GRACE_SEC;
                            found = true; break;
                        }
                    }
                    if(!found){
                        FFTViewer::DiscoveredStation ns;
                        ns.station_id = rs.station_id;
                        ns.name       = rs.name;
                        ns.lat        = rs.lat;
                        ns.lon        = rs.lon;
                        ns.user_count = rs.user_count;
                        ns.host_tier  = rs.host_tier ? rs.host_tier : 1;
                        ns.last_seen  = now + FFTViewer::STATION_GRACE_SEC;
                        v.discovered_stations.push_back(ns);
                    }
                }
            }, g_session_args.mode_set ? 5000 : 3000);
    }

    // Pop-up state machine
    enum GlobePop { POP_NONE, POP_JOIN } pop_state = POP_NONE;
    FFTViewer::DiscoveredStation pending_join;
    bool  was_dragging = false;

    // ── Multi-window: parent-globe tracks JOIN/HOST children spawned from
    // this loop. Children themselves
    // never enter this loop (they jump to operation mode below) so this
    // stays empty in child processes. ────────────────────────────────────
    static std::vector<ChildSession> child_sessions;
    static std::string               session_toast_msg;
    static float                     session_toast_timer = 0.f;
    // LOCAL 기지: 이 GUI 가 띄운 기지 프로세스 (0 = 없음 / CLI 로 따로 띄운 기지에 붙음).
    // 기지는 SDR 초기화 뒤에야 포트를 여므로, 버튼을 누른 뒤 포트가 나올 때까지 기다린다.
    static pid_t  local_host_pid   = 0;
    static bool   local_pending    = false;
    static double local_deadline   = 0.0;
    auto local_stop_owned = [&](){
        if(local_host_pid > 0) kill(local_host_pid, SIGTERM);
        local_host_pid = 0;
        local_pending  = false;
    };

    // ── Child-process boot: skip globe / mode-selection entirely if launched
    // with --session-mode=host|join. JOIN takes the existing auto-rejoin path
    // at the bottom of this function via s_central_join_station_id. ───────
    if(g_session_args.mode_set){
        if(g_session_args.mode == "join"){
            s_central_join_station_id = g_session_args.station_id;
            pending_join.name         = g_session_args.station_name;
            pending_join.station_id   = g_session_args.station_id;
            pending_join.lat          = g_session_args.station_lat;
            pending_join.lon          = g_session_args.station_lon;
        } else if(local_session){
            pending_join.name         = "LOCAL";
            pending_join.station_id   = "LOCAL";
        }
        mode_done = true;
    }

    // 클릭 좌표 표시 상태
    bool  show_coord     = false;
    float coord_lat      = 0.f, coord_lon = 0.f;
    float coord_sx       = 0.f, coord_sy  = 0.f;
    float coord_timer    = 0.f; // 표시 유지 시간

    glfwSwapInterval(1); // VSync ON - globe loop는 무거운 연산 없음

    // ── DF demo (SPACE: on/off, 좌클릭: emitter 지정) ───────────────────
    // SPACE 로 켜고 지구본을 좌클릭하면 그 지점이 신호 방사체(emitter).
    // 모든 기지(실제+가상) 중 emitter 500km 이내 → LOB(1° RMS)+오차 일립스.
    bool        df_on       = false;   // SPACE 토글
    bool        df_emit_set = false;   // 좌클릭으로 emitter 지정됨?
    float       df_emit_lat = 0.f, df_emit_lon = 0.f;  // emitter (globe pick 컨벤션)
    double      df_t0 = 0.0;                            // emitter 설정 시각 (애니메이션 기준)
    std::vector<ImVec2> df_seq;                         // 500km 이내 기지 {lat,lon} 랜덤순서
    struct VBase { const char* name; float lat, lon; };         // 가상 기지 (UI 전용)
    const VBase VBASES[] = {
        { "Baengnyeong",   37.96f,   -124.71f   },
        { "Incheon",       37.4563f, -126.7052f },
        { "Uijeongbu",     37.7380f, -127.0337f },
        { "Sokcho",        38.2070f, -128.5918f },
        { "Daegwallyeong", 37.6878f, -128.7586f },
        // 서해 3
        { "Deokjeokdo",    37.2300f, -126.1400f },
        { "Anmyeon",       36.5200f, -126.3300f },
        { "Eocheongdo",    36.1200f, -125.9800f },
        // 동해 3
        { "Gangneung",     37.7500f, -128.9000f },
        { "Uljin",         36.9900f, -129.4000f },
        { "Ulleungdo",     37.4845f, -130.9057f },
        // 남해 / 제주
        { "Namhae",        34.4000f, -127.8000f },
        { "Jeju",          33.3800f, -126.5300f },
    };
    const int N_VBASE = (int)(sizeof(VBASES)/sizeof(VBASES[0]));
    const float EARTH_KM    = 6371.0f;
    const float D2R_ = 3.14159265f/180.f, R2D_ = 180.f/3.14159265f;
    auto ll_to_xyz = [&](float lat, float lon, float* vv){
        float la=lat*D2R_, lo=lon*D2R_;
        vv[0]=cosf(la)*cosf(lo); vv[1]=cosf(la)*sinf(lo); vv[2]=sinf(la);
    };
    auto xyz_to_ll = [&](const float* p, float& lat, float& lon){
        float l=sqrtf(p[0]*p[0]+p[1]*p[1]+p[2]*p[2]); if(l<1e-9f) l=1e-9f;
        lat=asinf(p[2]/l)*R2D_; lon=atan2f(p[1],p[0])*R2D_;
    };
    // 500km LOB: base 에서 target 방향(great circle) 고정 호길이 + 페이드 글로우.
    auto draw_lob = [&](const GlobeRenderer& g, ImDrawList* dl,
                        float lat1, float lon1, float lat2, float lon2){
        float a[3], b[3]; ll_to_xyz(lat1,lon1,a); ll_to_xyz(lat2,lon2,b);
        float dot=a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
        if(dot> 1.f) dot=1.f; if(dot<-1.f) dot=-1.f;
        if(acosf(dot)*EARTH_KM > 500.0f) return;   // base→emitter >500km: LOB 제외
        float td[3]={b[0]-dot*a[0], b[1]-dot*a[1], b[2]-dot*a[2]};  // target 방향 접선
        float tl=sqrtf(td[0]*td[0]+td[1]*td[1]+td[2]*td[2]);
        if(tl<1e-6f) return;
        td[0]/=tl; td[1]/=tl; td[2]/=tl;
        // 방위 오차 ~ N(0, 1° RMS): 좌표 시드로 결정적 생성(프레임간 안정).
        auto h32=[](float f,uint32_t s)->uint32_t{ uint32_t u; memcpy(&u,&f,4);
            u^=s; u^=u>>16; u*=0x7feb352dU; u^=u>>15; u*=0x846ca68bU; u^=u>>16; return u; };
        float u1=(h32(lat1,0x9e3779b9u)+1u)/4294967297.0f;
        float u2=(float)h32(lon1,0x85ebca6bu)/4294967296.0f;
        float erot=sqrtf(-2.0f*logf(u1))*cosf(6.2831853f*u2)*(1.0f*D2R_); // 1° RMS
        float axt[3]={a[1]*td[2]-a[2]*td[1], a[2]*td[0]-a[0]*td[2], a[0]*td[1]-a[1]*td[0]};
        float ce=cosf(erot), se=sinf(erot);                              // td 를 a축 둘레로 회전
        td[0]=td[0]*ce+axt[0]*se; td[1]=td[1]*ce+axt[1]*se; td[2]=td[2]*ce+axt[2]*se;
        const float TH_MAX = 500.0f/EARTH_KM;    // 500km 호각
        const int   N=64;
        float px=0,py=0; bool have=false;
        for(int i=0;i<=N;i++){
            float t=(float)i/(float)N, th=TH_MAX*t;
            float p[3]={a[0]*cosf(th)+td[0]*sinf(th),
                        a[1]*cosf(th)+td[1]*sinf(th),
                        a[2]*cosf(th)+td[2]*sinf(th)};
            float lat,lon; xyz_to_ll(p,lat,lon);
            float sx,sy;
            if(!g.project(lat,lon,sx,sy)){ have=false; continue; }
            if(have){
                float fade=1.0f-0.65f*t;          // base 밝고 끝 흐림
                dl->AddLine(ImVec2(px,py),ImVec2(sx,sy),
                            IM_COL32(255,210,60,(int)(55*fade)), 5.0f);  // 외곽 글로우
                dl->AddLine(ImVec2(px,py),ImVec2(sx,sy),
                            IM_COL32(255,236,150,(int)(205*fade)), 1.6f);// 코어
            }
            px=sx; py=sy; have=true;
        }
    };
    // emitter 오차 일립스 (반투명 fill + edge + 중심점).
    auto draw_err_ellipse = [&](const GlobeRenderer& g, ImDrawList* dl,
                                float lat0, float lon0,
                                float maj_km, float min_km, float orient_deg){
        float c[3]; ll_to_xyz(lat0,lon0,c);
        float la=lat0*D2R_, lo=lon0*D2R_;
        float east[3]={-sinf(lo), cosf(lo), 0.f};
        float north[3]={-sinf(la)*cosf(lo), -sinf(la)*sinf(lo), cosf(la)};
        float o=orient_deg*D2R_, co=cosf(o), so=sinf(o);
        float mj[3]={co*east[0]+so*north[0], co*east[1]+so*north[1], co*east[2]+so*north[2]};
        float mn[3]={-so*east[0]+co*north[0], -so*east[1]+co*north[1], -so*east[2]+co*north[2]};
        const int N=48;
        ImVec2 pts[N]; int nok=0;
        for(int i=0;i<N;i++){
            float t=2.0f*3.14159265f*(float)i/(float)N;
            float dm=maj_km*cosf(t)/EARTH_KM, dn=min_km*sinf(t)/EARTH_KM;
            float p[3]={c[0]+mj[0]*dm+mn[0]*dn, c[1]+mj[1]*dm+mn[1]*dn, c[2]+mj[2]*dm+mn[2]*dn};
            float lat,lon; xyz_to_ll(p,lat,lon);
            float sx,sy;
            if(!g.project(lat,lon,sx,sy)) return;   // 일부라도 horizon 뒤면 생략
            pts[i]=ImVec2(sx,sy); nok++;
        }
        if(nok<N) return;
        dl->AddConvexPolyFilled(pts, N, IM_COL32(255,205,70,30));   // 반투명 fill
        for(int i=0;i<N;i++)                                        // edge
            dl->AddLine(pts[i], pts[(i+1)%N], IM_COL32(255,232,130,150), 1.6f);
        float cx,cy;
        if(g.project(lat0,lon0,cx,cy)){
            dl->AddCircleFilled(ImVec2(cx,cy),6.0f,IM_COL32(255,210,80,45));
            dl->AddCircleFilled(ImVec2(cx,cy),2.4f,IM_COL32(255,244,180,225));
        }
    };
    // LOB LS 정보 누적 (emitter EN 평면): A=Σw·ppᵀ(공분산), b=Σw·p(p·base) (위치 fix).
    // 방위에 draw_lob 와 동일한 1° 오차 포함 → fix 가 클릭점에서 벗어나 LOB 수렴점으로.
    auto accum_fix = [&](float blat, float blon, float elat, float elon,
                         double* A, double* bvec, int& cnt){
        float b3[3], c3[3]; ll_to_xyz(blat,blon,b3); ll_to_xyz(elat,elon,c3);
        float dot=b3[0]*c3[0]+b3[1]*c3[1]+b3[2]*c3[2];
        if(dot>1.f)dot=1.f; if(dot<-1.f)dot=-1.f;
        float Rkm=acosf(dot)*EARTH_KM;
        if(Rkm>500.0f || Rkm<1.0f) return;
        float la=elat*D2R_, lo=elon*D2R_;
        float E[3]={-sinf(lo),cosf(lo),0.f};
        float Nn[3]={-sinf(la)*cosf(lo),-sinf(la)*sinf(lo),cosf(la)};
        float vx=b3[0]-c3[0], vy=b3[1]-c3[1], vz=b3[2]-c3[2];   // base 의 emitter-EN 위치(km)
        float bE=(vx*E[0]+vy*E[1]+vz*E[2])*EARTH_KM;
        float bN=(vx*Nn[0]+vy*Nn[1]+vz*Nn[2])*EARTH_KM;
        float dlen=sqrtf(bE*bE+bN*bN); if(dlen<1e-3f) return;
        float dE=-bE/dlen, dN=-bN/dlen;                        // base→emitter 방위(EN)
        auto h32=[](float f,uint32_t s)->uint32_t{ uint32_t u; memcpy(&u,&f,4);
            u^=s; u^=u>>16; u*=0x7feb352dU; u^=u>>15; u*=0x846ca68bU; u^=u>>16; return u; };
        float u1=(h32(blat,0x9e3779b9u)+1u)/4294967297.0f;
        float u2=(float)h32(blon,0x85ebca6bu)/4294967296.0f;
        float er=sqrtf(-2.0f*logf(u1))*cosf(6.2831853f*u2)*(1.0f*D2R_);  // 1° RMS
        float ce=cosf(er), se=sinf(er);
        float dEx=dE*ce-dN*se, dNx=dE*se+dN*ce;                // 오차 적용 방위
        float pE=dNx, pN=-dEx;                                 // 수직(측range)
        double s=(double)Rkm*(1.0*D2R_), w=1.0/(s*s);
        double ci=(double)pE*bE+(double)pN*bN;                 // p·base_EN
        A[0]+=w*pE*pE; A[1]+=w*pE*pN; A[2]+=w*pN*pN;
        bvec[0]+=w*pE*ci; bvec[1]+=w*pN*ci;
        cnt++;
    };

    while(!mode_done && !glfwWindowShouldClose(win)){
        glfwPollEvents();
        // Reap any child sessions that have exited (non-blocking).
        reap_finished_children(child_sessions);

        // ── LOCAL 기지 ────────────────────────────────────────────────────
        {
            bool local_open = false;
            for(const auto& cs : child_sessions) if(cs.mode == "local"){ local_open = true; break; }
            // 이 GUI 가 띄운 기지가 스스로 죽었으면 (위 reap 이 이미 거뒀다) 잊는다
            if(local_host_pid > 0 && kill(local_host_pid, 0) != 0) local_host_pid = 0;
            if(local_pending){
                LocalStation::Info li = LocalStation::query();
                if(li.running && li.port > 0){
                    local_pending = false;
                    pid_t cpid = spawn_session_child("local", "LOCAL", "LOCAL", 0.f, 0.f, li.port);
                    if(cpid > 0){
                        ChildSession cs;
                        cs.pid = cpid; cs.mode = "local";
                        cs.station_name = "LOCAL"; cs.station_id = "LOCAL";
                        child_sessions.push_back(cs);
                    } else {
                        session_toast_msg   = "spawn failed (LOCAL)";
                        session_toast_timer = 3.f;
                        local_stop_owned();
                    }
                } else if((!li.running && local_host_pid <= 0) || glfwGetTime() > local_deadline){
                    // 띄운 기지는 flock 을 쥐기 전까지 running=0 이다 — 프로세스가 살아 있는 동안은 기다린다
                    session_toast_msg   = "LOCAL start failed";
                    session_toast_timer = 3.f;
                    local_stop_owned();
                }
            } else if(local_host_pid > 0 && !local_open){
                // 창이 닫혔다 (X 버튼이든 창 자체를 닫았든) — 띄운 기지도 내린다
                local_stop_owned();
            }
        }
        int fw,fh; glfwGetFramebufferSize(win,&fw,&fh);
        glViewport(0,0,fw,fh);
        glClearColor(0.03f,0.05f,0.10f,1.0f);
        glClear(GL_COLOR_BUFFER_BIT|GL_DEPTH_BUFFER_BIT);

        // ── Render globe ──────────────────────────────────────────────────
        if(globe_ok){
            glEnable(GL_DEPTH_TEST);
            globe.set_viewport(fw,fh);
            globe.render();
            glDisable(GL_DEPTH_TEST);
        }

        ImGui_ImplOpenGL3_NewFrame(); ImGui_ImplGlfw_NewFrame(); ImGui::NewFrame();
        toggle_fullscreen();
        ImGuiIO& io = ImGui::GetIO();

        // Purge stale stations: last_seen(= 마지막 응답 + grace)이 지나면 제거.
        {
            std::lock_guard<std::mutex> lk(v.discovered_stations_mtx);
            double now2 = glfwGetTime();
            v.discovered_stations.erase(
                std::remove_if(v.discovered_stations.begin(),
                               v.discovered_stations.end(),
                               [now2](const FFTViewer::DiscoveredStation& s){
                                   return now2 > s.last_seen;
                               }),
                v.discovered_stations.end());
        }

        // ── Globe mouse interaction (only when no popup and globe init ok) ─
        if(globe_ok && pop_state == POP_NONE && !io.WantCaptureMouse){
            if(ImGui::IsMouseClicked(ImGuiMouseButton_Left)){
                globe.on_drag_begin(io.MousePos.x, io.MousePos.y);
                was_dragging = false;
            }
            if(ImGui::IsMouseDragging(ImGuiMouseButton_Left, 4.f)){
                globe.on_drag(io.MousePos.x, io.MousePos.y);
                was_dragging = true;
            }
            if(io.MouseWheel != 0.f)
                globe.on_scroll(io.MouseWheel);

            // Click (not drag) > satellite first, then pick lat/lon
            if(ImGui::IsMouseReleased(ImGuiMouseButton_Left) && !was_dragging
               && !sat_view_handle_click(globe, io.MousePos.x, io.MousePos.y)){
                float plat, plon;
                if(globe.pick(io.MousePos.x, io.MousePos.y, plat, plon)){
                    if(df_on){
                        // DF 데모: 클릭 = 신호 방사체(emitter). 500km 이내 기지를
                        // 랜덤 순서로 모아 df_t0 부터 0.3초 간격 애니메이션.
                        df_emit_lat = plat; df_emit_lon = plon; df_emit_set = true;
                        df_t0 = glfwGetTime();
                        df_seq.clear();
                        auto within500 = [&](float la2, float lo2)->bool{
                            float a3[3],c3[3]; ll_to_xyz(la2,lo2,a3); ll_to_xyz(plat,plon,c3);
                            float d=a3[0]*c3[0]+a3[1]*c3[1]+a3[2]*c3[2];
                            if(d>1.f)d=1.f; if(d<-1.f)d=-1.f;
                            return acosf(d)*EARTH_KM <= 500.0f;
                        };
                        { std::lock_guard<std::mutex> lk(v.discovered_stations_mtx);
                          for(auto& st : v.discovered_stations)
                              if(within500(st.lat, st.lon)) df_seq.push_back(ImVec2(st.lat, st.lon)); }
                        for(int i=0;i<N_VBASE;i++)
                            if(within500(VBASES[i].lat, VBASES[i].lon))
                                df_seq.push_back(ImVec2(VBASES[i].lat, VBASES[i].lon));
                        static unsigned s_rng = 2463534242u;
                        s_rng ^= (unsigned)(glfwGetTime()*1000.0);
                        for(int i=(int)df_seq.size()-1;i>0;i--){    // Fisher-Yates
                            s_rng = s_rng*1664525u + 1013904223u;
                            int j = (int)(s_rng % (unsigned)(i+1));
                            ImVec2 tmp=df_seq[i]; df_seq[i]=df_seq[j]; df_seq[j]=tmp;
                        }
                    } else {
                    // Check if a station marker was clicked (20px radius)
                    bool hit_station = false;
                    {
                        std::lock_guard<std::mutex> lk(v.discovered_stations_mtx);
                        for(auto& st : v.discovered_stations){
                            float sx, sy;
                            if(globe.project(st.lat, st.lon, sx, sy)){
                                float dx = sx - io.MousePos.x;
                                float dy = sy - io.MousePos.y;
                                if(dx*dx + dy*dy < 400.f){
                                    pending_join = st;
                                    hit_station = true;
                                    break;
                                }
                            }
                        }
                    }
                    if(hit_station){
                        if(login_get_tier() < 3) pop_state = POP_JOIN;
                    } else {
                        // 빈 곳 클릭: 좌표 표시만 (HOST 배치는 cli_host 가 맡는다)
                        show_coord  = true;
                        coord_lat   = plat;
                        coord_lon   = plon;
                        coord_sx    = io.MousePos.x;
                        coord_sy    = io.MousePos.y;
                        coord_timer = 3.f;
                    }
                    } // end df_on else
                }
            }
        }

        // ── DF demo input: SPACE 토글(+가상기지), 1/2 시나리오 선택 ────────
        if(globe_ok && !io.WantTextInput){
            if(ImGui::IsKeyPressed(ImGuiKey_Space, false)){ df_on = !df_on; if(!df_on) df_emit_set = false; }
        }

        // ── Station markers (Tier별 색) + DF LOB ───────────────────────────
        if(globe_ok){
            ImDrawList* fdl = ImGui::GetForegroundDrawList();
            bool lob_on = df_on && df_emit_set;
            // ── 기지 마커 (LOB 는 아래 애니메이션에서 별도) ──
            {
                std::lock_guard<std::mutex> lk(v.discovered_stations_mtx);
                for(auto& st : v.discovered_stations){
                    float sx, sy;
                    if(!globe.project(st.lat, st.lon, sx, sy)) continue;
                    // 원래 파란 스테이션 마커 (Outer glow / Inner fill / Core)
                    fdl->AddCircle(ImVec2(sx,sy), 14.f, IM_COL32(80,200,255,60), 32, 3.f);
                    fdl->AddCircleFilled(ImVec2(sx,sy), 8.f, IM_COL32(60,160,255,220));
                    fdl->AddCircleFilled(ImVec2(sx,sy), 4.f, IM_COL32(200,240,255,255));
                    float dx = sx - io.MousePos.x, dy = sy - io.MousePos.y;
                    if(dx*dx + dy*dy < 196.f){
                        fdl->AddText(ImVec2(sx+12,sy-8),
                                     IM_COL32(230,235,245,255), st.name.c_str());
                        char ubuf[32];
                        snprintf(ubuf, sizeof(ubuf), "Tier %d", (int)st.host_tier);
                        fdl->AddText(ImVec2(sx+12,sy+4),
                                     IM_COL32(180,200,220,200), ubuf);
                    }
                }
            }
            if(df_on){   // 가상 기지 노란 점
                for(int i=0;i<N_VBASE;i++){
                    float sx, sy;
                    if(!globe.project(VBASES[i].lat, VBASES[i].lon, sx, sy)) continue;
                    fdl->AddCircleFilled(ImVec2(sx,sy), 8.f, IM_COL32(255,225,40,45));
                    fdl->AddCircleFilled(ImVec2(sx,sy), 4.f, IM_COL32(255,230,50,235));
                }
            }
            // ── 실시간 DF: 0.3초마다 기지 하나씩 LOB, 매번 fix·일립스 갱신 ──
            if(lob_on && !df_seq.empty()){
                int reveal = (int)((glfwGetTime()-df_t0)/0.3) + 1;
                if(reveal > (int)df_seq.size()) reveal = (int)df_seq.size();
                double A[3]={0,0,0}, bvec[2]={0,0}; int cnt=0;
                for(int k=0;k<reveal;k++){
                    float blat=df_seq[k].x, blon=df_seq[k].y;
                    draw_lob(globe, fdl, blat, blon, df_emit_lat, df_emit_lon);
                    accum_fix(blat, blon, df_emit_lat, df_emit_lon, A, bvec, cnt);
                }
                if(cnt>=2){
                    double det=A[0]*A[2]-A[1]*A[1];
                    if(det>1e-9){
                        double xhE=( A[2]*bvec[0] - A[1]*bvec[1])/det;   // LS fix 오프셋(EN km)
                        double xhN=(-A[1]*bvec[0] + A[0]*bvec[1])/det;
                        float fla=df_emit_lat*D2R_, flo=df_emit_lon*D2R_;
                        float Ev[3]={-sinf(flo),cosf(flo),0.f};
                        float Nv[3]={-sinf(fla)*cosf(flo),-sinf(fla)*sinf(flo),cosf(fla)};
                        float ce3[3]; ll_to_xyz(df_emit_lat, df_emit_lon, ce3);
                        float fx[3]={ ce3[0]+(float)(xhE/EARTH_KM)*Ev[0]+(float)(xhN/EARTH_KM)*Nv[0],
                                      ce3[1]+(float)(xhE/EARTH_KM)*Ev[1]+(float)(xhN/EARTH_KM)*Nv[1],
                                      ce3[2]+(float)(xhE/EARTH_KM)*Ev[2]+(float)(xhN/EARTH_KM)*Nv[2] };
                        float fix_lat, fix_lon; xyz_to_ll(fx, fix_lat, fix_lon);
                        double Cxx=A[2]/det, Cxy=-A[1]/det, Cyy=A[0]/det;
                        double Tr=Cxx+Cyy, Rr=sqrt(((Cxx-Cyy)*0.5)*((Cxx-Cyy)*0.5)+Cxy*Cxy);
                        double l1=Tr*0.5+Rr, l2=Tr*0.5-Rr;
                        float smaj=(float)sqrt(l1>0?l1:0.0), smin=(float)sqrt(l2>0?l2:0.0);
                        float orient=(float)(atan2(Cxy, l1-Cyy)*R2D_);
                        const float VIS=14.0f;
                        draw_err_ellipse(globe, fdl, fix_lat, fix_lon, smaj*VIS, smin*VIS, orient);
                    }
                }
            }
        }

        // ── Satellite markers + selected orbit ────────────────────────────
        if(globe_ok){
            sat_view_draw(globe, io, time(nullptr));
        }

        // ── Click coordinate display ──────────────────────────────────────
        if(show_coord){
            coord_timer -= io.DeltaTime;
            if(coord_timer <= 0.f){ show_coord = false; }
            else {
                // fade out last 0.5s
                float alpha = (coord_timer < 0.5f) ? coord_timer / 0.5f : 1.f;
                ImU32 col_text = IM_COL32(220, 255, 180, (int)(220*alpha));
                ImU32 col_bg   = IM_COL32(10,  30,  10,  (int)(180*alpha));
                std::string cstr = LongWaterfall::fmt_lat_lon(coord_lat, coord_lon);
                const char* cbuf = cstr.c_str();
                ImVec2 tsz = ImGui::CalcTextSize(cbuf);
                float cx = coord_sx + 14.f;
                float cy = coord_sy - 22.f;
                // keep inside screen
                if(cx + tsz.x + 6 > fw) cx = coord_sx - tsz.x - 14.f;
                if(cy < 4.f) cy = coord_sy + 10.f;
                ImDrawList* fdl = ImGui::GetForegroundDrawList();
                fdl->AddRectFilled(ImVec2(cx-4,cy-3), ImVec2(cx+tsz.x+4,cy+tsz.y+3),
                                   col_bg, 4.f);
                fdl->AddText(ImVec2(cx, cy), col_text, cbuf);
            }
        }

        // ── Hover coordinate display (bottom-center) ─────────────────────
        // 지구본 위에 마우스 올리면 해당 lat/lon을 화면 중앙 하단에 박스로 표시.
        // 드래그(회전) 중엔 숨김 — 회전 중 빠르게 바뀌어 가독성 떨어짐.
        // 마우스가 globe 밖이거나 화면 밖일 때는 마지막 유효 좌표를 유지.
        static float last_hlat = 0.f, last_hlon = 0.f;
        static bool  has_hcoord = false;
        if(globe_ok && pop_state == POP_NONE && !io.WantCaptureMouse
           && !ImGui::IsMouseDown(ImGuiMouseButton_Left)){
            float hlat, hlon;
            if(globe.pick(io.MousePos.x, io.MousePos.y, hlat, hlon)
               && std::isfinite(hlat) && std::isfinite(hlon)){
                last_hlat = hlat; last_hlon = hlon; has_hcoord = true;
            }
        }
        if(globe_ok && has_hcoord){
            char hbuf[48];
            snprintf(hbuf, sizeof(hbuf), "%.4f°%s  %.4f°%s",
                     fabsf(last_hlat), last_hlat >= 0.f ? "N" : "S",
                     fabsf(last_hlon), last_hlon >= 0.f ? "W" : "E");
            ImVec2 tsz = ImGui::CalcTextSize(hbuf);
            const float pad = 6.f, margin = 12.f;
            float bx0 = ((float)fw - tsz.x - pad*2.f) * 0.5f;
            float by0 = (float)fh - tsz.y - pad*2.f - margin;
            ImDrawList* fdl = ImGui::GetForegroundDrawList();
            fdl->AddRectFilled(ImVec2(bx0, by0),
                               ImVec2(bx0 + tsz.x + pad*2.f, by0 + tsz.y + pad*2.f),
                               IM_COL32(10,30,40,180), 4.f);
            fdl->AddText(ImVec2(bx0 + pad, by0 + pad),
                         IM_COL32(180,220,255,230), hbuf);
        }

        // ── Title ─────────────────────────────────────────────────────────
        {
            ImDrawList* fdl = ImGui::GetForegroundDrawList();
            fdl->AddText(ImVec2(20,20), IM_COL32(100,180,255,200),
                         "BEWE Station Discovery");
        }


        // ── LOCAL 버튼: 이 PC 의 SDR 로 이 PC 전용 기지를 연다 ────────────
        {
            ImGui::SetNextWindowPos(ImVec2(20.f, 48.f));
            ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0,0));
            ImGui::Begin("##local_btn", nullptr,
                ImGuiWindowFlags_NoTitleBar|ImGuiWindowFlags_NoResize|
                ImGuiWindowFlags_NoMove|ImGuiWindowFlags_NoScrollbar|
                ImGuiWindowFlags_NoBackground|ImGuiWindowFlags_AlwaysAutoResize|
                ImGuiWindowFlags_NoNav);
            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.14f,0.30f,0.60f,1.f));
            const bool local_busy = local_pending;   // 버튼 안에서 바뀌므로 Begin/End 짝을 고정
            if(local_busy) ImGui::BeginDisabled();
            bool local_win_open = false;
            for(const auto& cs : child_sessions) if(cs.mode == "local"){ local_win_open = true; break; }
            if(ImGui::Button("LOCAL##lb", ImVec2(110,30)) && !local_win_open){
                LocalStation::Info li = LocalStation::query();
                if(!li.running){
                    std::string err;
                    pid_t hp = LocalStation::spawn(getpid(), err);
                    if(hp > 0){ local_host_pid = hp; }
                    else { session_toast_msg = err; session_toast_timer = 3.f; }
                }
                if(li.running || local_host_pid > 0){
                    local_pending  = true;
                    local_deadline = glfwGetTime() + 40.0;
                }
            }
            if(local_busy) ImGui::EndDisabled();
            ImGui::PopStyleColor();
            ImGui::End();
            ImGui::PopStyleVar();
        }

        // ── Open Sessions panel (lists JOIN/HOST children spawned from
        // this globe). Rendered only when at least one child is alive. ─
        if(!child_sessions.empty()){
            const float SW   = 200.f;
            const float row_h = 22.f;
            const float SH   = 30.f + row_h * (float)child_sessions.size();
            ImGui::SetNextWindowPos(ImVec2((float)fw - SW - 16.f,
                                            (float)fh - SH - 16.f));
            ImGui::SetNextWindowSize(ImVec2(SW, SH));
            ImGui::SetNextWindowBgAlpha(0.85f);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 6.f);
            ImGui::PushStyleColor(ImGuiCol_WindowBg, ImVec4(0.06f,0.10f,0.16f,1.f));
            ImGui::Begin("##open_sessions", nullptr,
                ImGuiWindowFlags_NoTitleBar|ImGuiWindowFlags_NoResize|
                ImGuiWindowFlags_NoMove|ImGuiWindowFlags_NoScrollbar|
                ImGuiWindowFlags_NoNav);
            {
                const char* hdr = "Active Station";
                ImVec2 hsz = ImGui::CalcTextSize(hdr);
                float avail = ImGui::GetContentRegionAvail().x;
                ImGui::SetCursorPosX(ImGui::GetCursorPosX() + (avail - hsz.x) * 0.5f);
                ImGui::TextColored(ImVec4(0.55f,0.80f,1.f,1.f), "%s", hdr);
            }
            ImGui::Separator();
            pid_t close_pid = 0;
            for(const auto& cs : child_sessions){
                ImVec4 mode_col = (cs.mode == "host")
                    ? ImVec4(0.30f,0.85f,0.40f,1.f)
                    : ImVec4(0.40f,0.70f,1.00f,1.f);
                // 한 row: [mode 좌측] [station 중앙] [X 우측]
                float cx_min = ImGui::GetWindowContentRegionMin().x;
                float cx_max = ImGui::GetWindowContentRegionMax().x;
                float row_w  = cx_max - cx_min;

                ImGui::TextColored(mode_col, "%s", cs.mode.c_str());

                ImVec2 nsz = ImGui::CalcTextSize(cs.station_name.c_str());
                ImGui::SameLine();
                ImGui::SetCursorPosX(cx_min + (row_w - nsz.x) * 0.5f);
                ImGui::TextUnformatted(cs.station_name.c_str());

                char btn_id[32];
                snprintf(btn_id, sizeof(btn_id), "X##cs%d", (int)cs.pid);
                ImVec2 bsz = ImGui::CalcTextSize("X");
                float btn_w = bsz.x + ImGui::GetStyle().FramePadding.x * 2.f;
                ImGui::SameLine();
                ImGui::SetCursorPosX(cx_max - btn_w);
                if(ImGui::SmallButton(btn_id)) close_pid = cs.pid;
            }
            if(close_pid > 0) kill(close_pid, SIGTERM);
            ImGui::End();
            ImGui::PopStyleColor();
            ImGui::PopStyleVar();
        }

        // ── Session-action toast (HOST cap rejection, spawn failure) ──
        if(session_toast_timer > 0.f){
            session_toast_timer -= io.DeltaTime;
            float a = (session_toast_timer < 0.5f) ? session_toast_timer / 0.5f : 1.f;
            if(a < 0.f) a = 0.f;
            ImVec2 tsz = ImGui::CalcTextSize(session_toast_msg.c_str());
            ImDrawList* fdl = ImGui::GetForegroundDrawList();
            float bx = ((float)fw - tsz.x) * 0.5f;
            float by = 60.f;
            fdl->AddRectFilled(ImVec2(bx-10, by-6),
                               ImVec2(bx+tsz.x+10, by+tsz.y+6),
                               IM_COL32(40,12,12,(int)(220*a)), 5.f);
            fdl->AddText(ImVec2(bx, by),
                         IM_COL32(255,200,200,(int)(255*a)),
                         session_toast_msg.c_str());
        }


        // ── JOIN confirm popup ────────────────────────────────────────────
        if(pop_state == POP_JOIN){
            // tier 접속 제한: Tier1=모두 가능, Tier2=Tier2 서버만 가능
            bool tier_ok = (login_get_tier() == 1) ||
                           (login_get_tier() == 2 && pending_join.host_tier == 2);

            const float PW=340.f, PH=150.f;
            ImGui::SetNextWindowPos(ImVec2(((float)fw-PW)*0.5f,((float)fh-PH)*0.5f));
            ImGui::SetNextWindowSize(ImVec2(PW,PH));
            ImGui::SetNextWindowBgAlpha(0.92f);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding,10.f);
            ImGui::PushStyleColor(ImGuiCol_WindowBg, ImVec4(0.06f,0.08f,0.15f,1.f));
            ImGui::Begin("##pop_join", nullptr,
                ImGuiWindowFlags_NoTitleBar|ImGuiWindowFlags_NoResize|
                ImGuiWindowFlags_NoMove|ImGuiWindowFlags_NoScrollbar);

            // Station : NAME  - 가운데 정렬
            char name_buf[80];
            snprintf(name_buf, sizeof(name_buf), "Station : %s", pending_join.name.c_str());
            float nw = ImGui::CalcTextSize(name_buf).x;
            ImGui::SetCursorPosX((PW - nw) * 0.5f);
            ImGui::TextColored(ImVec4(0.5f,0.9f,1.f,1.f), "%s", name_buf);

            // 좌표 - 약간 작은 폰트, 표준 N/S E/W 표시
            char coord_buf[64];
            snprintf(coord_buf, sizeof(coord_buf), "(%.4f%s %.4f%s)",
                     fabsf(pending_join.lat), pending_join.lat >= 0.f ? "N" : "S",
                     fabsf(pending_join.lon), pending_join.lon >= 0.f ? "W" : "E");
            ImGui::SetWindowFontScale(0.85f);
            float cw2 = ImGui::CalcTextSize(coord_buf).x;
            ImGui::SetCursorPosX((PW - cw2) * 0.5f);
            ImGui::TextDisabled("%s", coord_buf);
            ImGui::SetWindowFontScale(1.0f);

            char op_buf[48];
            snprintf(op_buf, sizeof(op_buf), "%d Operator%s connected",
                     (int)pending_join.user_count,
                     pending_join.user_count == 1 ? "" : "s");
            float ow = ImGui::CalcTextSize(op_buf).x;
            ImGui::SetCursorPosX((PW - ow) * 0.5f);
            ImGui::TextDisabled("%s", op_buf);

            char tier_buf[32];
            snprintf(tier_buf, sizeof(tier_buf), "Tier %d", (int)pending_join.host_tier);
            float tbw = ImGui::CalcTextSize(tier_buf).x;
            ImGui::SetCursorPosX((PW - tbw) * 0.5f);
            if(!tier_ok)
                ImGui::TextColored(ImVec4(1.f,0.4f,0.4f,1.f), "%s", tier_buf);
            else
                ImGui::TextColored(ImVec4(0.3f,0.9f,0.4f,1.f), "%s", tier_buf);

            ImGui::Spacing();

            // 버튼 가운데 정렬
            const float btn_join_w=90.f, btn_cancel_w=80.f, spacing=8.f;
            float btns_total = btn_join_w + spacing + btn_cancel_w;
            ImGui::SetCursorPosX((PW - btns_total) * 0.5f);

            if(!tier_ok) ImGui::BeginDisabled();
            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.14f,0.30f,0.60f,1.f));
            if(ImGui::Button("Join##jb", ImVec2(btn_join_w,28))){
                // Multi-window: spawn a child to operate this JOIN session
                // independently. The globe parent stays in this loop.
                pid_t cpid = spawn_session_child("join", pending_join.station_id,
                                                 pending_join.name,
                                                 pending_join.lat, pending_join.lon);
                if(cpid > 0){
                    ChildSession cs;
                    cs.pid          = cpid;
                    cs.mode         = "join";
                    cs.station_name = pending_join.name;
                    cs.station_id   = pending_join.station_id;
                    child_sessions.push_back(cs);
                } else {
                    session_toast_msg   = "spawn failed (JOIN)";
                    session_toast_timer = 3.f;
                }
                pop_state = POP_NONE;
            }
            ImGui::PopStyleColor();
            if(!tier_ok) ImGui::EndDisabled();

            ImGui::SameLine(0.f, spacing);
            if(ImGui::Button("Cancel##jc", ImVec2(btn_cancel_w,28))) pop_state=POP_NONE;

            ImGui::End();
            ImGui::PopStyleColor();
            ImGui::PopStyleVar();
        }

        draw_early_chat(fw, fh);
        if(early_do_shutdown){ glfwSetWindowShouldClose(win, GLFW_TRUE); }

        ImGui::Render();
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
        glfwSwapBuffers(win);
    }

    // JOIN 자식은 polling 유지 — 그래야 station_geo_cache 가 채워져 AIS/지도에 기지 마커가 뜸.
    // (자식은 globe 루프를 건너뛰므로 여기서 멈추면 LIST_RESP 받기 전 즉사 → cache=0)
    if(!(g_session_args.mode_set && g_session_args.mode == "join"))
        central_cli.stop_polling();   // (LOCAL 창은 애초에 폴링을 시작하지 않았다)
    globe.destroy();

    if(glfwWindowShouldClose(win)){
        // Parent globe is shutting down: terminate any spawned session children.
        kill_all_children(child_sessions);
        child_sessions.clear();
        local_stop_owned();     // 이 GUI 가 띄운 LOCAL 기지도 함께 내린다
        ImGui_ImplOpenGL3_Shutdown(); ImGui_ImplGlfw_Shutdown();
        ImGui::DestroyContext(); glfwDestroyWindow(win); glfwTerminate();
        return;
    }

    // JOIN 접속 실패 시 이 플래그가 서면 운용 화면 전체를 건너뛰고 곧장 teardown
    // 으로 떨어진다. GUI 는 접속(cli) 없이 운용 화면을 띄우지 않는다.
    bool join_failed = false;

    // ── JOIN: 저장된 connect 정보로 Central Relay 경유 접속 ─────────────
    if(!s_central_join_station_id.empty() && s_central_host[0] != '\0'){
        int rfd = central_cli.join_room(s_central_host, s_central_port,
                                       s_central_join_station_id);
        if(rfd >= 0){
            cli = new NetClient();
            cli->stat_room_id = s_central_join_station_id;
            bewe_mod_set_my_station(s_central_join_station_id.c_str());
            if(!cli->connect_fd(rfd, connect_id, connect_pw, connect_tier)){
                close(rfd);
                delete cli; cli = nullptr;
                join_failed = true;
            }
        } else {
            join_failed = true;
        }
    }
    // ── LOCAL: Central 없이 이 PC 의 LOCAL 기지에 루프백 TCP 로 직접 접속 ──
    if(local_session && g_session_args.local_port > 0){
        int lfd = LocalStation::connect_loopback(g_session_args.local_port);
        if(lfd >= 0){
            cli = new NetClient();
            cli->stat_room_id = "LOCAL";
            bewe_mod_set_my_station("LOCAL");
            if(!cli->connect_fd(lfd, connect_id, connect_pw, connect_tier)){
                close(lfd);
                delete cli; cli = nullptr;
            }
        }
    }
    if(!cli) join_failed = true;

    if(!join_failed){

    if(cli){
        // 하드웨어 없이 원격 수신
        v.remote_mode = true;
        v.net_cli     = cli;
        v.my_op_index = cli->my_op_index;
        strncpy(v.host_name, cli->my_name, 31);
        v.station_name = pending_join.name;
        v.station_lat  = pending_join.lat;
        v.station_lon  = pending_join.lon;
        // 워터폴 타임스탬프 초기화
        { std::lock_guard<std::mutex> wlk(v.wf_events_mtx); v.wf_events.clear(); }
        v.last_tagged_sec = -1;

        // ACARS 디코드된 메시지 → 오버레이 저장소
        cli->on_module_pipe = [&](const uint8_t* pl, uint32_t len){ bewe_mod_route(v, false, pl, len); };
        // 채널 sync 콜백 등록
        cli->on_channel_sync = [&](const PktChannelSync& sync){
            for(int i=0;i<MAX_CHANNELS;i++){
                bool was_active = v.channels[i].filter_active;
                bool now_active = (sync.ch[i].active != 0);
                auto now_mode   = (Channel::DemodMode)sync.ch[i].mode;

                // CMD_CREATE_CH 송신 후 HOST 미반영 상태의 stale sync 무시
                // (HOST가 현재 inactive라고 응답 중 — 곧 active로 바뀔 예정)
                if(v.ch_pending_create[i] && !now_active) continue;
                if(now_active) v.ch_pending_create[i] = false;

                // active->active 인데 다른 채널로 바뀐 경우 감지 (Central 데이터 큐가
                // 삭제 sync 를 버리면 삭제+재생성이 active->active 로 보인다):
                // owner 가 바뀌었거나, 내가 방금 옮긴 게 아닌데 범위가 이전과 겹치지 않음.
                bool dragging = v.channels[i].move_drag || v.channels[i].resize_drag;
                bool replaced = false;
                if(was_active && now_active && !dragging){
                    // 로컬 생성 직후엔 owner 가 비어 있다 — 첫 sync 를 교체로 보지 않는다
                    bool owner_chg = v.channels[i].owner[0] &&
                        strncmp(v.channels[i].owner, sync.ch[i].owner_name, 31) != 0;
                    float olo = std::min(v.channels[i].s, v.channels[i].e);
                    float ohi = std::max(v.channels[i].s, v.channels[i].e);
                    float nlo = std::min(sync.ch[i].s, sync.ch[i].e);
                    float nhi = std::max(sync.ch[i].s, sync.ch[i].e);
                    int64_t my_t = g_my_range_edit_ms[i].load(std::memory_order_relaxed);
                    bool my_edit = my_t > 0 && (steady_ms_now() - my_t) < 3000;
                    bool jumped = !my_edit && (nhi < olo || nlo > ohi);
                    replaced = owner_chg || jumped;
                }

                v.channels[i].filter_active = now_active;
                // 드래그 중인 채널은 s/e를 덮어쓰지 않음 (덜덜 떨림 방지)
                if(!dragging){
                    v.channels[i].s   = sync.ch[i].s;
                    v.channels[i].e   = sync.ch[i].e;
                }
                v.channels[i].mode= now_mode;
                v.channels[i].pan = sync.ch[i].pan;

                // audio_mask: 내 op_index 비트가 켜져 있으면 오디오 수신
                uint32_t srv_mask = sync.ch[i].audio_mask;
                uint32_t my_bit   = 1u << cli->my_op_index;
                uint32_t local_mask = (srv_mask & my_bit) ? 0x1u : 0x0u;
                v.channels[i].audio_mask.store(local_mask);
                v.channels[i].sq_threshold.store(sync.ch[i].sq_threshold,
                                                  std::memory_order_relaxed);
                v.channels[i].sq_sig.store(sync.ch[i].sq_sig,
                                           std::memory_order_relaxed);
                v.channels[i].sq_gate.store(sync.ch[i].sq_gate != 0,
                                            std::memory_order_relaxed);
                v.channels[i].dem_paused.store(sync.ch[i].dem_paused != 0,
                                               std::memory_order_relaxed);
                // Detect 상태 (검출·좁힘은 HOST 전담 — JOIN 은 표시용으로만 받는다)
                v.channels[i].det_on.store(sync.ch[i].det_state != 0,
                                           std::memory_order_relaxed);
                v.channels[i].det_locked.store(sync.ch[i].det_state == 2,
                                               std::memory_order_relaxed);
                strncpy(v.channels[i].owner, sync.ch[i].owner_name, 31);
                v.srv_audio_mask[i] = sync.ch[i].audio_mask; // 전체 서버 마스크 보존
                // JOIN 로컬 녹음 중이면 HOST 값으로 덮어쓰지 않음
                if(!v.channels[i].iq_rec_on.load())
                    v.channels[i].iq_rec_on.store(sync.ch[i].iq_rec_on != 0);
                if(!v.channels[i].audio_rec_on.load())
                    v.channels[i].audio_rec_on.store(sync.ch[i].audio_rec_on != 0);

                // JOIN 모드: 복조는 HOST에서 수행, 로컬 dem 불필요
                // 오디오는 AUDIO_FRAME 수신으로 net_cli->audio 링 통해 출력
                // (dem_run은 실행하지 않음)

                // ── 채널 활성화 전이 처리 ──────────────────────────────
                if(!was_active && now_active){
                    // 채널 생성: HOST의 sq_threshold를 이미 CH_SYNC로 받으므로
                    // 캘리브레이션 건너뛰기 (즉시 calibrated)
                    v.channels[i].sq_calibrated.store(true);
                    v.channels[i].sq_calib_cnt = 0;
                    v.channels[i].sq_gate_hold = 0;
                    cli->audio[i].clear();
                    if(!v.ch_created_by_me[i]){
                        // 내가 만들지 않은 채널 > 초기 M(Mute) 적용
                        v.local_ch_out[i] = 3;
                        cli->cmd_toggle_recv(i, false); // 서버에 오디오 수신 차단 요청
                    }
                    // 내가 만든 채널은 local_ch_out 기본값(1=L+R) 유지
                }
                if(was_active && !now_active){
                    v.channels[i].reset_slot();
                    cli->audio[i].clear();
                    v.ch_created_by_me[i] = false;
                    v.local_ch_out[i] = 1;
                    v.auto_df_on[i] = false; v.auto_df_last_t[i] = 0.f;
                    if(v.selected_ch==i) v.selected_ch=-1;
                }
                if(replaced){
                    // 삭제와 같은 정리 (선택·자동 DF) + 남이 새로 만든 채널과 같은 초기 상태 (Mute)
                    v.auto_df_on[i] = false; v.auto_df_last_t[i] = 0.f;
                    if(v.selected_ch==i){ v.channels[i].selected=false; v.selected_ch=-1; }
                    cli->audio[i].clear();
                    v.ch_created_by_me[i] = false;
                    v.local_ch_out[i] = 3;
                    cli->cmd_toggle_recv(i, false);
                }
            }
        };

        // Central archive 파일 목록 / 다운로드 청크 → mission_view 캐시에 반영
        cli->on_mission_file_list = [&](const PktMissionFileList& page,
                                        const std::vector<MissionFileEntry>& rows){
            MissionView::on_mission_file_list_recv(page, rows);
        };
        cli->on_mission_file_dl_data = [&](const PktMissionFileDlData& d,
                                           const uint8_t* chunk, uint32_t chunk_len){
            MissionView::on_mission_file_dl_data_recv(d, chunk, chunk_len);
        };
        // 다른 station 미션 메타 (Station 드롭다운으로 리모트 열람 시)
        cli->on_mission_sync_for = [&](const PktMissionSyncFor& p){
            MissionView::on_mission_sync_for_recv(p);
        };

        // 미션 스냅샷 수신 → JOIN 로컬 mission_* 상태 재구성
        cli->on_mission_sync = [&](const PktMissionSync& sync){
            std::lock_guard<std::mutex> lk(v.mission_mtx);
            // active 슬롯 적용
            if(sync.active_valid && sync.active.valid){
                const auto& a = sync.active;
                v.mission_state = (Mission::State)a.state;
                v.mission_year  = a.year;
                memcpy(v.mission_code,         a.code,         sizeof(v.mission_code));
                memcpy(v.mission_started_by,   a.started_by,   sizeof(v.mission_started_by));
                memcpy(v.mission_station_name, a.station_name, sizeof(v.mission_station_name));
                memcpy(v.mission_host_name,    a.host_name,    sizeof(v.mission_host_name));
                memcpy(v.mission_sdr_kind,     a.sdr_kind,     sizeof(v.mission_sdr_kind));
                memcpy(v.mission_antenna,      a.antenna,      sizeof(v.mission_antenna));
                v.mission_lat = a.lat;
                v.mission_lon = a.lon;
                v.mission_op_index  = a.op_index;
                v.mission_start_utc = (time_t)a.start_utc;
                v.mission_end_utc   = 0;
            } else {
                v.mission_state           = Mission::State::IDLE;
                v.mission_code[0]         = 0;
                v.mission_year            = 0;
                v.mission_started_by[0]   = 0;
                v.mission_station_name[0] = 0;
                v.mission_host_name[0]    = 0;
                v.mission_sdr_kind[0]     = 0;
                v.mission_antenna[0]      = 0;
                v.mission_lat = v.mission_lon = 0.f;
                v.mission_op_index  = 0;
                v.mission_start_utc = 0;
                v.mission_end_utc   = 0;
            }
            // history 재구성
            v.mission_history.clear();
            int hn = std::min<int>(sync.history_count, MAX_MISSION_HISTORY_PER_PKT);
            for(int i = 0; i < hn; ++i){
                const auto& e = sync.entries[i];
                if(!e.valid) continue;
                FFTViewer::MissionEntry me{};
                me.year      = e.year;
                memcpy(me.code,         e.code,         sizeof(me.code));
                memcpy(me.started_by,   e.started_by,   sizeof(me.started_by));
                memcpy(me.station_name, e.station_name, sizeof(me.station_name));
                memcpy(me.host_name,    e.host_name,    sizeof(me.host_name));
                memcpy(me.sdr_kind,     e.sdr_kind,     sizeof(me.sdr_kind));
                memcpy(me.antenna,      e.antenna,      sizeof(me.antenna));
                me.lat       = e.lat;
                me.lon       = e.lon;
                me.op_index  = e.op_index;
                me.rollover  = e.rollover;
                me.start_utc = (time_t)e.start_utc;
                me.end_utc   = (time_t)e.end_utc;
                v.mission_history.push_back(me);
            }
        };

        // Band plan 수신 → v.band_segments 재구성 (Central 공유)
        cli->on_band_plan = [&](const PktBandPlan& bp){
            std::lock_guard<std::mutex> lk(v.band_mtx);
            v.band_segments.clear();
            int n = std::min<int>((int)bp.count, MAX_BAND_SEGMENTS);
            for(int i=0; i<n; i++){
                const auto& be = bp.entries[i];
                if(!be.valid) continue;
                FFTViewer::BandSegment s;
                s.freq_lo_mhz = be.freq_lo_mhz;
                s.freq_hi_mhz = be.freq_hi_mhz;
                s.category    = be.category;
                strncpy(s.label,       be.label,       sizeof(s.label)-1);
                strncpy(s.description, be.description, sizeof(s.description)-1);
                v.band_segments.push_back(s);
            }
            g_band_ui_gen.fetch_add(1, std::memory_order_release);
        };
        // Band categories: host pushes the full list. Mirror into HostBandCategories::g_cats
        // so any code (rendering, modal) can read by id without a separate JOIN-side store.
        cli->on_band_cat = [](const PktBandCatSync& cs){
            {
                std::lock_guard<std::mutex> lk(HostBandCategories::g_mtx);
                HostBandCategories::g_cats.clear();
                int n = std::min<int>((int)cs.count, MAX_BAND_CATEGORIES);
                for(int i=0;i<n;i++){
                    const auto& c = cs.entries[i];
                    if(!c.valid) continue;
                    HostBandCategories::g_cats.push_back(c);
                }
            }
            g_band_ui_gen.fetch_add(1, std::memory_order_release);
        };
        // 콜백 등록 전에 도착한 BAND_*_SYNC 패킷 flush
        // (connect_fd 직후 host가 cached pkt를 push하는데 콜백 등록은 그보다 늦어 race 발생)
        cli->flush_pending_band_cat();
        cli->flush_pending_band_plan();
        cli->send_mission_list_req(); // 접속 직후 HOST에 mission_sync 재요청

        // WF 이벤트 수신 콜백 (IQ Start/Stop 표시)
        cli->on_wf_event = [&](const PktWfEvent& ev){
            FFTViewer::WfEvent wev{};
            wev.fft_idx  = v.current_fft_idx - (int)ev.fft_idx_offset;
            wev.wall_time= (time_t)ev.wall_time;
            wev.type     = (int)ev.type;
            strncpy(wev.label, ev.label, 31);
            std::lock_guard<std::mutex> lk(v.wf_events_mtx);
            v.wf_events.push_back(wev);
            int cutoff=v.current_fft_idx-MAX_FFTS_MEMORY;
            v.wf_events.erase(std::remove_if(v.wf_events.begin(),v.wf_events.end(),
                [&](const FFTViewer::WfEvent& e){ return e.fft_idx<cutoff; }),v.wf_events.end());
        };

        // 파일 수신 메타/진행/완료 콜백
        cli->on_file_meta = [&](const std::string& name, uint64_t total){
            {
                std::lock_guard<std::mutex> lk(v.file_xfer_mtx);
                bool found=false;
                for(auto& x : v.file_xfers){
                    if(!x.finished && x.total_bytes==0){
                        x.filename=name; x.total_bytes=total;
                        x.dir=FFTViewer::FileXfer::DIR_DOWNLOAD;
                        found=true; break;
                    }
                }
                if(!found){
                    FFTViewer::FileXfer xf{}; xf.filename=name; xf.total_bytes=total;
                    xf.dir=FFTViewer::FileXfer::DIR_DOWNLOAD;
                    v.file_xfers.push_back(xf);
                }
            }
            // JOIN: REQ_CONFIRMED region IQ > REQ_TRANSFERRING
            {
                std::lock_guard<std::mutex> lk(v.rec_entries_mtx);
                for(auto& e : v.rec_entries)
                    if(e.is_region && e.req_state==FFTViewer::RecEntry::REQ_CONFIRMED){
                        e.req_state=FFTViewer::RecEntry::REQ_TRANSFERRING;
                        e.filename=name; e.xfer_total=total; e.xfer_done=0;
                        break;
                    }
            }
        };
        cli->on_file_progress = [&](const std::string& name, uint64_t done, uint64_t total){
            {
                std::lock_guard<std::mutex> lk(v.file_xfer_mtx);
                for(auto& x : v.file_xfers)
                    if(x.filename==name && !x.finished){ x.done_bytes=done; x.total_bytes=total; break; }
            }
            {
                std::lock_guard<std::mutex> lk(v.rec_entries_mtx);
                for(auto& e : v.rec_entries)
                    if(e.is_region && !e.finished && e.req_state==FFTViewer::RecEntry::REQ_TRANSFERRING && e.filename==name){
                        e.xfer_done=done; break;
                    }
            }
        };
        // DB 업로드 진행률: 8907 근처 detached 스레드의 cmd_db_save에서 fire됨.
        // file_xfers의 기존 엔트리(있으면) 갱신, 없으면 새로 추가.
        cli->on_db_upload_progress = [&](const std::string& name, uint64_t done, uint64_t total){
            std::lock_guard<std::mutex> lk(v.file_xfer_mtx);
            bool found=false;
            for(auto& x : v.file_xfers)
                if(x.filename==name && !x.finished){
                    x.done_bytes=done; x.total_bytes=total;
                    x.dir=FFTViewer::FileXfer::DIR_UPLOAD;
                    found=true; break;
                }
            if(!found){
                FFTViewer::FileXfer xf{};
                xf.filename=name; xf.done_bytes=done; xf.total_bytes=total;
                xf.dir=FFTViewer::FileXfer::DIR_UPLOAD;
                v.file_xfers.push_back(xf);
            }
        };
        cli->on_db_upload_done = [&](const std::string& name){
            std::lock_guard<std::mutex> lk(v.file_xfer_mtx);
            for(auto& x : v.file_xfers)
                if(x.filename==name && !x.finished){
                    x.finished=true; x.done_bytes=x.total_bytes; break;
                }
        };
        cli->on_file_done = [&](const std::string& path, const std::string& name){
            {
                std::lock_guard<std::mutex> lk(v.file_xfer_mtx);
                bool found=false;
                for(auto& x : v.file_xfers){
                    if(x.filename==name && !x.finished){
                        x.finished=true; x.local_path=path; found=true; break;
                    }
                }
                if(!found){
                    FFTViewer::FileXfer xf{}; xf.filename=name; xf.finished=true;
                    xf.local_path=path;
                    xf.dir=FFTViewer::FileXfer::DIR_DOWNLOAD;
                    v.file_xfers.push_back(xf);
                }
            }
            // JOIN: REQ_TRANSFERRING > done (영역 IQ 요청 결과)
            bool is_region_iq = false;
            double  rgn_cf_mhz = 0, rgn_bw_khz = 0, rgn_dur_sec = 0;
            time_t  rgn_start_wt = 0;
            uint32_t rgn_sr = 0;
            {
                std::lock_guard<std::mutex> lk(v.rec_entries_mtx);
                for(auto& e : v.rec_entries)
                    if(e.is_region && !e.finished && e.req_state==FFTViewer::RecEntry::REQ_TRANSFERRING && e.filename==name){
                        e.req_state=FFTViewer::RecEntry::REQ_NONE;
                        e.finished=true; e.path=path;
                        // .info 생성용 메타 캡처
                        rgn_cf_mhz   = (double)(e.req_freq_lo + e.req_freq_hi) * 0.5;
                        rgn_bw_khz   = (double)(e.req_freq_hi - e.req_freq_lo) * 1000.0;
                        rgn_dur_sec  = (double)(e.req_time_end - e.req_time_start);
                        if(rgn_dur_sec < 0) rgn_dur_sec = 0;
                        rgn_start_wt = (time_t)e.req_time_start;
                        rgn_sr       = e.req_sr;
                        is_region_iq = true; break;
                    }
            }
            // 영역 IQ 요청 결과 > record/iq에 저장됨, .info 생성 + 목록 재스캔
            if(is_region_iq){
                // 길이 = 실제 데이터 (ci16 IQ 4B/샘플). req_time_* 는 HOST wall_time(초) 라 ±1 s 잘린다.
                struct stat rst{};
                if(rgn_sr > 0 && stat(path.c_str(), &rst) == 0 && rst.st_size > 0)
                    rgn_dur_sec = (double)rst.st_size / 4.0 / (double)rgn_sr;
                // .info 자동 생성 (HOST가 region_save에서 만드는 것과 동일 정책)
                write_default_info_file(path, "Region IQ",
                    rgn_cf_mhz, rgn_bw_khz, rgn_dur_sec, "",
                    login_get_id(), v.station_name.c_str(),
                    rgn_start_wt, rgn_sr);
                // recv 스레드 → 목록 직접 수정 대신 UI 스레드 재스캔에 일임
                g_arch_rescan.store(true);
            }
        };

        // JOIN: 호스트가 실패한 경우 > REQ_CONFIRMED 항목을 REQ_DENIED로
        cli->on_region_response = [&](bool allowed){
            if(!allowed){
                std::lock_guard<std::mutex> lk(v.rec_entries_mtx);
                for(auto& e : v.rec_entries)
                    if(e.is_region && e.req_state==FFTViewer::RecEntry::REQ_CONFIRMED){
                        e.req_state=FFTViewer::RecEntry::REQ_DENIED;
                        e.req_deny_timer=5.f; break;
                    }
            }
        };

        // JOIN: IQ 전송 진행상황 수신 (phase: 0=REC, 1=Transferring, 2=Done)
        cli->on_iq_progress = [&](const PktIqProgress& p){
            std::string fn(p.filename, strnlen(p.filename, 128));
            std::lock_guard<std::mutex> lk(v.rec_entries_mtx);
            for(auto& e : v.rec_entries){
                if(!e.is_region) continue;
                if(e.filename != fn && p.phase == 0) {
                    // phase=0(REC): 파일명으로 새로 매칭
                    if(e.req_state == FFTViewer::RecEntry::REQ_CONFIRMED && e.filename.empty())
                        e.filename = fn;
                }
                if(e.finished) continue; // 이미 완료된 엔트리는 건너뛰기 (같은 파일명 재요청 대비)
                if(e.filename == fn || (p.phase == 0 && e.req_state == FFTViewer::RecEntry::REQ_CONFIRMED)){
                    if(p.phase == 0){
                        // [REC] Recording...
                        e.filename = fn;
                        e.req_state = FFTViewer::RecEntry::REQ_CONFIRMED;
                    } else if(p.phase == 1){
                        // [Transferring]
                        e.req_state = FFTViewer::RecEntry::REQ_TRANSFERRING;
                        e.xfer_done = p.done; e.xfer_total = p.total;
                    } else if(p.phase == 2){
                        // [Done]
                        e.xfer_done = p.total; e.xfer_total = p.total;
                        e.finished = true;
                        e.req_state = FFTViewer::RecEntry::REQ_NONE;
                    }
                    break;
                }
            }
        };

        // JOIN: IQ_CHUNK 스트림 수신 (중앙 MUX 경유, WAN 호환)
        // recv 스레드 블로킹 방지: DATA 청크를 메모리 큐에 적재, 별도 write 스레드가 파일 기록
        struct IqWriteCtx {
            std::string     save_path;
            std::string     fn;
            uint64_t        filesize = 0;
            uint32_t        sr = 0;          // .sigmf-meta 작성용 (START 패킷 동봉)
            std::deque<std::vector<uint8_t>> write_queue;
            std::mutex      mtx;
            std::condition_variable cv;
            std::thread     thr;
            std::atomic<bool> done_flag{false};
            std::atomic<bool> failed{false};   // fopen 실패 → DATA 청크 버림
            uint64_t        xfer_done = 0;
        };
        static std::unordered_map<uint32_t, std::shared_ptr<IqWriteCtx>> s_iq_ctx;
        cli->on_iq_chunk = [&](uint32_t req_id, uint32_t seq,
                               const char* filename, uint64_t filesize, uint32_t sample_rate,
                               const uint8_t* data, uint32_t data_len){
            std::string fn(filename && filename[0] ? filename : "");

            if(seq == 0){
                // Selection IQ stream → mission archive 레이아웃과 동일하게 저장
                // (downloads/<station>/<year>/<code>/iq/) — 미션창 LOCAL IQ 탭 스캔 경로와 매칭.
                // mission 활성 아니면 flat downloads_dir 로 폴백.
                std::string save_dir;
                int my = 0; char mc[16] = {}; std::string st;
                {
                    std::lock_guard<std::mutex> lk(v.mission_mtx);
                    if(v.mission_state == Mission::State::ACTIVE && v.mission_code[0]){
                        my = v.mission_year;
                        strncpy(mc, v.mission_code, sizeof(mc)-1);
                    }
                }
                st = v.station_name;
                mkdir(BEWEPaths::data_dir().c_str(), 0755);
                mkdir(BEWEPaths::downloads_dir().c_str(), 0755);
                if(my > 0 && mc[0] && !st.empty()){
                    save_dir = BEWEPaths::downloads_mission_dir(st, my, mc, "iq");
                    // mkdir -p the path chain
                    std::string p = BEWEPaths::downloads_dir() + "/" + st;
                    mkdir(p.c_str(), 0755);
                    char ybuf[16]; snprintf(ybuf, sizeof(ybuf), "/%04d", my);
                    p += ybuf;                  mkdir(p.c_str(), 0755);
                    p += "/"; p += mc;          mkdir(p.c_str(), 0755);
                    p += "/iq";                 mkdir(p.c_str(), 0755);
                } else {
                    // 노미션: 비-미션 로컬 폴더(record/iq)에 저장 → 미션창 LOCAL 탭 IQ 에 표시.
                    save_dir = BEWEPaths::record_iq_dir();
                    mkdir(BEWEPaths::record_dir().c_str(), 0755);
                    mkdir(save_dir.c_str(), 0755);
                }
                std::string save_path = save_dir + "/" + fn;

                // START: write 스레드 생성, rec_entries 업데이트
                bewe_log_push(2,"[JOIN] IQ_CHUNK START: req_id=%u file='%s' size=%.1fMB\n",
                       req_id, fn.c_str(), filesize/1048576.0);
                auto ctx = std::make_shared<IqWriteCtx>();
                ctx->save_path = save_path;
                ctx->fn = fn;
                ctx->filesize = filesize;
                ctx->sr = sample_rate;
                s_iq_ctx[req_id] = ctx;
                // write 스레드 시작
                iq_writer_busy.fetch_add(1);
                ctx->thr = std::thread([ctx, req_id, fn, save_path, filesize, &v, &rec_iq_files](){
                    // 모든 return 경로에서 카운트 해제 (v 를 마지막으로 쓴 뒤)
                    struct BusyDec { ~BusyDec(){ iq_writer_busy.fetch_sub(1); } } busy_dec;
                    FILE* fp = fopen(save_path.c_str(), "wb");
                    if(!fp){
                        bewe_log_push(0,"[JOIN] IQ write thread: fopen failed '%s' errno=%d\n",
                               save_path.c_str(), errno);
                        ctx->failed.store(true);
                        { std::lock_guard<std::mutex> lk(ctx->mtx); ctx->write_queue.clear(); }
                        std::lock_guard<std::mutex> lk(v.rec_entries_mtx);
                        for(auto& e : v.rec_entries)
                            if(e.is_region && !e.finished && e.filename == fn){
                                e.req_state = FFTViewer::RecEntry::REQ_DENIED;
                                e.req_deny_timer = 5.f; break;
                            }
                        return;
                    }
                    uint64_t written = 0;
                    while(true){
                        std::vector<uint8_t> chunk;
                        {
                            std::unique_lock<std::mutex> lk(ctx->mtx);
                            ctx->cv.wait(lk, [&ctx]{ return !ctx->write_queue.empty() || ctx->done_flag.load(); });
                            if(ctx->write_queue.empty() && ctx->done_flag.load()) break;
                            if(!ctx->write_queue.empty()){
                                chunk = std::move(ctx->write_queue.front());
                                ctx->write_queue.pop_front();
                            }
                        }
                        if(!chunk.empty()){
                            fwrite(chunk.data(), 1, chunk.size(), fp);
                            written += chunk.size();
                            ctx->xfer_done = written;
                            // 진행률 업데이트
                            std::lock_guard<std::mutex> lk(v.rec_entries_mtx);
                            for(auto& e : v.rec_entries)
                                if(e.is_region && !e.finished && e.filename == fn){ e.xfer_done = written; break; }
                        }
                    }
                    // 남은 청크 모두 처리
                    {
                        std::lock_guard<std::mutex> lk(ctx->mtx);
                        while(!ctx->write_queue.empty()){
                            auto& c2 = ctx->write_queue.front();
                            fwrite(c2.data(), 1, c2.size(), fp);
                            written += c2.size();
                            ctx->write_queue.pop_front();
                        }
                    }
                    fflush(fp);
                    fclose(fp);
                    bewe_log_push(0,"[JOIN] IQ write done: %s (%.1fMB written)\n", fn.c_str(), written/1048576.0);
                    // 빈 파일 또는 연결 끊김으로 중단된 전송이면 디스크에서 삭제하고 [Done] 표시 안 함
                    if(written == 0 || ctx->failed.load()){
                        remove(save_path.c_str());
                        remove(SigMF::sidecar_path(save_path).c_str());
                        bewe_log_push(0,"[JOIN] IQ write: EMPTY file removed '%s'\n", save_path.c_str());
                        std::lock_guard<std::mutex> lk(v.rec_entries_mtx);
                        v.rec_entries.erase(
                            std::remove_if(v.rec_entries.begin(), v.rec_entries.end(),
                                [&fn](const FFTViewer::RecEntry& e){
                                    return e.is_region && e.filename == fn;
                                }),
                            v.rec_entries.end());
                        return;
                    }
                    // rec_entries: finished 마크 + .info 메타 캡처
                    double  rgn_cf_mhz = 0, rgn_bw_khz = 0, rgn_dur_sec = 0;
                    time_t  rgn_start_wt = 0;
                    bool    have_meta = false;
                    {
                        std::lock_guard<std::mutex> lk(v.rec_entries_mtx);
                        for(auto& e : v.rec_entries){
                            if(e.is_region && !e.finished && e.filename == fn){
                                e.finished = true;
                                e.req_state = FFTViewer::RecEntry::REQ_NONE;
                                if(e.xfer_total == 0) e.xfer_total = written;
                                e.xfer_done = written;
                                e.path = save_path;
                                rgn_cf_mhz   = (double)(e.req_freq_lo + e.req_freq_hi) * 0.5;
                                rgn_bw_khz   = (double)(e.req_freq_hi - e.req_freq_lo) * 1000.0;
                                rgn_dur_sec  = (double)(e.req_time_end - e.req_time_start);
                                if(rgn_dur_sec < 0) rgn_dur_sec = 0;
                                rgn_start_wt = (time_t)e.req_time_start;
                                have_meta    = (e.req_freq_hi > e.req_freq_lo);
                                break;
                            }
                        }
                    }
                    // 메타 자동 생성 (HOST region_save와 동일 정책; sr은 START 패킷에서)
                    if(have_meta){
                        write_default_info_file(save_path, "Region IQ",
                            rgn_cf_mhz, rgn_bw_khz, rgn_dur_sec, "",
                            login_get_id(), v.station_name.c_str(),
                            rgn_start_wt, ctx->sr);
                    }
                    // Archive 강제 재스캔 → 다음 프레임에 디스크 기준으로 rec_iq_files 재구성
                    // (수동 push_back 대신 scan_dir에 일임하여 경쟁 조건 회피)
                    g_arch_rescan.store(true);
                });
                ctx->thr.detach();
                // rec_entries 업데이트
                std::lock_guard<std::mutex> lk(v.rec_entries_mtx);
                bool found = false;
                for(auto& e : v.rec_entries){
                    if(!e.is_region) continue;
                    if(e.req_state == FFTViewer::RecEntry::REQ_CONFIRMED ||
                       e.req_state == FFTViewer::RecEntry::REQ_TRANSFERRING){
                        e.filename = fn;
                        e.req_state = FFTViewer::RecEntry::REQ_TRANSFERRING;
                        e.xfer_total = filesize; e.xfer_done = 0;
                        e.path = save_path;
                        e.req_sr = sample_rate;
                        found = true; break;
                    }
                }
                if(!found){
                    FFTViewer::RecEntry e{};
                    e.filename = fn; e.is_region = true;
                    e.req_state = FFTViewer::RecEntry::REQ_TRANSFERRING;
                    e.xfer_total = filesize; e.xfer_done = 0;
                    e.t_start = std::chrono::steady_clock::now();
                    e.path = save_path;
                    e.req_sr = sample_rate;
                    v.rec_entries.push_back(e);
                }
                // write 스레드의 fopen 실패가 위 갱신보다 먼저 끝났으면 여기서 표시
                if(ctx->failed.load()){
                    for(auto& e : v.rec_entries)
                        if(e.is_region && !e.finished && e.filename == fn){
                            e.req_state = FFTViewer::RecEntry::REQ_DENIED;
                            e.req_deny_timer = 5.f; break;
                        }
                }
            } else if(seq == 0xFFFFFFFFu){
                // END: write 스레드에 종료 신호
                bewe_log_push(2,"[JOIN] IQ_CHUNK END: req_id=%u file='%s'\n", req_id, fn.c_str());
                auto it = s_iq_ctx.find(req_id);
                if(it != s_iq_ctx.end()){
                    {
                        std::lock_guard<std::mutex> lk(it->second->mtx);
                        it->second->done_flag.store(true);
                    }
                    it->second->cv.notify_all();
                    s_iq_ctx.erase(it);
                }
            } else {
                // DATA: write 큐에 push (recv 스레드 비블로킹)
                auto it = s_iq_ctx.find(req_id);
                if(it != s_iq_ctx.end() && it->second->failed.load()){
                    // fopen 실패한 전송 — 메모리에 쌓지 않고 버린다
                } else if(it != s_iq_ctx.end() && data && data_len > 0){
                    std::vector<uint8_t> chunk(data, data + data_len);
                    {
                        std::lock_guard<std::mutex> lk(it->second->mtx);
                        it->second->write_queue.push_back(std::move(chunk));
                    }
                    it->second->cv.notify_one();
                } else if(it == s_iq_ctx.end()){
                    bewe_log_push(2,"[JOIN] IQ_CHUNK DATA seq=%u: no ctx for req_id=%u\n", seq, req_id);
                }
            }
        };

        // JOIN: HOST Public 파일 목록 수신 (filename, size_bytes, uploader)

        // DB 목록 수신 (Central server)
        cli->on_db_list = [](const std::vector<DbFileEntry>& entries){
            std::lock_guard<std::mutex> lk(g_db_list_mtx);
            g_db_list = entries;
        };

        // DB 파일명 → subdir 분류 (.bewehist→hist, _DE_→audio, else→iq).
        auto db_classify = [](const char* fn) -> const char* {
            if(!fn || !fn[0]) return "iq";
            size_t n = strlen(fn);
            if(n >= 9 && strcmp(fn + n - 9, ".bewehist") == 0) return "hist";
            if(strstr(fn, "_DE_")) return "audio";
            // 궤도원소 스냅샷 — Central 의 db_subdir_for() 와 같은 규약.
            if((strncmp(fn, "leo_", 4) == 0 || strncmp(fn, "all_", 4) == 0)
               && n > 4 && strcmp(fn + n - 4, ".txt") == 0) return "tle";
            return "iq";
        };
        // leo_*.txt 는 downloads/db 가 아니라 도플러 매칭이 읽는 자리로 바로 내린다.
        auto db_dest_dir = [](const char* fn, const char* sub) -> std::string {
            if(strcmp(sub, "tle") == 0){
                std::string d = BEWEPaths::assets_dir() + "/tle/archive";
                mkdir((BEWEPaths::assets_dir() + "/tle").c_str(), 0755);
                mkdir(d.c_str(), 0755);
                return d;
            }
            (void)fn;
            return BEWEPaths::db_downloads_sub(sub);
        };

        // DB 다운로드 .info 수신 (Central → JOIN) — .wav 보다 먼저 도착
        cli->on_db_download_info = [db_classify](const PktDbDownloadInfo* di){
            if(!di) return;
            char fn[129]={}; strncpy(fn, di->filename, 128);
            const char* sub = db_classify(fn);
            std::string dir = BEWEPaths::db_downloads_sub(sub);
            mkdir(dir.c_str(), 0755);
            std::string ipath = SigMF::sidecar_path(dir + "/" + fn);
            FILE* fi = fopen(ipath.c_str(), "w");
            if(fi){
                size_t n = strnlen(di->info_data, sizeof(di->info_data));
                if(n > 0) fwrite(di->info_data, 1, n, fi);
                fclose(fi);
                bewe_log_push(2,"[DB] Download meta saved: %s\n", ipath.c_str());
            }
        };

        // DB 다운로드 데이터 수신 → downloads/db/<sub>/ 에 저장 (파일별 독립 핸들 — 동시 다운로드 지원)
        struct ActiveDl { FILE* fp=nullptr; std::string path; uint64_t recv=0; };
        static std::map<std::string, ActiveDl> db_dl_active;
        // 도플러 패널이 Central 에 원소를 요청할 수 있게 배선. doppler 모듈은 net 을
        // 모르므로 여기서 클로저로 물려 준다.
        // 궤도원소 요청 배선 — 도플러와 지구본이 같은 통로를 쓴다.
        TleCache::set_requester([cli](const std::string& fn)->bool{
            if(!cli) return false;
            bewe_log_push(2,"[TLE] request %s from Central\n", fn.c_str());
            return cli->cmd_db_download(fn.c_str(), cli->my_name);
        });
        DopplerView::set_tle_requester([](const std::string& fn)->bool{
            return TleCache::request(fn);
        });
        // 로그인 성공 직후: 로컬 궤도원소가 하루 넘게 낡았으면 Central 것을 자동으로 당겨 온다.
        TleCache::sync_if_stale();
        cli->on_db_download_data = [&,db_classify,db_dest_dir](const PktDbDownloadData* d, const uint8_t* data, uint32_t data_len){
            std::string key(d->filename);
            if(d->is_first){
                const char* sub = db_classify(d->filename);
                std::string dir = db_dest_dir(d->filename, sub);
                mkdir(dir.c_str(), 0755);
                ActiveDl dl;
                dl.path = dir + "/" + key;
                if(db_dl_active.count(key) && db_dl_active[key].fp) fclose(db_dl_active[key].fp);
                dl.fp = fopen(dl.path.c_str(), "wb");
                dl.recv = 0;
                if(!dl.fp){
                    db_dl_active.erase(key);
                    bewe_log_push(0,"[DB] Download failed: cannot open %s (errno=%d)\n", dl.path.c_str(), errno);
                    return;
                }
                db_dl_active[key] = dl;
                bewe_log_push(2,"[DB] Download start: %s (%.1fMB)\n", d->filename, d->total_bytes/1048576.0);
                // 진행률 표시용 file_xfers 등록
                std::lock_guard<std::mutex> lk(v.file_xfer_mtx);
                FFTViewer::FileXfer xf{};
                xf.filename = key;
                xf.total_bytes = d->total_bytes;
                xf.done_bytes = 0;
                xf.dir = FFTViewer::FileXfer::DIR_DOWNLOAD;
                v.file_xfers.push_back(xf);
            }
            auto it = db_dl_active.find(key);
            if(it != db_dl_active.end() && it->second.fp && data_len > 0){
                fwrite(data, 1, data_len, it->second.fp);
                it->second.recv += data_len;
                // 진행률 갱신
                std::lock_guard<std::mutex> lk(v.file_xfer_mtx);
                for(auto& x : v.file_xfers)
                    if(x.filename == key && !x.finished){
                        x.done_bytes = it->second.recv;
                        if(x.total_bytes == 0) x.total_bytes = d->total_bytes;
                        break;
                    }
            }
            if(d->is_last && it != db_dl_active.end() && it->second.fp){
                fclose(it->second.fp);
                std::string done_path = it->second.path;
                db_dl_active.erase(it);
                bewe_log_push(2,"[DB] Download done: %s\n", done_path.c_str());
                { std::lock_guard<std::mutex> tlk(tle_arr_mtx); tle_arr_q.emplace_back(d->filename); }
                if(strncmp(d->filename, "all_", 4) == 0 || strncmp(d->filename, "leo_", 4) == 0)
                    TleCache::note_arrived(d->filename);
                // 완료 표시
                {
                    std::lock_guard<std::mutex> lk(v.file_xfer_mtx);
                    for(auto& x : v.file_xfers)
                        if(x.filename == key && !x.finished){
                            x.finished = true;
                            x.local_path = done_path;
                            x.done_bytes = x.total_bytes;
                            break;
                        }
                }
                // 목록은 UI 스레드 재스캔이 재구성 (recv 스레드에서 직접 수정 금지)
                // 캐시 무효화: 다운로드 진행중 stat()으로 캐싱된 작은 size 폐기
                g_arch_rescan.store(true);
            }
        };

        // 연결 끊김 (recv 스레드에서 1회): 진행 중이던 region IQ / DB 다운로드를 실패로 정리.
        // s_iq_ctx / db_dl_active 는 recv 스레드 콜백 전용이라 별도 락 불필요.
        cli->on_disconnected = [&v](){
            bewe_modules_link_lost(v);
            for(auto& kv : s_iq_ctx){
                kv.second->failed.store(true);
                {
                    std::lock_guard<std::mutex> lk(kv.second->mtx);
                    kv.second->done_flag.store(true);
                }
                kv.second->cv.notify_all();
            }
            s_iq_ctx.clear();
            if(db_dl_active.empty()) return;
            std::lock_guard<std::mutex> lk(v.file_xfer_mtx);
            for(auto& kv : db_dl_active){
                if(kv.second.fp){ fclose(kv.second.fp); kv.second.fp = nullptr; }
                if(!kv.second.path.empty()) unlink(kv.second.path.c_str());
                v.file_xfers.erase(
                    std::remove_if(v.file_xfers.begin(), v.file_xfers.end(),
                        [&kv](const FFTViewer::FileXfer& x){
                            return x.filename == kv.first && !x.finished
                                && x.dir == FFTViewer::FileXfer::DIR_DOWNLOAD;
                        }),
                    v.file_xfers.end());
            }
            db_dl_active.clear();
        };

        // JOIN: 수신 파일 저장 경로 결정 (region IQ 요청 결과 → record/iq)
        cli->on_get_save_dir = [&v](const std::string& filename) -> std::string {
            bool is_region = false;
            {
                std::lock_guard<std::mutex> lk(v.rec_entries_mtx);
                for(auto& e : v.rec_entries)
                    if(e.is_region && (e.req_state==FFTViewer::RecEntry::REQ_CONFIRMED
                                    || e.req_state==FFTViewer::RecEntry::REQ_TRANSFERRING)){
                        if(e.filename.empty()) e.filename = filename;
                        is_region = true; break;
                    }
            }
            if(is_region){
                std::string dir = BEWEPaths::record_iq_dir();
                struct stat sd{}; if(stat(dir.c_str(),&sd)!=0) mkdir(dir.c_str(),0755);
                return dir;
            }
            return std::string();
        };

        // ── remote mode: 버퍼/텍스처 초기화 (HW 없음) ──────────────────
        // 첫 FFT 수신 전 기본 크기로 초기화 (수신 후 재조정됨)
        v.fft_size = DEFAULT_FFT_SIZE;
        v.header.fft_size  = DEFAULT_FFT_SIZE;
        v.header.power_min = -100.f;
        v.header.power_max = 0.f;
        v.display_power_min = -80.f;
        v.display_power_max = 0.f;
        v.fft_data.assign((size_t)MAX_FFTS_MEMORY * DEFAULT_FFT_SIZE, 0);
        v.current_spectrum.assign(DEFAULT_FFT_SIZE, -80.f);
        v.autoscale_active = false;
        v.create_waterfall_texture();

        // remote mode: mix worker만 시작 (오디오 출력용)
        v.mix_stop.store(false);
        v.mix_thr=std::thread(&FFTViewer::mix_worker,&v);

    }

    // ── System monitor state ──────────────────────────────────────────────
    auto cpu_last_time  =std::chrono::steady_clock::now();
    long long cpu_last_idle=0, cpu_last_total=0;

    auto read_cpu=[&](long long& idle, long long& total){
        FILE* f=fopen("/proc/stat","r"); if(!f){idle=total=0;return;}
        long long u,n,s,i,iow,irq,sirq;
        fscanf(f,"cpu %lld %lld %lld %lld %lld %lld %lld",&u,&n,&s,&i,&iow,&irq,&sirq);
        fclose(f); idle=i+iow; total=u+n+s+i+iow+irq+sirq;
    };
    auto read_ram=[&]()->float{
        FILE* f=fopen("/proc/meminfo","r"); if(!f) return 0.0f;
        long long total=0,avail=0; char key[64]; long long val;
        for(int i=0;i<10;i++){
            if(fscanf(f,"%63s %lld kB",key,&val)!=2) break;
            if(!strcmp(key,"MemTotal:"))      total=val;
            else if(!strcmp(key,"MemAvailable:")) avail=val;
        }
        fclose(f);
        return (total>0)?(float)(total-avail)/total*100.0f:0.0f;
    };
    // sysfs 에 안 뜨는 I2C 연료게이지(Pi + X1200 UPS 등) 폴백: ups-log 데몬이 남기는
    // ~/ups_history.csv 마지막 줄. 형식 = timestamp,volt,soc,ac,status
    // 파일이 없거나 5분 이상 갱신이 없으면 UPS 가 없는 것으로 본다(255).
    auto read_bat_pct_csv=[&](uint8_t* ac_out)->uint8_t{
        const char* home = getenv("HOME"); if(!home) return 255;
        char p[256]; snprintf(p,sizeof(p),"%s/ups_history.csv",home);
        struct stat sb;
        if(stat(p,&sb)!=0) return 255;
        if(time(nullptr) - sb.st_mtime > 300) return 255;
        FILE* f=fopen(p,"rb"); if(!f) return 255;
        char tail[512]; long n=(long)sizeof(tail)-1;
        fseek(f,0,SEEK_END); long sz=ftell(f);
        if(sz<n) n=sz;
        fseek(f,-n,SEEK_END);
        size_t rd=fread(tail,1,(size_t)n,f); fclose(f);
        tail[rd]='\0';
        char* end=tail+rd;
        while(end>tail && (end[-1]=='\n'||end[-1]=='\r')) *--end='\0';
        char* line=strrchr(tail,'\n'); line = line ? line+1 : tail;
        const char* c1=strchr(line,',');   if(!c1) return 255;
        const char* c2=strchr(c1+1,',');   if(!c2) return 255;
        const char* c3=strchr(c2+1,',');   if(!c3) return 255;
        *ac_out = (c3[1]=='1') ? 1 : (c3[1]=='0' ? 0 : 2);
        // 여기까지 왔으면 로거가 살아 있다 = UPS 는 붙어 있다. soc 가 NA/범위밖이면
        // 게이지(i2c 0x36)가 답을 안 하는 것이므로 "없음"이 아니라 "고장"으로 구분한다.
        double soc=atof(c2+1);
        if(soc<=0.0 || soc>100.0) return 254;
        return (uint8_t)std::min(100,(int)(soc+0.5));
    };
    // 배터리 % 와 AC 연결 상태를 함께 읽는다.
    //   반환   = 배터리 % (0-100) / 254 = UPS 있으나 게이지 무응답 / 255 = 배터리 없음
    //   ac_out = 0 방전 중, 1 AC 연결, 2 알 수 없음
    auto read_bat_pct=[&](uint8_t* ac_out)->uint8_t{
        *ac_out = 2;
        for(int i=0; i<4; i++){
            char p[80]; snprintf(p,sizeof(p),"/sys/class/power_supply/BAT%d/capacity",i);
            FILE* f=fopen(p,"r"); if(!f) continue;
            int cap=0; bool ok=(fscanf(f,"%d",&cap)==1); fclose(f);
            if(!ok) continue;
            snprintf(p,sizeof(p),"/sys/class/power_supply/BAT%d/status",i);
            FILE* fs=fopen(p,"r");
            if(fs){ char st[32]={}; if(fgets(st,sizeof(st),fs)) *ac_out=(strncmp(st,"Discharging",11)==0)?0:1; fclose(fs); }
            return (uint8_t)std::min(100,std::max(0,cap));
        }
        return read_bat_pct_csv(ac_out); // sysfs 없음 → UPS CSV 폴백
    };
    read_cpu(cpu_last_idle,cpu_last_total);

    // ── 채팅/오퍼레이터 UI 상태 ──────────────────────────────────────────
    bool  chat_open        = false;
    bool  chat_was_open    = false; // 직전 프레임 열림 상태 (열리는 순간에만 포커스 탈취)
    bool  chat_focus_input = false; // 채팅창 입력 포커스 상태 (외부 키 핸들러에서 접근)
    ChatInputCB chat_cb;            // 커서 끝 이동 / 자동완성 적용 상태
    bool  chat_in_was_active = false; // 직전 프레임 입력칸 활성 (팝업 표시 판정)
    char  chat_input[256] = {};
    int   chat_cmd_sel     = 0;     // 슬래시 명령 자동완성 선택 인덱스

    bool  stat_open    = false;
    int   last_fft_seq = -1;  // CONNECT 모드 FFT 시퀀스 추적
    bool  chat_scroll_bottom = false;
    // 파일 우클릭 컨텍스트 메뉴
    struct FileCtxMenu {
        bool open=false; float x=0,y=0;
        std::string filepath, filename;
        bool selected=false;  // 좌클릭 선택 상태
        // Del 키 처리 분기용 (좌클릭 시 셋팅)
        enum Type : uint8_t { FT_LOCAL=0, FT_DB=1 } type = FT_LOCAL;
        std::string operator_name; // FT_DB 권한 검사용
    } file_ctx;

    // DB 전용 우클릭 상태 + 좌클릭 selected
    static struct { bool open=false; float x=0,y=0; std::string filename, operator_name; bool is_iq=false; bool selected=false; } db_ctx;

    // ── .info 메타데이터 모달 ────────────────────────────────────────────
    // 인덱스: 0=File Name, 1=Day, 2=Up Time, 3=Down Time, 4=Duration,
    //        5=Frequency, 6=Target, 7=Location, 8=Modulation, 9=Bandwidth,
    //        10=Signal Strength, 11=Protocol, 12=Recorder, 13=Notes,
    //        14=Tags, 15=Priority, 16=Operator
    struct InfoModal {
        bool open = false;
        bool save_and_write = false; // true: Save 누르면 WAV/IQ 파일도 생성 (EID Save File 플로우)
        std::function<std::string(const std::string&)> save_file_fn;
        std::string filepath, info_path;
        std::string src_filepath;
        bool exists = false;
        int  utc_off_override = INT_MIN; // HOST 좌표 기반 UTC; INT_MIN이면 시스템 TZ
        char ext_buf[16] = {};      // 확장자 (.wav 등, 표시만, 편집 불가)
        char fields[17][256] = {};
        enum { N_FIELDS = 17 };
        const char* names[17] = {
            "File Name","Day","Up Time","Down Time","Duration",
            "Frequency","Target","Location","Modulation","Bandwidth",
            "Signal Strength","Protocol","Recorder","Notes",
            "Tags","Priority","Operator"
        };
        void load(){
            FILE* f = fopen(info_path.c_str(), "r");
            if(!f) return;
            char line[512];
            while(fgets(line, sizeof(line), f)){
                char key[64]={}, val[256]={};
                if(sscanf(line, "%63[^:]: %255[^\n]", key, val) >= 1){
                    // 레거시 호환 매핑
                    const char* mapped = key;
                    if(strcmp(key, "Time") == 0)       mapped = "Up Time";
                    else if(strcmp(key, "Freq") == 0)  mapped = "Frequency";
                    else if(strcmp(key, "Source Type")==0) mapped = "Recorder";
                    // "Content" 는 제거됨 (무시)
                    if(strcmp(key, "Content") == 0)    continue;
                    for(int i=0;i<N_FIELDS;i++){
                        if(strcmp(mapped, names[i])==0){
                            strncpy(fields[i], val, 255);
                            break;
                        }
                    }
                }
            }
            fclose(f);
        }
        void save(){
            FILE* f = fopen(info_path.c_str(), "w");
            if(!f) return;
            for(int i=0;i<N_FIELDS;i++)
                fprintf(f, "%s: %s\n", names[i], fields[i]);
            fclose(f);
        }
        // WAV 파일 길이 초 단위 추정 (헤더 + 파일 크기)
        static double wav_duration_sec(const std::string& path){
            FILE* f = fopen(path.c_str(), "rb");
            if(!f) return 0.0;
            double dur = 0.0;
            uint8_t hdr[44];
            if(fread(hdr, 1, 44, f) == 44){
                uint32_t sr  = *(uint32_t*)(hdr+24);
                uint16_t ch  = *(uint16_t*)(hdr+22);
                uint16_t bps = *(uint16_t*)(hdr+34);
                struct stat st{};
                if(::stat(path.c_str(), &st) == 0 && sr>0 && ch>0 && bps>0)
                    dur = (double)(st.st_size - 44) / (sr * ch * (bps/8));
            }
            fclose(f);
            return dur;
        }
        // 시간 기준은 항상 KST(UTC+9).
        static int utc_off_hours(){ return KST::OFFSET_HOURS; }
        // HH:MM:SS 포맷 (UTC 라벨 없음)
        static void fmt_time_utc(char* out, size_t sz, const struct tm& lt, int /*off_ignored*/){
            strftime(out, sz, "%H:%M:%S", &lt);
        }
        void autofill(const std::string& filename){
            memset(fields, 0, sizeof(fields));
            // File Name (stem, 확장자 제외)
            {
                size_t dot = filename.find_last_of('.');
                std::string stem = (dot==std::string::npos) ? filename : filename.substr(0, dot);
                strncpy(fields[0], stem.c_str(), 255);
            }
            // Frequency: parse _XXX.XXXMHz_
            float mhz=0;
            const char* p = strstr(filename.c_str(), "MHz");
            if(p){
                const char* q = p-1;
                while(q > filename.c_str() && ((*q>='0'&&*q<='9')||*q=='.')) q--;
                if(q < p-1) mhz = (float)atof(q+1);
            }
            if(mhz > 0) snprintf(fields[5], 256, "%.3f MHz", mhz);
            // Day / Up Time: parse _MonDD_YYYY_HHMMSS
            int utc_off = (utc_off_override == INT_MIN) ? utc_off_hours() : utc_off_override;
            bool dt_found = false;
            const char* under = filename.c_str();
            for(int i=0; i<3 && under; i++) under = strchr(under+1, '_');
            if(under && strlen(under) > 16){
                char mon[4]={};
                int day=0,yr=0,hh=0,mm=0,ss=0;
                if(sscanf(under-3, "%3s%2d_%4d_%2d%2d%2d", mon,&day,&yr,&hh,&mm,&ss) >= 5){
                    snprintf(fields[1], 256, "%s %02d, %04d", mon, day, yr);
                    snprintf(fields[2], 256, "%02d:%02d:%02d", hh, mm, ss);
                    dt_found = true;
                }
            }
            if(!dt_found){
                time_t now = time(nullptr);
                struct tm lt; KST::to_tm(now, lt);
                strftime(fields[1], 256, "%b %d, %Y", &lt);
                fmt_time_utc(fields[2], 256, lt, utc_off);
            }
            // Duration: WAV 파일 직접 측정
            if(!filepath.empty()){
                double d = wav_duration_sec(filepath);
                if(d > 0) snprintf(fields[4], 256, "%.1f s", d);
            }
            // Operator
            strncpy(fields[16], login_get_id(), 255);
        }
        // 확장자 초기화 (파일명 fields[0]과 분리)
        void init_ext(){
            const char* fn = strrchr(filepath.c_str(), '/');
            fn = fn ? fn+1 : filepath.c_str();
            const char* dot = strrchr(fn, '.');
            if(dot){ strncpy(ext_buf, dot, sizeof(ext_buf)-1); ext_buf[sizeof(ext_buf)-1] = '\0'; }
            else   { ext_buf[0] = '\0'; }
            // fields[0] (File Name)가 비어있으면 stem으로 채움
            if(fields[0][0] == '\0'){
                size_t stem_len = dot ? (size_t)(dot - fn) : strlen(fn);
                if(stem_len >= sizeof(fields[0])) stem_len = sizeof(fields[0])-1;
                memcpy(fields[0], fn, stem_len); fields[0][stem_len] = '\0';
            }
        }
    } info_modal;

    // HHMMSS 입력 → HH:MM:SS 형식으로 자동 변환 (KST 가정, UTC 태그 없음)
    auto fmt_time_field = [](char* buf){
        if(!buf || !buf[0]) return;
        // 이미 콜론 있으면 그대로
        if(strchr(buf, ':')) return;
        // 숫자만 추출
        char digits[8]={}; int dn=0;
        for(char* p=buf; *p && dn<7; p++) if(*p>='0' && *p<='9') digits[dn++] = *p;
        if(dn == 6){
            char out[64];
            snprintf(out, sizeof(out), "%c%c:%c%c:%c%c",
                     digits[0],digits[1],digits[2],digits[3],digits[4],digits[5]);
            strncpy(buf, out, 255); buf[255]='\0';
        }
    };


    // ── TM IQ(롤링 IQ 녹음) 기본 OFF — T키/패널 토글 시 lazy open ─────────

    // 모든 모드: VSync OFF, 60fps 자체 캡. 비포커스-가시 창도 60fps 유지(듀얼모니터
    // 저더 방지). 최소화(iconified) 시에만 15fps — 워터폴은 catch-up 루프가 복원 시
    // 누락 행을 채우므로 연속성 유지.
    glfwSwapInterval(0);
    // ── Main loop ─────────────────────────────────────────────────────────
    using clk = std::chrono::steady_clock;
    clk::time_point frame_last = clk::now();
    extern std::atomic<bool> g_signal_shutdown;
    while(!glfwWindowShouldClose(win)){
        // SIGINT/SIGTERM 받으면 윈도우 닫기 트리거 → 루프 탈출 후 cleanup 경로 거침
        if(g_signal_shutdown.load()) glfwSetWindowShouldClose(win, GLFW_TRUE);
        {   // recv 스레드가 넘긴 TLE 도착 처리
            std::vector<std::string> arr;
            { std::lock_guard<std::mutex> tlk(tle_arr_mtx); arr.swap(tle_arr_q); }
            bool reload=false;
            for(auto& fn : arr){
                DopplerView::note_tle_arrived(fn);
                if(strncmp(fn.c_str(), "all_", 4) == 0) reload=true;
            }
            if(reload) sat_view_reload();
        }
        {   // TLE 수신 완료 알림 (채팅 한 줄)
            std::string tdone = TleCache::poll_done();
            if(!tdone.empty() && v.net_cli){
                std::lock_guard<std::mutex> lk(v.net_cli->chat_mtx);
                NetClient::ChatMsg lm{}; lm.is_error=false;
                strncpy(lm.from, "System", 31); strncpy(lm.msg, tdone.c_str(), 255);
                if((int)v.net_cli->chat_log.size() >= 200)
                    v.net_cli->chat_log.erase(v.net_cli->chat_log.begin());
                v.net_cli->chat_log.push_back(lm);
                chat_scroll_bottom = true;
            }
        }
        // 60fps 캡 (최소화 시 15fps)
        {
            bool iconified = glfwGetWindowAttrib(win, GLFW_ICONIFIED) == GLFW_TRUE;
            float frame_target = iconified ? (1.0f/15.0f) : (1.0f/60.0f);
            auto now = clk::now();
            float elapsed = std::chrono::duration<float>(now - frame_last).count();
            if(elapsed < frame_target)
                std::this_thread::sleep_for(std::chrono::microseconds(
                    (int)((frame_target - elapsed) * 1e6f)));
            frame_last = clk::now();
        }
        glfwPollEvents();

        // Window title: system monitor (1s interval)
        {
            auto now=std::chrono::steady_clock::now();
            float dt=std::chrono::duration<float>(now-cpu_last_time).count();
            if(dt>=1.0f){
                long long idle,total; read_cpu(idle,total);
                long long d_idle=idle-cpu_last_idle, d_total=total-cpu_last_total;
                float cpu_pct=(d_total>0)?(1.0f-(float)d_idle/d_total)*100.0f:0.0f;
                cpu_last_idle=idle; cpu_last_total=total; cpu_last_time=now;
                v.sysmon_cpu=cpu_pct;
                v.sysmon_ram=read_ram();
                { uint8_t bac=2; v.sysmon_bat.store(read_bat_pct(&bac)); }
                // 네트워크 레이트 (1초 창) — HOST: Central 업로드 / JOIN: Central 다운로드.
                // 누적 카운터를 read-only 로 샘플링 (기존 [HOST]/[JOIN] 통계 로거와 무간섭).
                {
                    static ByteRateMeter up_meter, down_meter;
                    v.net_up_kbps.store(
                        (float)up_meter.sample(central_cli.stat_tx_total_bytes.load(std::memory_order_relaxed)));
                    if(v.net_cli)
                        v.net_down_kbps.store(
                            (float)down_meter.sample(v.net_cli->stat_rx_bytes.load(std::memory_order_relaxed)));
                    else { down_meter.reset(); v.net_down_kbps.store(0.f); }
                }
                // 자기 머신의 recordings 디스크 여유 측정 (1초마다 — 미션창 좌측 트리 Local 표시용)
                {
                    struct statvfs vfs{};
                    std::string rec = BEWEPaths::recordings_dir();
                    if(statvfs(rec.c_str(), &vfs) == 0){
                        v.local_disk_free.store((uint64_t)vfs.f_bavail * vfs.f_frsize);
                    }
                }
                glfwSetWindowTitle(win,"BEWE (" BEWE_VERSION ")");
            }
        }


        // ── CONNECT 모드: 60초마다 active 채널의 recv 상태 재선언 (자가치유) ──
        // HOST audio_mask 의 JOIN 비트가 어떤 경로로든 사라져서 audio=0 stuck 되어도
        // idempotent TOGGLE_RECV 로 Central rebuild 트리거 → HOST mask 회복.
        if(v.net_cli && v.net_cli->is_connected()){
            static double last_recv_resync = 0.0;
            double now = ImGui::GetTime();
            if(now - last_recv_resync > 60.0){
                last_recv_resync = now;
                for(int ci=0; ci<MAX_CHANNELS; ci++){
                    if(!v.channels[ci].filter_active) continue;
                    bool mute = (v.local_ch_out[ci]==3);
                    v.net_cli->cmd_toggle_recv(ci, !mute);
                }
            }
        }

        // ── CONNECT 모드: 연결 끊김 감지 > 자동 재연결 (백그라운드) ────────
        if(v.net_cli && !v.net_cli->is_connected()){
            if(v.mission_state != Mission::State::IDLE){
                v.mission_state         = Mission::State::IDLE;
                v.mission_code[0]       = 0;
                v.mission_year          = 0;
                v.mission_started_by[0] = 0;
                v.mission_start_utc     = 0;
                v.mission_end_utc       = 0;
            }
            static float reconn_timer = 0.f;
            // reconn_busy는 함수 상단에서 선언됨
            reconn_timer -= ImGui::GetIO().DeltaTime;
            if(reconn_timer <= 0.f && !reconn_busy.load()){
                reconn_timer = 3.f;
                reconn_busy.store(true);
                // 재연결을 백그라운드 스레드에서 수행 > UI 블로킹 방지
                auto* cli_ptr = v.net_cli;
                auto* v_ptr   = &v;
                auto* central_ptr = &central_cli;
                std::thread([cli_ptr, v_ptr, central_ptr,
                             central_host  = s_central_host,
                             central_port  = s_central_port,
                             station_id  = s_central_join_station_id,
                             c_id   = std::string(connect_id),
                             c_pw   = std::string(connect_pw),
                             c_tier = connect_tier](){
                    bool ok = false;
                    if(g_session_args.mode == "local"){
                        // 기지를 다시 띄우면 포트가 바뀐다 — 매번 info 에서 다시 읽는다
                        LocalStation::Info li = LocalStation::query();
                        int lfd = (li.running && li.port > 0) ? LocalStation::connect_loopback(li.port) : -1;
                        if(lfd >= 0){
                            ok = cli_ptr->connect_fd(lfd, c_id.c_str(), c_pw.c_str(), c_tier);
                            if(!ok) close(lfd);
                        }
                    } else if(!station_id.empty()){
                        int rfd = central_ptr->join_room(central_host, central_port, station_id);
                        if(rfd >= 0){
                            cli_ptr->stat_room_id = station_id;
                            ok = cli_ptr->connect_fd(rfd, c_id.c_str(), c_pw.c_str(), c_tier);
                            if(!ok) close(rfd);
                        }
                    }
                    if(ok){
                        // 재연결 후 모든 active 채널의 desired recv 상태를 Central 에 명시 재선언.
                        // 이전엔 muted(lco=3) 만 보냈는데, unmuted 도 안 보내면 Central recv_audio[ch]
                        // 가 새 op_index 에 대해 갱신되지 않아 HOST audio_mask 가 JOIN 비트를 못 얻고
                        // 영구 stuck → audio=0 버그.
                        for(int ci=0;ci<MAX_CHANNELS;ci++){
                            if(!v_ptr->channels[ci].filter_active) continue;
                            bool mute = (v_ptr->local_ch_out[ci]==3);
                            cli_ptr->cmd_toggle_recv(ci, !mute);
                        }
                        v_ptr->join_manual_scale=false;
                        { std::lock_guard<std::mutex> wlk(v_ptr->wf_events_mtx);
                          v_ptr->wf_events.clear(); }
                        v_ptr->last_tagged_sec = -1;
                    }
                    reconn_busy.store(false);
                }).detach();
            }
        }

        // ── CONNECT 모드: STATUS > gain/hw 동기화 + 주파수 변화 감지 ────────
        if(v.net_cli && v.net_cli->is_connected()){
            v.gain_db = v.net_cli->remote_gain_db.load();
            uint8_t hwt = v.net_cli->remote_hw.load();
            // Kraken(3) 은 소자마다 RTL 튜너라 RTL 과 같은 범위를 쓴다.
            if(hwt == 1 || hwt == 3){ v.hw.gain_min=0.f;   v.hw.gain_max=49.6f; }
            else                    { v.hw.gain_min=-12.f; v.hw.gain_max=60.f;  }
            // 주파수 변화 감지 > 오토스케일 트리거
            static float last_cf_mhz = 0.f;
            float cur_cf = v.net_cli->remote_cf_mhz.load();
            if(cur_cf > 0.f && fabsf(cur_cf - last_cf_mhz) > 0.001f){
                v.autoscale_active  = true;
                v.autoscale_init    = false;
                v.autoscale_accum.clear();
                v.join_manual_scale = false;
            }
            last_cf_mhz = cur_cf;
            // SR 변화 감지 > 오토스케일 트리거 (join_manual_scale 리셋 포함)
            static uint32_t last_sr_join = 0;
            uint32_t cur_sr_join = v.net_cli->remote_sr.load();
            if(cur_sr_join > 0 && cur_sr_join != last_sr_join && last_sr_join != 0){
                v.autoscale_active  = true;
                v.autoscale_init    = false;
                v.autoscale_accum.clear();
                v.join_manual_scale = false;
            }
            last_sr_join = cur_sr_join;
        }

        // ── CONNECT 모드: 수신 FFT > waterfall 업데이트 (1초 버퍼) ─────────
        // 수신된 프레임은 1초 지연 후 표시 > 끊김 없는 스크롤 보장
        if(v.net_cli && !v.spectrum_pause.load()){
            NetClient::FftFrame frm;
            // 한 프레임 루프 반복 (버퍼에 쌓인 모든 준비 프레임 소화)
            while(v.net_cli->pop_fft_frame(frm)){
                last_fft_seq++;
                int fsz = (int)frm.fft_sz;
                if(fsz <= 0 || (int)frm.data.size() != fsz) continue;

                // FFT 크기 변경 시 재초기화
                if(fsz != v.fft_size){
                    v.fft_size = fsz;
                    v.header.fft_size = (uint32_t)fsz;
                    v.fft_data.assign((size_t)MAX_FFTS_MEMORY * fsz, 0);
                    v.current_spectrum.assign(fsz, -80.f);
                    v.texture_needs_recreate = true;
                }
                // padded fft_size가 우연히 일치해도 input size는 다를 수 있어 매 프레임 동기화.
                // proto v2: HOST 가 실제 입력 크기를 보내줌 (헤드리스는 pad=1 이라 역산 불가).
                // 0 = 구 HOST → 기존 방식(/FFT_PAD_FACTOR)으로 폴백.
                v.fft_input_size = (frm.fft_input_size > 0)
                                     ? (int)frm.fft_input_size
                                     : fsz / FFT_PAD_FACTOR;
                // 행 시간 = HOST time_average 기준 — 기본값(200)으로 두면 Duration·시간축이 절반으로 나온다.
                if(frm.time_average > 0) v.time_average = (int)frm.time_average;
                v.header.center_frequency = frm.cf_hz;
                v.header.sample_rate      = frm.sr;
                v.header.power_min        = frm.pmin;
                v.header.power_max        = frm.pmax;
                if(!v.autoscale_active && !v.join_manual_scale){
                    v.display_power_min = frm.pmin;
                    v.display_power_max = frm.pmax;
                }
                {
                    std::lock_guard<std::mutex> dlk(v.data_mtx);
                    int fi = v.total_ffts % MAX_FFTS_MEMORY;
                    float* dst = v.fft_data.data() + (size_t)fi * fsz;
                    memcpy(dst, frm.data.data(), fsz * sizeof(float));
                    v.total_ffts++;
                    v.current_fft_idx = v.total_ffts - 1;
                    // JOIN: row_wall_ms 설정 (ms 정밀도, HOST wall_time 기준)
                    {
                        int _slot = v.current_fft_idx % MAX_FFTS_MEMORY;
                        v.row_wall_ms[_slot] =
                            (frm.wall_time > 0) ? (int64_t)frm.wall_time * 1000LL
                            : (int64_t)(std::chrono::duration_cast<std::chrono::milliseconds>(
                                std::chrono::system_clock::now().time_since_epoch()).count());
                        // HOST IQ 좌표를 JOIN row_write_pos에 저장 → region_save가 정확 매핑
                        if(frm.iq_write_sample > 0){
                            v.row_write_pos[_slot]  = frm.iq_write_sample;
                            v.tm_iq_total_samples   = frm.iq_total_samples;
                        }
                    }
                    // 시간 태그는 HOST가 on_wf_event로 보내는 것만 사용 (중복 방지)
                    // 오토스케일 누적
                    if(v.autoscale_active){
                        if(!v.autoscale_init){
                            v.autoscale_accum.reserve(fsz*200);
                            v.autoscale_last = std::chrono::steady_clock::now();
                            v.autoscale_init = true;
                        }
                        v.autoscale_accum.insert(v.autoscale_accum.end(), dst+1, dst+fsz);
                        float _el=std::chrono::duration<float>(
                            std::chrono::steady_clock::now()-v.autoscale_last).count();
                        if(_el>=1.0f && !v.autoscale_accum.empty()){
                            size_t _n = v.autoscale_accum.size();
                            size_t _lo = (size_t)(_n * 0.15f);
                            std::nth_element(v.autoscale_accum.begin(),
                                v.autoscale_accum.begin()+_lo,
                                v.autoscale_accum.end());
                            float _noise = v.autoscale_accum[_lo];
                            // 피크: 실제 max (99% 분위수는 신호 bin이 너무 적어 노이즈권에 머무름)
                            float _peak = *std::max_element(v.autoscale_accum.begin(),
                                v.autoscale_accum.end());
                            // 창 하한 기준 = 관측 최솟값(하위 0.5%). HOST 와 같은 규약
                            // (fft_viewer.hpp autoscale_db_window 주석 참조).
                            size_t _lo0 = (size_t)(_n * 0.005f);
                            std::nth_element(v.autoscale_accum.begin(),
                                v.autoscale_accum.begin()+_lo0,
                                v.autoscale_accum.begin()+_lo);
                            float _lodb = v.autoscale_accum[_lo0];
                            autoscale_db_window(_noise, _peak, _lodb,
                                v.display_power_min, v.display_power_max);
                            v.join_manual_scale = true; // 수신 frm.pmin 덮어쓰기 차단
                            v.autoscale_accum.clear();
                            v.autoscale_active = false;
                            v.cached_sp_idx = -1;
                            bewe_log_push(0,"[autoscale-JOIN] noise=%.1f peak=%.1f → pmin=%.1f pmax=%.1f\n",
                                _noise, _peak, v.display_power_min, v.display_power_max);
                        }
                    }
                    else {
                        // 10초마다: 현재 프레임 peak 가 천장(display_power_max) 초과면 autoscale 재실행.
                        // 헤드룸이 좁아진 빈 대역에서는 이 재실행이 더 자주 걸린다 — 의도된 것이다.
                        // 스퍼 하나뿐이던 대역에 진짜 신호가 뜨면 곧바로 창을 다시 잡아야 한다.
                        if(v.autoscale_check_last.time_since_epoch().count()==0)
                            v.autoscale_check_last = std::chrono::steady_clock::now();
                        float _cel = std::chrono::duration<float>(
                            std::chrono::steady_clock::now() - v.autoscale_check_last).count();
                        if(_cel >= 10.0f){
                            float _mx = -200.f;
                            for(int _i=1;_i<fsz;_i++) if(dst[_i] > _mx) _mx = dst[_i];
                            if(_mx > v.display_power_max){
                                v.autoscale_active = true; v.autoscale_init = false;
                                v.autoscale_accum.clear();
                                bewe_log_push(0,"[autoscale-JOIN] peak %.1f > pmax %.1f re-autoscale\n",
                                    _mx, v.display_power_max);
                            }
                            v.autoscale_check_last = std::chrono::steady_clock::now();
                        }
                    }
                    v.header.num_ffts = std::min(v.total_ffts, MAX_FFTS_MEMORY);
                }
                v.update_wf_row(v.current_fft_idx);
                v.last_wf_update_idx = v.current_fft_idx;  // 렌더 catch-up 중복 업로드 방지
            }
        }

        ImGui_ImplOpenGL3_NewFrame(); ImGui_ImplGlfw_NewFrame(); ImGui::NewFrame();
        toggle_fullscreen();
        // TM 모드: freeze_idx는 스페이스바 진입 시점에만 세팅 (매 프레임 갱신 금지)
        // Ctrl+휠로 tm_offset 변경 시 tm_update_display()가 display_idx를 재계산함
        if(v.texture_needs_recreate){ v.texture_needs_recreate=false; v.create_waterfall_texture(); }

        ImGuiIO& io=ImGui::GetIO();
        bool editing=ImGui::IsAnyItemActive();
        int sci=v.selected_ch;
        // 메인페이지(워터폴+스펙트럼) 단축키가 활성인지: 모달 오버레이(EID/LOG/HIST/LIB)가
        // 없을 때만 true. 우측 사이드 패널은 비모달이라 메인 단축키와 공존 허용.
        // 다른 모달이 떠있으면 그 창의 단축키만 동작.
        bool main_kbd_active = !v.df_panel_open && !v.eid_panel_open && !v.log_panel_open
                            && !v.lwf_modal_open && !v.sig_lib_panel_open
                            && !v.mission_modal_open && !v.demod_panel_open;

        // ── F: DF 창 토글 ────────────────────────────────────────────────
        // F 는 선택 채널의 FM 복조 토글이기도 하다 (아래 A/F 블록). 채널이
        // 선택돼 있으면 그쪽이 우선이고, 선택이 없을 때만 DF 창을 여닫는다.
        //
        // main_kbd_active 블록 **밖**이어야 한다. 그 플래그는 df_panel_open 이면
        // false 라, 안에 두면 F 로 열 수는 있어도 닫을 수가 없다.
        if(!io.WantTextInput && !ImGui::IsAnyItemActive()
           && ImGui::IsKeyPressed(ImGuiKey_F, false)){
            if(v.df_panel_open){
                v.df_panel_open = false;
            } else {
                // 하단바 토글과 같은 상호배제 규칙 — 다른 전체영역 오버레이가
                // 열려 있으면 열지 않는다 (bar_other_open(7) 과 동일 조건).
                bool other = v.eid_panel_open || v.log_panel_open || v.lwf_modal_open
                          || v.sig_lib_panel_open || v.mission_modal_open
                          || v.demod_panel_open;
                if(!other) v.df_panel_open = true;
            }
        }

        // ── FRZ / TM 토글 (P 키·스페이스바 = 하단바 FRZ·TM 클릭, 완전 동일 동작) ──
        // 키 핸들러와 하단바 양쪽에서 호출하므로 여기서 한 번만 정의한다.
        auto toggle_freeze = [&](){
            bool np = !v.spectrum_pause.load();
            // JOIN이든 HOST든 로컬 FFT 표시 토글 (채널 복조 스트리밍과 무관)
            v.spectrum_pause.store(np);
            // JOIN 모드: Central에 FFT 송신 토글 요청 — 네트워크 자체 차단/재개.
            // (audio/HB/CMD 등 다른 트래픽은 영향 없음.)
            if(v.net_cli){
                v.net_cli->cmd_toggle_fft_recv(/*enable=*/!np);
            }
        };
        auto toggle_tm = [&](){
            if(v.tm_active.load()){
                v.tm_offset=0.0f;
                v.tm_active.store(false);
            } else {
                v.tm_freeze_idx=v.current_fft_idx;
                v.tm_display_fft_idx=v.current_fft_idx;
                v.tm_offset=0.0f;
                v.tm_active.store(true);
            }
        };

        // ── Keyboard shortcuts ────────────────────────────────────────────
        if(!editing && main_kbd_active){
            if(ImGui::IsKeyPressed(ImGuiKey_R,false)){
                if(v.net_cli){
                    if(v.region.active){
                        // R키 시점: time_start/time_end는 선택 시점에 이미
                        // fft_idx_to_wall_time_ms()으로 정확히 계산됨 (절대 wall_time_ms, ms 정밀도)
                        // HOST/JOIN 워터폴 동일 → 같은 시간 = 같은 데이터
                        {
                            if(v.region.fft_top<0) v.region.fft_top=0;
                            if(v.region.fft_bot<0) v.region.fft_bot=0;
                            int64_t wt_top_ms = v.fft_idx_to_wall_time_ms(v.region.fft_top);
                            int64_t wt_bot_ms = v.fft_idx_to_wall_time_ms(v.region.fft_bot);
                            if(wt_top_ms > 0 && wt_bot_ms > 0){
                                v.region.time_end_ms   = wt_top_ms;
                                v.region.time_start_ms = wt_bot_ms;
                            }
                            // HOST IQ 좌표: row_write_pos 기반 (파이프라인 지연 0)
                            int64_t sp_top = v.row_write_pos[v.region.fft_top % MAX_FFTS_MEMORY];
                            int64_t sp_bot = v.row_write_pos[v.region.fft_bot % MAX_FFTS_MEMORY];
                            if(sp_top > 0 && sp_bot > 0){
                                v.region.samp_end   = sp_top;
                                v.region.samp_start = sp_bot;
                            } else {
                                v.region.samp_start = v.region.samp_end = 0;
                            }
                        }
                        v.net_cli->cmd_request_region(
                            v.region.fft_top, v.region.fft_bot,
                            v.region.freq_lo, v.region.freq_hi,
                            v.region.time_start_ms, v.region.time_end_ms,
                            v.region.samp_start, v.region.samp_end);
                        v.region.active = false;
                        {
                            std::lock_guard<std::mutex> lk(v.rec_entries_mtx);
                            FFTViewer::RecEntry e{};
                            time_t t=time(nullptr); struct tm tm2; KST::to_tm(t,tm2);
                            char dts[32]; strftime(dts,sizeof(dts),"%b%d_%Y_%H%M%S",&tm2);
                            float cf_mhz = (v.region.freq_lo + v.region.freq_hi) / 2.0f;
                            char fn[128]; snprintf(fn,sizeof(fn),"IQ_%.3fMHz_%s.wav",cf_mhz,dts);
                            e.filename = fn;
                            e.is_region = true;
                            e.req_state = FFTViewer::RecEntry::REQ_CONFIRMED;
                            // .info 자동 생성용 요청 메타
                            e.req_freq_lo    = v.region.freq_lo;
                            e.req_freq_hi    = v.region.freq_hi;
                            e.req_time_start = (int32_t)(v.region.time_start_ms / 1000);
                            e.req_time_end   = (int32_t)(v.region.time_end_ms   / 1000);
                            e.t_start = std::chrono::steady_clock::now();
                            v.rec_entries.push_back(e);
                        }
                    } else {
                        // JOIN: 채널 선택 시 > 로컬 오디오 녹음 (채널필터에서 IQ 녹음 없음)
                        int sci2 = v.selected_ch;
                        if(sci2>=0 && v.channels[sci2].mode != Channel::DM_NONE){
                            if(v.channels[sci2].audio_rec_on.load())
                                v.stop_join_audio_rec(sci2);
                            else
                                v.start_join_audio_rec(sci2);
                        }
                    }
                }
            }


            if(ImGui::IsKeyPressed(ImGuiKey_P,false)) toggle_freeze();

            // 숫자 키 -> 그 표시번호의 채널 필터를 DF 측정 (Kraken 백엔드에서만).
            // 0 = 표시번호 10. 표시번호는 freq_sorted_display_num 이 매 프레임
            // 계산하는 주파수정렬 순위지 배열 인덱스가 아니다.
            // 이 블록은 "선택된 채널이 있어야 하는" 아래 서브블록 바깥에 있어야
            // 한다 — DF 는 채널을 고르지 않고도 눌러야 하기 때문.
            // df_panel_open 을 여기서 한 번 더 본다. main_kbd_active 는 프레임
            // 맨 앞에서 뜬 스냅샷이라, 하단바 DF 를 클릭해 패널을 여는 그 프레임엔
            // 아직 false 로 남아 있다 — 그 상태로 숫자를 누르면 여기서 한 번,
            // 같은 프레임에 열린 DF 패널의 핸들러에서 또 한 번 발사됐다.
            if(!v.df_panel_open && !io.WantTextInput && !ImGui::IsAnyItemActive()){
                int want = -1;
                for(int k=0;k<10;k++)
                    if(ImGui::IsKeyPressed((ImGuiKey)(ImGuiKey_0+k), false)){ want = (k==0)?10:k; break; }
                if(want > 0) v.df_request_by_display_num(want);
            }
            // 스페이스바: TM 토글 (진입/해제)
            // EID Audio 탭(mode 8) 활성 시에는 audio play/pause 전용 — TM 토글 비활성
            if(ImGui::IsKeyPressed(ImGuiKey_Space,false)
               && !(v.eid_panel_open && v.eid_view_mode == 8)){
                toggle_tm();
            }
            if(main_kbd_active && sci>=0 && v.channels[sci].filter_active){
                // ── 방향키: 로컬 오디오 출력 전환 (L/R/L+R/M) ──────────
                auto arrow_set_out = [&](int ci, int lco){
                    int prev=v.local_ch_out[ci]; v.local_ch_out[ci]=lco;
                    if(v.net_cli){
                        bool now_mute=(lco==3), was_mute=(prev==3);
                        if(now_mute&&!was_mute) v.net_cli->cmd_toggle_recv(ci,false);
                        else if(!now_mute&&was_mute) v.net_cli->cmd_toggle_recv(ci,true);
                    }
                };
                if(ImGui::IsKeyPressed(ImGuiKey_LeftArrow,false))  arrow_set_out(sci, 0); // L
                if(ImGui::IsKeyPressed(ImGuiKey_RightArrow,false)) arrow_set_out(sci, 2); // R
                if(ImGui::IsKeyPressed(ImGuiKey_UpArrow,false))    arrow_set_out(sci, 1); // L+R
                if(ImGui::IsKeyPressed(ImGuiKey_DownArrow,false))  arrow_set_out(sci, 3); // M(뮤트)
            }
            if(main_kbd_active && ImGui::IsKeyPressed(ImGuiKey_Escape,false)){
                if(sci>=0){ v.channels[sci].selected=false; v.selected_ch=-1; }
            }
            if(main_kbd_active && ImGui::IsKeyPressed(ImGuiKey_Delete,false)){
                if(sci>=0&&v.channels[sci].filter_active){
                    // 오디오 녹음 중이면 중지 + 파일 삭제
                    if(v.channels[sci].audio_rec_on.load()){
                        v.stop_join_audio_rec(sci);
                        std::lock_guard<std::mutex> lk(v.rec_entries_mtx);
                        for(auto it=v.rec_entries.begin();it!=v.rec_entries.end();++it){
                            if(it->is_audio && it->ch_idx==sci){
                                remove(it->path.c_str());
                                remove(SigMF::sidecar_path(it->path).c_str());
                                v.rec_entries.erase(it);
                                break;
                            }
                        }
                    }
                    if(v.net_cli) v.net_cli->cmd_delete_ch(sci);
                    v.channels[sci].reset_slot();
                    if(v.net_cli) v.net_cli->audio[sci].clear();
                    v.local_ch_out[sci]=1;
                    v.ch_created_by_me[sci] = false; v.ch_pending_create[sci] = false;
                    v.auto_df_on[sci] = false; v.auto_df_last_t[sci] = 0.f;
                    v.selected_ch=-1;
                } else if(file_ctx.selected && file_ctx.type == FileCtxMenu::FT_DB){
                    // DB 파일: cmd_db_delete (Central에서 처리)
                    if(v.net_cli){
                        v.net_cli->cmd_db_delete(file_ctx.filename.c_str(),
                                                 file_ctx.operator_name.c_str());
                    }
                    bewe_log_push(0,"[UI] DEL: DB '%s'\n", file_ctx.filename.c_str());
                    file_ctx.selected=false;
                } else if(file_ctx.selected && !file_ctx.filepath.empty()){
                    // 선택된 로컬 파일 DEL 키로 삭제
                    remove(file_ctx.filepath.c_str());
                    remove(SigMF::sidecar_path(file_ctx.filepath).c_str()); // 동반 sidecar 삭제
                    auto rm_from = [&](std::vector<std::string>& v2){
                        v2.erase(std::remove(v2.begin(),v2.end(),file_ctx.filename),v2.end());
                    };
                    rm_from(rec_iq_files); rm_from(rec_audio_files);
                    {
                        std::lock_guard<std::mutex> lk(v.rec_entries_mtx);
                        v.rec_entries.erase(std::remove_if(v.rec_entries.begin(),v.rec_entries.end(),
                            [&](const FFTViewer::RecEntry& e){return e.path==file_ctx.filepath;}),
                            v.rec_entries.end());
                    }
                    file_ctx.selected=false; file_ctx.filepath=""; file_ctx.filename="";
                }
            }
        }

        // ── 우측 패널 토글 (S키) ──────────────────────────────────────────────
        // saved_ratio: 사용자가 마지막으로 설정한 패널 너비 (0=초기상태 미설정)
        static float right_panel_saved_ratio = 0.0f;
        // ── 오버레이 포커스 스택 (LIFO) ───────────────────────────────────
        // 1=EID 2=LOG 3=DIGI 4=SIDE. 어느 경로(토글키/메뉴/닫기버튼)로 열리거나
        // 닫히든 프레임 시작 시 상태 diff를 보고 자동 push/pop.
        static std::vector<int> g_overlay_stack;
        auto push_ov = [](int n){
            g_overlay_stack.erase(std::remove(g_overlay_stack.begin(),
                                              g_overlay_stack.end(), n),
                                  g_overlay_stack.end());
            g_overlay_stack.push_back(n);
        };
        auto pop_ov = [](int n){
            g_overlay_stack.erase(std::remove(g_overlay_stack.begin(),
                                              g_overlay_stack.end(), n),
                                  g_overlay_stack.end());
        };
        auto top_ov = []()->int{
            return g_overlay_stack.empty() ? 0 : g_overlay_stack.back();
        };
        {
            static bool prev_eid=false, prev_log=false, prev_lwf=false,
                        prev_side=false, prev_lib=false, prev_mission=false, prev_demod=false,
                        prev_df=false;
            bool side_now = v.right_panel_ratio > 0.01f;
            if(v.eid_panel_open != prev_eid){ v.eid_panel_open ? push_ov(1) : pop_ov(1); prev_eid=v.eid_panel_open; }
            if(v.log_panel_open != prev_log){ v.log_panel_open ? push_ov(2) : pop_ov(2); prev_log=v.log_panel_open; }
            if(v.lwf_modal_open != prev_lwf){ v.lwf_modal_open ? push_ov(3) : pop_ov(3); prev_lwf=v.lwf_modal_open; }
            if(side_now != prev_side){ side_now ? push_ov(4) : pop_ov(4); prev_side=side_now; }
            if(v.sig_lib_panel_open != prev_lib){ v.sig_lib_panel_open ? push_ov(5) : pop_ov(5); prev_lib=v.sig_lib_panel_open; }
            if(v.mission_modal_open != prev_mission){ v.mission_modal_open ? push_ov(6) : pop_ov(6); prev_mission=v.mission_modal_open; }
            if(v.demod_panel_open != prev_demod){ v.demod_panel_open ? push_ov(7) : pop_ov(7); prev_demod=v.demod_panel_open; }
            if(v.df_panel_open != prev_df){ v.df_panel_open ? push_ov(8) : pop_ov(8); prev_df=v.df_panel_open; }
        }
        // STATUS(우측패널) 격리: 전체영역 오버레이(SA/LOG/HIST/LIB/DEMOD) 열려있으면
        // STATUS 토글·드래그·렌더 전부 차단. 내부 상태/백그라운드는 유지, 입력·표시만 막음.
        // 오버레이 닫으면 저장된 right_panel_ratio로 다시 정상 동작.
        // MSN 은 제외 — 화면을 다 덮지 않는 얹힌 창이라 STATUS 는 계속 보이고 조작된다.
        bool fs_overlay_active = v.overlay_blocking();
        // 마우스 입력 차단 조건: 위 오버레이 + MSN 같은 얹힌 창 위에 마우스가 있을 때.
        bool mouse_blocked = v.main_mouse_blocked();
        // S키: 메인 STATUS 패널 토글. 다른 오버레이 활성 시엔 그쪽이 S 키 소비.
        if(main_kbd_active && !fs_overlay_active
           && ImGui::IsKeyPressed(ImGuiKey_S, false) && !ImGui::GetIO().WantTextInput){
            if(v.right_panel_ratio > 0.01f){
                right_panel_saved_ratio = v.right_panel_ratio;
                v.right_panel_ratio = 0.0f;
            } else {
                // 기본 열림폭은 비율이 아니라 픽셀로 잡는다 — 안에 든 채널 행(텍스트 +
                // L/L+R/R/M + AUTO DF + AM/FM/DET)의 폭이 창 크기와 무관하게 고정이라,
                // 비율로 두면 큰 화면에서 쓸데없이 넓게 열린다.
                v.right_panel_ratio = (right_panel_saved_ratio > 0.01f)
                    ? right_panel_saved_ratio
                    : std::min(0.9f, STATUS_DEFAULT_W_PX / std::max(1.0f, io.DisplaySize.x));
            }
        }

        // ── 채팅창 토글 / 빠른 명령 입력 (항상 우선 처리, editing 무관) ─────
        if(ImGui::IsKeyPressed(ImGuiKey_RightShift, false) && !ImGui::GetIO().WantTextInput){
            chat_open = !chat_open;
        }
        if(ImGui::IsKeyPressed(ImGuiKey_Slash, false) && !ImGui::GetIO().WantTextInput){
            if(!chat_open){ chat_open = true; }
            chat_input[0] = '/'; chat_input[1] = '\0';
            chat_focus_input = true;
            chat_cb.cursor_end = true;
        }

        // ── Main window ───────────────────────────────────────────────────
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding,ImVec2(0,0));
        ImGui::SetNextWindowPos(ImVec2(0,0));
        ImGui::SetNextWindowSize(io.DisplaySize);
        ImGui::Begin("##main",nullptr,
                     ImGuiWindowFlags_NoMove|ImGuiWindowFlags_NoResize|
                     ImGuiWindowFlags_NoScrollbar|ImGuiWindowFlags_NoTitleBar|
                     ImGuiWindowFlags_NoBringToFrontOnFocus);
        ImGui::PopStyleVar();

        ImDrawList* dl=ImGui::GetWindowDrawList();
        float disp_w=io.DisplaySize.x, disp_h=io.DisplaySize.y;

        // AIS 지도 크게보기 중엔 상단바 통째 숨김 (지도가 화면 꽉 참). ESC/⛶ 로 해제.
        if(!v.ais_fullscreen){
        dl->AddRectFilled(ImVec2(0,0),ImVec2(disp_w,TOPBAR_H),IM_COL32(30,30,30,255));
        ImGui::SetCursorPos(ImVec2(6,6));
        ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing,ImVec2(8,4));

        // ── Frequency input ───────────────────────────────────────────────
        static float new_freq=450.0f; static bool fdeact=false, focus_freq=false;
        // Tab > 주파수 입력창 포커스 (텍스트 입력 중이 아닐 때)
        // GLFW 레벨에서 직접 감지 (ImGui가 Tab을 소비해도 동작)
        {
            static bool tab_was_down = false;
            bool tab_down = glfwGetKey(win, GLFW_KEY_TAB) == GLFW_PRESS;
            if(tab_down && !tab_was_down && !io.WantTextInput){
                focus_freq = true;
            }
            tab_was_down = tab_down;
        }
        // 채팅창 열린 상태에서 Enter > 채팅 입력칸 포커스
        if(chat_open &&
           (ImGui::IsKeyPressed(ImGuiKey_Enter, false) ||
            ImGui::IsKeyPressed(ImGuiKey_KeypadEnter, false)) &&
           !ImGui::GetIO().WantTextInput){
            chat_focus_input = true;
        }
        if(fdeact){ fdeact=false; ImGui::SetWindowFocus(nullptr); }
        if(focus_freq){ ImGui::SetKeyboardFocusHere(); focus_freq=false; }
        {
            // 원격 주파수 동기화 (편집 중이 아닐 때)
            if(!ImGui::IsItemActive()){
                if(v.net_cli) new_freq = v.net_cli->remote_cf_mhz.load();
            }
            char fbuf[32]; snprintf(fbuf,sizeof(fbuf),"%.3f MHz",new_freq);
            float tw=ImGui::CalcTextSize(fbuf).x;
            float box_w=96.0f;
            float px=std::max(2.0f,(box_w-tw)*0.5f-1.0f);
            ImGui::PushStyleVar(ImGuiStyleVar_FramePadding,ImVec2(px,ImGui::GetStyle().FramePadding.y));
            ImGui::SetNextItemWidth(box_w);
            ImGui::PushTabStop(false);   // Tab 으로 포커스 안 됨 (ACARS 필터 Tab 이 여기로 새는 것 차단)
            ImGui::InputFloat("##freq",&new_freq,0,0,"%.3f MHz");
            ImGui::PopTabStop();
            ImGui::PopStyleVar();
        }
        if(ImGui::IsItemDeactivatedAfterEdit()){
            if(v.net_cli){
                v.net_cli->cmd_set_freq(new_freq);
                v.net_cli->cmd_set_autoscale();
            }
            fdeact=true;
        }
        ImGui::SameLine();

        // ── FFT size combo ────────────────────────────────────────────────
        static const int fft_sizes[]={512,1024,2048,4096,8192,16384};
        static const char* fft_lbls[]={"512","1024","2048","4096","8192","16384"};
        static int fft_si=4; // 기본 8192
        {
            float tw2=ImGui::CalcTextSize(fft_lbls[fft_si]).x;
            float box_w2=72.0f;
            float px2=std::max(2.0f,(box_w2-tw2)*0.5f-12.0f);
            ImGui::PushStyleVar(ImGuiStyleVar_FramePadding,ImVec2(px2,ImGui::GetStyle().FramePadding.y));
            ImGui::SetNextItemWidth(box_w2);
            // 실제 fft_input_size와 콤보 인덱스 동기화
            for(int i=0;i<6;i++) if(fft_sizes[i]==v.fft_input_size){ fft_si=i; break; }
            if(ImGui::BeginCombo("##fftsize",fft_lbls[fft_si],ImGuiComboFlags_HeightSmall)){
                for(int i=0;i<6;i++){
                    bool sel2=(fft_si==i);
                    if(ImGui::Selectable(fft_lbls[i],sel2)){
                        if(i != fft_si){
                            fft_si=i;
                            if(v.net_cli){
                                v.net_cli->cmd_set_fft_size((uint32_t)fft_sizes[i]);
                            } else {
                                v.pending_fft_size=fft_sizes[i]; v.fft_size_change_req=true;
                            }
                        }
                    }
                    if(sel2) ImGui::SetItemDefaultFocus();
                }
                ImGui::EndCombo();
            }
            ImGui::PopStyleVar();
        }
        ImGui::SameLine();

        // ── Sample Rate combo ────────────────────────────────────
        {
            // BladeRF: 2.5/5/10/20/30.72/61.44 MSPS
            // RTL-SDR: 0.25/0.96/1.44/2.56/3.2 MSPS
            // Pluto  : 0.52/1/2/2.56/3.2/10/20/40/61.44 MSPS (3.2 초과는 USB2 드롭 전제, 파워 스펙트럼 관측 전용)
            static const float blade_srs[]  = {2.5f,5.0f,10.0f,20.0f,30.72f,61.44f,122.88f};
            static const char* blade_lbls[] = {"2.5M","5M","10M","20M","30.72M","61.44M","122.88M"};
            static const float rtl_srs[]    = {0.25f,0.96f,1.44f,2.048f,2.56f,3.2f};
            static const char* rtl_lbls[]   = {"0.25M","0.96M","1.44M","2.048M","2.56M","3.2M"};
            static const float pluto_srs[]  = {0.52f,1.0f,2.0f,2.56f,3.2f,10.0f,20.0f,40.0f,61.44f};
            static const char* pluto_lbls[] = {"0.52M","1M","2M","2.56M","3.2M","10M","20M","40M","61.44M"};
            // 0=blade, 1=rtl, 2=pluto, 3=kraken
            uint8_t rh = v.net_cli ? v.net_cli->remote_hw.load() : 1;
            int hw_mode = (rh == 0) ? 0 : (rh == 2) ? 2 : (rh == 3) ? 3 : 1;
            const float* sr_list;  const char** sr_lbls;  int sr_count;
            switch(hw_mode){
                case 0: sr_list = blade_srs; sr_lbls = blade_lbls; sr_count = 7; break;
                case 2: sr_list = pluto_srs; sr_lbls = pluto_lbls; sr_count = 9; break;
                default: sr_list = rtl_srs;  sr_lbls = rtl_lbls;   sr_count = 6; break;
            }

            float cur_sr_msps = v.net_cli ? v.net_cli->remote_sr.load() / 1e6f : 0.f;

            // KrakenSDR: 샘플레이트는 heimdall 의 daq_chain_config.ini 소유라 BEWE 가
            // 바꿀 수 없다. 목록에서 근사값을 고르면(구현 이전엔 RTL 표로 떨어져
            // 2.4MSPS 가 "2.56M" 으로 보였다) 실제와 다른 값을 표시하게 되므로
            // 읽기 전용으로 실값만 찍는다.
            if(hw_mode == 3){
                char kbuf[24];
                snprintf(kbuf, sizeof(kbuf), "%.3fM", cur_sr_msps);
                float tw_k  = ImGui::CalcTextSize(kbuf).x;
                float box_k = 76.0f;
                ImGui::PushStyleVar(ImGuiStyleVar_FramePadding,
                                    ImVec2(std::max(2.0f,(box_k-tw_k)*0.5f), ImGui::GetStyle().FramePadding.y));
                ImGui::BeginDisabled();
                ImGui::Button(kbuf, ImVec2(box_k, 0));
                ImGui::EndDisabled();
                ImGui::PopStyleVar();
            } else {
                // 현재 SR에 맞는 인덱스 선택
                static int sr_si = -1;
                {
                    float best_diff = 1e9f;
                    for(int i=0;i<sr_count;i++){
                        float d = fabsf(sr_list[i] - cur_sr_msps);
                        if(d < best_diff){ best_diff=d; sr_si=i; }
                    }
                }

                const char* cur_lbl = (sr_si>=0 && sr_si<sr_count) ? sr_lbls[sr_si] : "?";
                float tw_sr  = ImGui::CalcTextSize(cur_lbl).x;
                float box_sr = 76.0f;
                float px_sr  = std::max(2.0f,(box_sr-tw_sr)*0.5f-12.0f);
                ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(px_sr, ImGui::GetStyle().FramePadding.y));
                ImGui::SetNextItemWidth(box_sr);
                if(ImGui::BeginCombo("##srcombo", cur_lbl, ImGuiComboFlags_HeightSmall)){
                    for(int i=0;i<sr_count;i++){
                        bool sel = (sr_si==i);
                        if(ImGui::Selectable(sr_lbls[i], sel)){
                            if(i != sr_si){
                                sr_si = i;
                                if(v.net_cli){
                                    v.net_cli->cmd_set_sr(sr_list[i]);
                                } else {
                                    v.pending_sr_msps = sr_list[i];
                                    v.sr_change_req   = true;
                                }
                            }
                        }
                        if(sel) ImGui::SetItemDefaultFocus();
                    }
                    ImGui::EndCombo();
                }
                ImGui::PopStyleVar();
            }
            ImGui::SameLine();
        }

        // ── Gain Control 슬라이더 ─────────────────────────────────────────
        {
            const float GW=140.0f, GH=14.0f;
            ImVec2 gsp=ImGui::GetCursorScreenPos();
            gsp.y=ImGui::GetWindowPos().y+(TOPBAR_H-GH)/2.0f;
            ImDrawList* gdl=ImGui::GetWindowDrawList();
            const float GMIN=v.hw.gain_min, GMAX=v.hw.gain_max;
            const float GRNG=std::max(0.1f,GMAX-GMIN);
            // Kraken 은 게인 소유자가 heimdall DAQ 라 값을 보낼 때마다 재캘리브레이션이
            // 돈다 — 드래그 중 매 프레임 보내면 DF 가 계속 멈춘다. 그래서 이산 RTL
            // 스텝으로 스냅해 두고 놓는 순간에만 보낸다.
            const bool krk = (v.net_cli)
                           ? (v.net_cli->remote_hw.load() == 3)
                           : (v.hw.type == HWType::KRAKEN);
            static bool  gpend_on  = false;
            static float gpend_db  = 0.f;
            static float gdrag_sent = 0.f, gdrag_last = 0.f; // 드래그 중 송신은 스텝 단위로만
            auto krk_snap=[&](float db)->float{
                return HWConfig::rtl_gain_tenths_at(
                           HWConfig::rtl_gain_index((int)(db*10.f+0.5f))) / 10.0f;
            };
            float gdb=(krk && gpend_on) ? gpend_db : v.gain_db;
            float gt=(gdb-GMIN)/GRNG; gt=gt<0?0:gt>1?1:gt;
            // 트랙
            gdl->AddRectFilled(ImVec2(gsp.x,gsp.y),ImVec2(gsp.x+GW,gsp.y+GH),IM_COL32(40,40,40,255),3);
            // 채워진 부분
            gdl->AddRectFilled(ImVec2(gsp.x,gsp.y),ImVec2(gsp.x+gt*GW,gsp.y+GH),IM_COL32(50,140,255,180),3);
            // 레이블 중앙정렬
            char glbl[20]; snprintf(glbl,sizeof(glbl),"Gain:%.1fdB",gdb);
            ImVec2 gsz=ImGui::CalcTextSize(glbl);
            gdl->AddText(ImVec2(gsp.x+GW/2-gsz.x/2,gsp.y+(GH-gsz.y)/2),IM_COL32(230,230,230,255),glbl);
            ImGui::SetCursorScreenPos(gsp);
            ImGui::InvisibleButton("##gain",ImVec2(GW,GH));
            if(ImGui::IsItemHovered()){
                float wheel=ImGui::GetIO().MouseWheel;
                if(wheel!=0.0f){
                    float ng;
                    if(krk){                       // 한 번에 이산 스텝 하나만
                        int gi=HWConfig::rtl_gain_index((int)(v.gain_db*10.f+0.5f))
                              +(wheel>0?1:-1);
                        if(gi<0) gi=0;
                        if(gi>=HWConfig::RTL_GAIN_STEPS) gi=HWConfig::RTL_GAIN_STEPS-1;
                        ng=HWConfig::rtl_gain_tenths_at(gi)/10.0f;
                    } else {
                        float step=(v.hw.type==HWType::RTLSDR)?0.5f:1.0f;
                        ng=v.gain_db+(wheel>0?step:-step);
                        ng=ng<GMIN?GMIN:ng>GMAX?GMAX:ng;
                    }
                    if(v.net_cli){ v.gain_db=ng; v.net_cli->cmd_set_gain(ng); }
                }
            }
            if(ImGui::IsItemActive()){
                float mx=ImGui::GetIO().MousePos.x;
                float ng=GMIN+((mx-gsp.x)/GW)*GRNG;
                ng=ng<GMIN?GMIN:ng>GMAX?GMAX:ng;
                if(krk){ gpend_db=krk_snap(ng); gpend_on=true; }
                else if(v.net_cli){
                    v.gain_db=ng; gdrag_last=ng;
                    float gstep=(v.hw.type==HWType::RTLSDR)?0.5f:1.0f;
                    if(ImGui::IsItemActivated() || fabsf(ng-gdrag_sent)>=gstep){
                        gdrag_sent=ng; v.net_cli->cmd_set_gain(ng);
                    }
                }
            }
            if(!krk && v.net_cli && ImGui::IsItemDeactivated() && gdrag_last!=gdrag_sent){
                gdrag_sent=gdrag_last; v.gain_db=gdrag_last; v.net_cli->cmd_set_gain(gdrag_last);
            }
            if(krk && gpend_on && ImGui::IsItemDeactivated()){
                gpend_on=false;
                if(v.net_cli){ v.gain_db=gpend_db; v.net_cli->cmd_set_gain(gpend_db); }
            }
            ImGui::SetCursorScreenPos(ImVec2(gsp.x+GW+6,ImGui::GetCursorScreenPos().y));
        }
        ImGui::SameLine();

        // ── Squelch slider (선택 채널만) ──────────────────────────────────
        // Detect 채널에서는 같은 슬라이더가 "기준선 대비 마진" 노브로 바뀐다.
        // sq_threshold 필드를 그대로 재사용하므로(config.hpp) CH_SYNC·host_state·
        // cmd_set_sq_thresh 경로가 전부 그대로 동작한다 — 범위와 라벨만 갈아끼운다.
        if(sci>=0&&v.channels[sci].filter_active){
            Channel& sch=v.channels[sci];
            bool  det_ch = sch.det_on.load(std::memory_order_relaxed);
            float sig  =sch.sq_sig .load(std::memory_order_relaxed);
            bool  gopen=sch.sq_gate.load(std::memory_order_relaxed);
            const float SLIDER_W=160.0f, SLIDER_H=14.0f;
            ImVec2 sp=ImGui::GetCursorScreenPos();
            sp.y=ImGui::GetWindowPos().y+(TOPBAR_H-SLIDER_H)/2.0f;
            ImDrawList* bdl=ImGui::GetWindowDrawList();
            const float DB_MIN = det_ch ? DET_MARGIN_MIN_DB : -100.0f;
            const float DB_MAX = det_ch ? DET_MARGIN_MAX_DB :    0.0f;
            const float DB_RNG=std::max(1.0f,DB_MAX-DB_MIN);
            const float STEP   = det_ch ? 1.0f : 3.0f;   // 마진은 1dB 단위가 쓸모있다
            float thr_db=sch.sq_threshold.load(std::memory_order_relaxed);
            auto to_x=[&](float db)->float{
                float t=(db-DB_MIN)/DB_RNG; t=t<0?0:t>1?1:t;
                return sp.x+t*SLIDER_W;
            };
            bdl->AddRectFilled(ImVec2(sp.x,sp.y),ImVec2(sp.x+SLIDER_W,sp.y+SLIDER_H),IM_COL32(40,40,40,255),3);
            // 신호 게이지는 절대 dB(sq_sig) 기준이라 마진 축에는 의미가 없다.
            // detect 채널에서는 대신 설정된 마진만큼 바를 채우고, lock 중이면 밝게 칠한다.
            if(det_ch){
                float mw=to_x(thr_db)-sp.x;
                if(mw>0){
                    bool lk=sch.det_locked.load(std::memory_order_relaxed);
                    ImU32 mc=lk?IM_COL32(255,90,190,200):IM_COL32(120,60,110,150);
                    bdl->AddRectFilled(ImVec2(sp.x,sp.y),ImVec2(sp.x+mw,sp.y+SLIDER_H),mc,3);
                }
            } else {
                float sw=to_x(sig)-sp.x;
                if(sw>0){
                    ImU32 sc=gopen?IM_COL32(60,220,60,200):IM_COL32(40,110,40,150);
                    bdl->AddRectFilled(ImVec2(sp.x,sp.y),ImVec2(sp.x+sw,sp.y+SLIDER_H),sc,3);
                }
            }
            float tx=to_x(thr_db);
            bdl->AddLine(ImVec2(tx,sp.y),ImVec2(tx,sp.y+SLIDER_H),IM_COL32(255,220,0,230),2.5f);
            char lbl[24];
            if(det_ch) snprintf(lbl,sizeof(lbl),"DET:+%.0fdB",thr_db);
            else       snprintf(lbl,sizeof(lbl),"SQL:%.0fdB",thr_db);
            ImVec2 lsz=ImGui::CalcTextSize(lbl);
            bdl->AddText(ImVec2(sp.x+SLIDER_W/2-lsz.x/2,sp.y+(SLIDER_H-lsz.y)/2),IM_COL32(230,230,230,255),lbl);
            ImGui::SetCursorScreenPos(sp);
            ImGui::InvisibleButton("##sql",ImVec2(SLIDER_W,SLIDER_H));
            // detect 채널의 임계는 마진이라 자동 캘리브가 덮어쓰면 안 된다 → 항상 calibrated 유지.
            auto apply_thr=[&](float nthr){
                nthr=nthr<DB_MIN?DB_MIN:nthr>DB_MAX?DB_MAX:nthr;
                if(v.net_cli){ v.net_cli->cmd_set_sq_thresh(sci,nthr); return; }
                det_apply_sq_thresh(sch, nthr);
            };
            if(ImGui::IsItemHovered()){
                float wheel=ImGui::GetIO().MouseWheel;
                if(wheel!=0.0f) apply_thr(thr_db+(wheel>0?STEP:-STEP));
            }
            if(ImGui::IsItemActive()){
                // 드래그 중엔 1 dB 단위로 값이 바뀔 때만 송신 (HOST 가 매번 CH_SYNC 를 뿌린다)
                static float sq_drag_sent = 0.f;
                float mx=ImGui::GetIO().MousePos.x;
                float nthr=roundf(DB_MIN+((mx-sp.x)/SLIDER_W)*DB_RNG);
                nthr=nthr<DB_MIN?DB_MIN:nthr>DB_MAX?DB_MAX:nthr;
                if(ImGui::IsItemActivated() || nthr!=sq_drag_sent){
                    sq_drag_sent=nthr; apply_thr(nthr);
                }
            }
            ImGui::SetCursorScreenPos(ImVec2(sp.x+SLIDER_W+6,ImGui::GetCursorScreenPos().y));
            if(v.sel_snr_ok){
                char sb[24]; snprintf(sb,sizeof(sb),"SNR %.1f dB",v.sel_snr_db);
                ImVec2 ssz=ImGui::CalcTextSize(sb);
                float sx=sp.x+SLIDER_W+12;
                bdl->AddText(ImVec2(sx,sp.y+(SLIDER_H-ssz.y)/2),IM_COL32(0,255,0,255),sb);
                ImGui::SetCursorScreenPos(ImVec2(sx+ssz.x+6,ImGui::GetCursorScreenPos().y));
            }
        }

        // ── Center: station label (JOIN : name) ──
        {
            char mbuf[96];
            snprintf(mbuf, sizeof(mbuf), "JOIN : %s", v.station_name.c_str());
            ImVec2 msz = ImGui::CalcTextSize(mbuf);
            float mx = (disp_w - msz.x) * 0.5f;
            float my = (TOPBAR_H - ImGui::GetFontSize()) / 2.0f;
            dl->AddText(ImVec2(mx, my), IM_COL32(140,200,255,255), mbuf);
        }

        // ── Right side: Mission indicator (clickable) ────────────────────
        // REC/PAUSED/SCHED 인디케이터는 미션 모달의 Current Session 섹션으로 통합 이동.
        // 여기엔 미션 코드 또는 IDLE만 표시. 클릭 → 미션 모달 토글.
        {
            float rx  = disp_w - 8.0f;
            float ty2 = (TOPBAR_H - ImGui::GetFontSize()) / 2.0f;
            char mbuf[40]; ImU32 col;
            {
                std::lock_guard<std::mutex> lk(v.mission_mtx);
                if(v.mission_state == Mission::State::ACTIVE && v.mission_code[0]){
                    snprintf(mbuf, sizeof(mbuf), "  MISSION : %s  ", v.mission_code);
                    col = IM_COL32(255, 220, 0, 255);   // 노란색
                } else if(v.mission_state == Mission::State::CLOSING){
                    snprintf(mbuf, sizeof(mbuf), "  MISSION : CLOSING  ");
                    col = IM_COL32(255, 220, 0, 255);   // 노란색
                } else {
                    snprintf(mbuf, sizeof(mbuf), "  MISSION : IDLE  ");
                    col = IM_COL32(255, 220, 0, 255);   // 노란색
                }
            }
            ImVec2 msz = ImGui::CalcTextSize(mbuf);
            rx -= msz.x;
            ImVec2 mn(rx, 0), mx(rx + msz.x, TOPBAR_H);
            ImGui::SetCursorScreenPos(mn);
            ImGui::InvisibleButton("##mission_btn", ImVec2(msz.x, TOPBAR_H));
            if(ImGui::IsItemHovered())
                dl->AddRectFilled(mn, mx, IM_COL32(60, 60, 80, 180));
            dl->AddText(ImVec2(rx, ty2), col, mbuf);
            if(ImGui::IsItemClicked()){
                // 다른 overlay 활성이면 단순 토글 안 됨 (try_toggle은 아래 정의).
                bool other = v.eid_panel_open || v.log_panel_open ||
                             v.lwf_modal_open || v.sig_lib_panel_open;
                if(v.mission_modal_open){
                    v.mission_modal_open = false;       // 끄기는 항상 OK
                } else if(!other){
                    v.mission_modal_open = true;
                }
            }
        }
        ImGui::PopStyleVar(); // ItemSpacing
        }   // if(!v.ais_fullscreen) — 상단바 블록

        // ── Spectrum + Waterfall ──────────────────────────────────────────
        // ── 레이아웃 계산 ─────────────────────────────────────────────────
        float content_y=TOPBAR_H, content_h=disp_h-content_y-TOPBAR_H;
        const float div_h=14.0f, vdiv_w=8.0f;

        // ── Mutually-exclusive overlays: EID / LOG / DIGI / HIST ─────────
        // 한 번에 하나만 활성. 다른 게 켜져 있으면 새로 켜는 동작은 무시.
        // 끄기는 언제나 허용.
        auto any_other_overlay_open = [&](int self) -> bool {
            // self: 0=EID, 1=LOG, 3=HIST, 4=SIG_LIB, 5=MISSION, 6=ACARS
            if(self != 0 && v.eid_panel_open) return true;
            if(self != 1 && v.log_panel_open) return true;
            if(self != 3 && v.lwf_modal_open) return true;
            if(self != 4 && v.sig_lib_panel_open) return true;
            if(self != 5 && v.mission_modal_open) return true;
            if(self != 6 && v.demod_panel_open) return true;
            if(self != 7 && v.df_panel_open) return true;
            return false;
        };
        auto try_toggle = [&](int self, bool& flag){
            if(flag){ flag = false; return true; }            // 끄기는 항상 OK
            if(any_other_overlay_open(self)) return false;    // 다른 게 켜져있으면 무시
            flag = true; return true;
        };

        // viewer(SA/HIST/SIG_LIB)가 떠 있으면 글로벌 토글 핫키 중 L/M/B 는 무시.
        // E(SA) / H(HIST) 는 자기 자신 토글이므로 viewer 위에서도 켜기/끄기 가능.
        bool viewer_open_blocking = v.eid_panel_open || v.lwf_modal_open || v.sig_lib_panel_open || v.df_panel_open;

        // ── SA (Signal Analysis) 토글 — E 키 (viewer 위에서도 토글 가능) ──
        if(ImGui::IsKeyPressed(ImGuiKey_E, false) && !io.WantTextInput
           && !ImGui::IsAnyItemActive()){
            if(try_toggle(0, v.eid_panel_open) && v.eid_panel_open){
                if(!v.sa_temp_path.empty() &&
                   !v.eid_computing.load() && !v.eid_data_ready.load())
                    v.eid_start(v.sa_temp_path);
            }
        }
        // ── HIST (Long Waterfall) 토글 — H 키 (viewer 위에서도 토글 가능) ──
        if(ImGui::IsKeyPressed(ImGuiKey_H, false) && !io.WantTextInput
           && !ImGui::IsAnyItemActive()){
            try_toggle(3, v.lwf_modal_open);
        }
        // ── D 키 = DEMOD 모듈 패널 토글 (모듈 설치 시에만) ──────────────
        if(ImGui::IsKeyPressed(ImGuiKey_D, false) && !io.WantTextInput
           && !ImGui::IsAnyItemActive() && !bewe_modules().empty()){
            try_toggle(6, v.demod_panel_open);
        }
        // ── Signal Library 토글 (L키) — 새 오버레이 ────
        if(!viewer_open_blocking && ImGui::IsKeyPressed(ImGuiKey_L, false) && !io.WantTextInput){
            if(try_toggle(4, v.sig_lib_panel_open) && v.sig_lib_panel_open){
                v.sig_lib_dirty = true;
            }
        }
        // ── MISSION 토글 (M키) — 미션 모달 ────
        if(!viewer_open_blocking && ImGui::IsKeyPressed(ImGuiKey_M, false) && !io.WantTextInput){
            try_toggle(5, v.mission_modal_open);
        }
        // ── IQ 롤링 토글 (I키) — 상단바 IQ LED 클릭과 동일 동작.
        // 메인 스펙트럼/워터폴 화면에서만: 오버레이(SA/LOG/HIST/SIG_LIB/MISSION/DEMOD)가
        // 하나라도 떠 있거나 AIS 전체화면이면 무시. (self=-1 → 전부 검사)
        if(ImGui::IsKeyPressed(ImGuiKey_I, false) && !io.WantTextInput
           && !ImGui::IsAnyItemActive() && !v.ais_fullscreen
           && !any_other_overlay_open(-1)){
            v.toggle_tm_iq();
        }
        // ── BAND 토글 (B키) — SA overlay 열려있으면 baud-mode(노란 비트 구분선) 토글
        // viewer 떠 있는 동안엔 BAND 토글 무시 (사용자가 viewer 안에서 다른 글로벌 동작 방지)
        if(ImGui::IsKeyPressed(ImGuiKey_B, false) && !io.WantTextInput){
            if(v.eid_panel_open){
                v.eid_baud_mode = !v.eid_baud_mode;
                if(!v.eid_baud_mode){
                    // 끄면 이전 가이드라인(노란 비트 구분선) 초기화
                    v.eid_baud_s0 = -1; v.eid_baud_s1 = -1;
                    v.eid_baud_click = 0; v.eid_baud_drag = -1;
                    v.eid_baud_drag_band = false;
                }
            }
            else if(!viewer_open_blocking)
                v.band_show = !v.band_show;
        }

        // ── 우측 패널 계산 ────────────────────────────────────────────────
        // right_panel_ratio: 0=완전 닫힘(우측벽에 붙음), 1=전체폭
        // right_w: 우측 패널 실제 픽셀 폭
        float right_w = disp_w * v.right_panel_ratio;
        right_w = std::max(0.0f, std::min(disp_w - vdiv_w, right_w));
        bool right_visible = right_w > 2.0f;

        // 세로 구분선은 항상 표시: 우측 패널 왼쪽 경계
        float vdiv_x = disp_w - vdiv_w - right_w;
        vdiv_x = std::max(0.0f, vdiv_x);

        // 좌측 영역 폭
        float left_w = vdiv_x;
        bool left_visible = left_w > 2.0f;
        {
            v.render_visible.store(left_visible);
            // 수직바 왼쪽 끝이면 FFT 패킷을 큐에 넣지 않음 (트래픽 절약)
            if(v.net_cli)
                v.net_cli->fft_recv_enabled.store(left_visible);
        }

        // ── 가로 분할: 끝까지 허용 (0~1 풀레인지) ───────────────────────
        float sp_h = (content_h - div_h) * v.spectrum_height_ratio;
        float wf_h = content_h - div_h - sp_h;
        sp_h = std::max(0.0f, sp_h);
        wf_h = std::max(0.0f, wf_h);
        bool wf_visible = left_visible && wf_h > 1.0f;
        v.wf_area_visible.store(wf_visible);

        // ── 파워스펙트럼 ──────────────────────────────────────────────────
        if(left_visible && sp_h > 1.0f)
            v.draw_spectrum_area(dl, 0, content_y, left_w, sp_h);

        // ── AUTO DF: 스컬치가 열려 있는 동안 주기적으로 DF 요청 ───────────
        // 예전엔 "닫힘→열림" 순간(rise)만 봤다. 무전기처럼 끊겼다 이어지는 신호엔
        // 맞지만, 방송처럼 한 번 열리고 계속 열려 있는 신호는 최초 1회 뒤로 영영
        // 재트리거가 없다 — AUTO 를 켠 시점에 이미 열려 있었다면 아예 안 걸린다.
        // 그래서 rise 뿐 아니라 "열려 있음" 자체를 조건으로 두고, 쿨다운으로 주기를
        // 만든다. AUTO 를 막 켠 채널은 last_t 가 0 이라 다음 프레임에 바로 한 번 잰다.
        //
        // 엔진은 한 번에 한 채널만 재므로 경합하면 먼저 뜬 쪽이 이기고 나머지는
        // 버린다 (df_request_by_display_num 이 "already running" 으로 거절).
        if(v.df_link_state() != 0){
            float now_df = (float)ImGui::GetTime();
            for(int ci=0; ci<MAX_CHANNELS; ci++){
                if(!v.channels[ci].filter_active) continue;
                bool g = v.channels[ci].sq_gate.load();
                if(!g || !v.auto_df_on[ci]) continue;            // 열려 있는 동안만
                if(v.channels[ci].dem_paused.load()) continue;   // Holding = 가시대역 밖
                if(now_df - v.auto_df_last_t[ci] < FFTViewer::AUTO_DF_COOLDOWN_S) continue;
                v.auto_df_last_t[ci] = now_df;
                // from_auto=true — HOST 까지 따라가 결과를 채팅 방송에서 뺀다.
                // 자동분까지 방송하면 채널 10개 x 10초 쿨다운에서 최악 분당 60줄이
                // 모든 기지의 대화 로그를 덮는다.
                v.df_request_by_display_num(v.freq_sorted_display_num(ci), /*from_auto=*/true);
            }
        }

        // ── 가로 구분선 (항상 드래그 가능하도록 클램프) ──────────────────
        // div_y를 content_y+1 ~ content_y+content_h-div_h-1 사이로 클램프
        float div_y = content_y + sp_h;
        div_y = std::max(content_y + 1.0f, std::min(content_y + content_h - div_h - 1.0f, div_y));
        if(left_visible){
            dl->AddRectFilled(ImVec2(0,div_y),ImVec2(left_w,div_y+div_h),IM_COL32(50,50,50,255));
            dl->AddLine(ImVec2(0,div_y+div_h/2),ImVec2(left_w,div_y+div_h/2),IM_COL32(80,80,80,255),1);
        }
        // 가로 구분선 드래그: InvisibleButton 대신 수동 마우스 감지
        // (ratio=0 시 TopBar 경계 겹침 버그 방지)
        {
            ImVec2 mpos = ImGui::GetIO().MousePos;
            bool hdiv_hov = (mpos.x >= 0 && mpos.x <= left_w &&
                             mpos.y >= div_y && mpos.y <= div_y + div_h)
                            && !mouse_blocked;
            static bool hdiv_dragging = false;
            if(hdiv_hov && ImGui::IsMouseClicked(ImGuiMouseButton_Left))
                hdiv_dragging = true;
            if(!ImGui::IsMouseDown(ImGuiMouseButton_Left))
                hdiv_dragging = false;
            if(hdiv_dragging){
                v.spectrum_height_ratio += io.MouseDelta.y / content_h;
                v.spectrum_height_ratio = std::max(0.0f, std::min(1.0f, v.spectrum_height_ratio));
                ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeNS);
            } else if(hdiv_hov){
                ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeNS);
            }
            // 더미 버튼 (ImGui 레이아웃 커서 유지용)
            ImGui::SetCursorScreenPos(ImVec2(0, div_y));
            ImGui::InvisibleButton("hdiv", ImVec2(std::max(left_w,1.0f), div_h));
        }

        // ── 워터폴 ───────────────────────────────────────────────────────
        if(wf_visible)
            v.draw_waterfall_area(dl, 0, div_y+div_h, left_w, wf_h);
        else if(left_visible && wf_h > 0)
            dl->AddRectFilled(ImVec2(0,div_y+div_h),ImVec2(left_w,div_y+div_h+wf_h),IM_COL32(10,10,10,255));

        // ── 세로 구분선 (항상 표시) ───────────────────────────────────────
        dl->AddRectFilled(ImVec2(vdiv_x,content_y),ImVec2(vdiv_x+vdiv_w,content_y+content_h),IM_COL32(50,50,50,255));
        dl->AddLine(ImVec2(vdiv_x+vdiv_w/2,content_y),ImVec2(vdiv_x+vdiv_w/2,content_y+content_h),IM_COL32(80,80,80,255),1);
        // 세로 구분선 드래그: 수동 마우스 감지 (빠른 드래그에서 InvisibleButton 놓침 방지)
        // vdiv_dragging 은 STATUS 창 생성부에서도 봐야 해서 바깥 스코프에 둔다 —
        // 드래그로 구분선을 오른쪽(패널을 좁히는 방향)으로 밀면 커서가 직전 프레임의
        // STATUS 창 영역으로 들어가고, 그 창이 마우스를 캡처해 드래그가 끊긴다.
        static bool vdiv_dragging = false;
        {
            ImVec2 mpos2 = io.MousePos;
            bool vdiv_hov = (mpos2.x >= vdiv_x && mpos2.x <= vdiv_x + vdiv_w &&
                             mpos2.y >= content_y && mpos2.y <= content_y + content_h)
                            && !mouse_blocked;
            if(vdiv_hov && !mouse_blocked && ImGui::IsMouseClicked(ImGuiMouseButton_Left))
                vdiv_dragging = true;
            // 일단 잡았으면 버튼을 놓을 때까지만 끈다. mouse_blocked 로 끊으면 안 된다 —
            // 패널을 좁히는 방향으로 밀면 커서가 STATUS 창(##stat_panel) 위로 올라가고,
            // float_win_capturing_mouse() 가 true 가 되어 드래그가 몇 픽셀마다 끊긴다.
            if(!ImGui::IsMouseDown(ImGuiMouseButton_Left))
                vdiv_dragging = false;
            if(vdiv_dragging){
                v.right_panel_ratio -= io.MouseDelta.x / disp_w;
                v.right_panel_ratio = std::max(0.0f, std::min(1.0f, v.right_panel_ratio));
                // 드래그 중 실시간으로 열린 상태의 너비를 기억 (닫힘 상태 제외)
                if(v.right_panel_ratio > 0.01f) right_panel_saved_ratio = v.right_panel_ratio;
                ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW);
            } else if(vdiv_hov){
                ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW);
            }
            // 더미 버튼 (ImGui 레이아웃 커서 유지용)
            ImGui::SetCursorScreenPos(ImVec2(vdiv_x, content_y));
            ImGui::InvisibleButton("vdiv", ImVec2(vdiv_w, content_h));
        }

        // ── 우측 패널 ─────────────────────────────────────────────────────
        // 전체영역 오버레이 활성 시엔 STATUS 렌더·입력 격리 (상태 right_panel_ratio는 유지).
        static bool prev_right_visible_outer = false;
        if(!right_visible) prev_right_visible_outer = false;
        if(right_visible && !fs_overlay_active){
            float rpx  = vdiv_x + vdiv_w;
            float rp_content_y = content_y;
            float rp_content_h = content_h;

            // 패널이 열릴 때: 마지막 활성 탭 복원 (없으면 STATUS)
            if(!prev_right_visible_outer){
                if(!stat_open)
                    stat_open = true;
            }
            prev_right_visible_outer = true;

            // ── SA 픽셀 준비되면 GL 업로드 ──────────────────────────────
            if(v.sa_pixel_ready.load()) v.sa_upload_texture();

            // 공통: 시스템 상태 + 안테나 렌더링 (STATUS에서 호출)
            auto draw_system_status = [&](FFTViewer& vv, const char* tag){
                // Receiver : SDR 이름 [온도°C]
                const char* sdr_name = "Unknown";
                uint8_t sdr_t = 0;
                if(vv.net_cli){
                    uint8_t rh = vv.net_cli->remote_hw.load();
                    sdr_name = (rh == 0) ? "BladeRF 2.0 micro xA9" :
                               (rh == 2) ? "ADALM-Pluto" :
                               (rh == 3) ? "KrakenSDR" : "RTL-SDR v4";
                    sdr_t = vv.net_cli->remote_sdr_temp_c.load();
                }
                ImGui::PushID(tag);
                char rx_lbl[128];
                snprintf(rx_lbl, sizeof(rx_lbl), "Receiver : %s [%d\xC2\xB0""C]", sdr_name, (int)sdr_t);
                ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.4f,0.85f,1.f,1.f));
                    // JOIN: HOST에 SDR 종류 변경 명령 전송
                    ImGui::PushStyleColor(ImGuiCol_HeaderHovered, ImVec4(0,0,0,0));
                    ImGui::PushStyleColor(ImGuiCol_Header,        ImVec4(0,0,0,0));
                    if(ImGui::Selectable(rx_lbl, false, 0, ImVec2(320,0))){
                        ImGui::OpenPopup("##rx_pop_join");
                    }
                    ImGui::PopStyleColor(2);
                    if(ImGui::BeginPopup("##rx_pop_join")){
                        struct Opt { const char* nm; const char* pretty; uint8_t hw; };
                        static const Opt opts[] = {
                            {"bladerf", "BladeRF 2.0 micro xA9", 0},
                            {"pluto",   "ADALM-Pluto",           2},
                            {"rtlsdr",  "RTL-SDR v4",            1},
                        };
                        uint8_t cur_hw = vv.net_cli ? vv.net_cli->remote_hw.load() : 255;
                        for(auto& o : opts){
                            bool cur = (cur_hw == o.hw);
                            if(ImGui::Selectable(o.pretty, cur) && !cur){
                                if(vv.net_cli) vv.net_cli->cmd_set_hw(o.nm);
                            }
                        }
                        ImGui::EndPopup();
                    }
                ImGui::PopStyleColor();
                ImGui::PopID();

                // Antenna : 편집 가능 (HOST 직접, JOIN은 SET_ANTENNA cmd)
                {
                    ImGui::TextUnformatted("Antenna :"); ImGui::SameLine();
                    char cur[32] = {};
                    if(vv.net_cli){
                        std::lock_guard<std::mutex> lk(vv.net_cli->remote_antenna_mtx);
                        memcpy(cur, vv.net_cli->remote_antenna, 32);
                    } else {
                        memcpy(cur, vv.host_antenna, 32);
                    }
                    // 편집 상태: 탭/패널당 고유한 키 (현재는 STATUS만)
                    static std::string s_edit_tag;    // 현재 편집 중인 tag
                    static char        s_edit_buf[32];
                    bool editing_here = (s_edit_tag == tag);
                    ImGui::PushID(tag);
                    if(!editing_here){
                        // 클릭 가능 라벨
                        ImGui::PushStyleColor(ImGuiCol_HeaderHovered, ImVec4(0,0,0,0));
                        ImGui::PushStyleColor(ImGuiCol_Header,        ImVec4(0,0,0,0));
                        bool ant_clicked = ImGui::Selectable(cur[0] ? cur : " ",
                                             false, 0, ImVec2(320,0));
                        ImGui::PopStyleColor(2);
                        if(ant_clicked){
                            s_edit_tag = tag;
                            memcpy(s_edit_buf, cur, 32);
                            s_edit_buf[31] = '\0';
                        }
                    } else {
                        ImGui::SetNextItemWidth(320);
                        ImGui::SetKeyboardFocusHere();
                        bool enter = ImGui::InputText("##antenna_edit", s_edit_buf, sizeof(s_edit_buf),
                            ImGuiInputTextFlags_EnterReturnsTrue|ImGuiInputTextFlags_AutoSelectAll);
                        bool lost  = !ImGui::IsItemActive() && !ImGui::IsItemHovered();
                        if(enter || (lost && !ImGui::IsItemActive())){
                            s_edit_buf[sizeof(s_edit_buf)-1] = '\0';
                            if(vv.net_cli){
                                vv.net_cli->cmd_set_antenna(s_edit_buf);
                            } else {
                                strncpy(vv.host_antenna, s_edit_buf, sizeof(vv.host_antenna)-1);
                                vv.host_antenna[sizeof(vv.host_antenna)-1] = '\0';
                            }
                            s_edit_tag.clear();
                        }
                        if(ImGui::IsKeyPressed(ImGuiKey_Escape)) s_edit_tag.clear();
                    }
                    ImGui::PopID();
                }

                // Freq / Sample Rate
                {
                    double cf_mhz = vv.net_cli ? (double)vv.net_cli->remote_cf_mhz.load()
                                              : vv.header.center_frequency/1e6;
                    double sr_mhz = vv.net_cli ? vv.net_cli->remote_sr.load()/1e6
                                              : vv.header.sample_rate/1e6;
                    ImGui::Text("Freq : %.4fMHz  Sample Rate : %.3fMSPS", cf_mhz, sr_mhz);
                }
                // 상행 회선 — 이동 기지는 LTE 가 끊기면 WiFi 로 넘어간다. 지금 어느
                // 경로인지가 운용자가 바로 알아야 하는 값이라 여기에 둔다. 세기를
                // 주지 않는 회선(WiFi·유선)은 막대 없이 종류만 적는다.
                {
                    uint8_t uk = vv.net_cli ? vv.net_cli->remote_uplink_kind.load()
                                            : vv.sysmon_uplink_kind.load();
                    uint8_t ub = vv.net_cli ? vv.net_cli->remote_uplink_bars.load()
                                            : vv.sysmon_uplink_bars.load();
                    if(uk){
                        const char* kn = (uk==1) ? "LTE" : (uk==2) ? "WiFi" : "Wired";
                        if(ub <= 5){
                            char bars[16] = {};
                            for(int i=0;i<5;i++) bars[i] = (i < ub) ? '|' : '.';
                            ImVec4 c = (ub >= 4) ? ImVec4(0.55f,0.85f,0.55f,1.0f)
                                     : (ub >= 2) ? ImVec4(0.90f,0.80f,0.35f,1.0f)
                                                 : ImVec4(0.90f,0.45f,0.45f,1.0f);
                            ImGui::Text("Link : %s", kn);
                            ImGui::SameLine(0, 0);
                            ImGui::TextColored(c, "  [%s]", bars);
                        } else {
                            ImGui::Text("Link : %s", kn);
                        }
                    }
                }
                // 레이트 표기: 1000KB/s 미만 → ###.##KB/s, 이상 → ##.##MB/s
                auto fmt_rate = [](char* buf, size_t n, float kbps){
                    if(!(kbps > 0.f)) kbps = 0.f;   // 음수/NaN 방어
                    if(kbps >= 1000.f) snprintf(buf, n, "%.2fMB/s", kbps / 1024.f);
                    else               snprintf(buf, n, "%.2fKB/s", kbps);
                };
                char rbuf[32], bbuf[24];
                // 전원 표기: 배터리가 있으면 충·방전 구분 없이 "Bat : n%".
                // UPS 는 붙어 있는데 게이지가 무응답(254)이면 "Bat : UPS ERR".
                // 배터리 자체가 없는 머신(255)은 아무것도 표시하지 않는다.
                auto fmt_bat = [](char* buf, size_t n, int bat){
                    if(bat <= 100)      snprintf(buf, n, "Bat : %d%%",  bat);
                    else if(bat == 254) snprintf(buf, n, "Bat : UPS ERR");
                    else                buf[0] = '\0';
                };
                // HOST/JOIN 두 줄의 열을 픽셀 위치로 고정한다. 본문 폰트가 가변폭이라
                // 공백 패딩으로는 자릿수(7% ↔ 26%)가 바뀔 때마다 뒤 항목이 밀린다.
                // 각 열 폭은 최악 문자열을 CalcTextSize 로 재서 잡는다.
                // 레이트 라벨은 UP/DN 두 글자로 맞춰 두 줄의 값 시작점이 저절로 같다.
                const float col_gap = ImGui::CalcTextSize("  ").x;
                const float w_cpu   = ImGui::CalcTextSize("CPU : 100% [100\xC2\xB0""C]").x;
                const float w_rte   = ImGui::CalcTextSize("UP : 999.99KB/s").x;
                const float col_cpu = ImGui::CalcTextSize("HOST |").x + col_gap;
                const float col_rte = col_cpu + w_cpu + col_gap;
                const float col_bat = col_rte + w_rte + col_gap;
                auto status_row = [&](const char* who, int cpu, int ct,
                                      const char* rate_label, const char* rate, const char* bat){
                    ImGui::TextUnformatted(who);
                    ImGui::SameLine(col_cpu); ImGui::Text("CPU : %d%% [%d\xC2\xB0""C]", cpu, ct);
                    ImGui::SameLine(col_rte); ImGui::Text("%s : %s", rate_label, rate);
                    if(bat && bat[0]){ ImGui::SameLine(col_bat); ImGui::TextUnformatted(bat); }
                };
                // HOST CPU/Upload/전원
                // Upload = 그 HOST 가 Central 로 올리는 업로드량.
                //   HOST 창: 자기 CentralClient tx 레이트(net_up_kbps).
                //   JOIN 창: 원격 HOST 가 heartbeat 로 보내온 값(remote_host_up_x100).
                if(vv.net_cli){
                    fmt_rate(rbuf, sizeof(rbuf), vv.net_cli->remote_host_up_x100.load() / 100.0f);
                    fmt_bat(bbuf, sizeof(bbuf), vv.net_cli->remote_host_bat.load());
                    status_row("HOST |", vv.net_cli->remote_host_cpu.load(),
                               vv.net_cli->remote_host_cpu_temp.load(),
                               "UP", rbuf, bbuf);
                } else {
                    fmt_rate(rbuf, sizeof(rbuf), vv.net_up_kbps.load());
                    fmt_bat(bbuf, sizeof(bbuf), vv.sysmon_bat.load());
                    status_row("HOST |", (int)vv.sysmon_cpu, vv.sysmon_cpu_temp_c.load(),
                               "UP", rbuf, bbuf);
                }
                // JOIN Download = 이 창이 접속한 그 기지 하나로부터 받는 양 (창별 독립, 합산 아님)
                if(vv.net_cli){
                    fmt_rate(rbuf, sizeof(rbuf), vv.net_down_kbps.load());
                    status_row("JOIN |", (int)vv.sysmon_cpu, vv.sysmon_cpu_temp_c.load(),
                               "DN", rbuf, nullptr);
                }
            };

            // ── 패널 콘텐츠 영역 ─────────────────────────────────────────
            dl->AddRectFilled(ImVec2(rpx,rp_content_y),ImVec2(disp_w,content_y+content_h),IM_COL32(12,12,15,255));

            // ── 파일 스캔 (STAT/ARCHIVE 공통) ─────────────────────────────
            static float arch_scan_timer = 99.0f;
            static std::unordered_map<std::string,std::string> fsz_cache;
            {
                arch_scan_timer += io.DeltaTime;
                if(g_arch_rescan.load()){ arch_scan_timer = 99.f; g_arch_rescan.store(false); fsz_cache.clear(); }
                if(arch_scan_timer >= 1.0f){
                    arch_scan_timer = 0.0f;

                    auto scan_dir = [](const std::string& dir, std::vector<std::string>& out,
                                       std::unordered_map<std::string,std::string>& szc){
                        out.clear();
                        DIR* d = opendir(dir.c_str());
                        if(!d) return;
                        struct dirent* ent;
                        struct { time_t mt; off_t sz; std::string name; } e;
                        std::vector<decltype(e)> tmp;
                        while((ent=readdir(d))!=nullptr){
                            const char* n = ent->d_name;
                            size_t nl = strlen(n);
                            if(nl>4 && strcmp(n+nl-4,".wav")==0){
                                struct stat st{};
                                std::string fp = dir + "/" + n;
                                stat(fp.c_str(), &st);
                                tmp.push_back({st.st_mtime, st.st_size, n});
                            }
                        }
                        closedir(d);
                        std::sort(tmp.begin(),tmp.end(),[](const auto& a,const auto& b){
                            return a.mt > b.mt;
                        });
                        out.reserve(tmp.size());
                        for(auto& p : tmp){
                            char buf[32];
                            double sz=(double)p.sz;
                            // 통일 형식 (IQ/DEMOD 영역 동일): "%.1f MB"
                            if(sz>=1024.0*1024.0*1024.0)      snprintf(buf,sizeof(buf),"%.1f GB",sz/(1024.0*1024.0*1024.0));
                            else if(sz>=1024.0*1024.0)         snprintf(buf,sizeof(buf),"%.1f MB",sz/(1024.0*1024.0));
                            else if(sz>=1024.0)                snprintf(buf,sizeof(buf),"%.1f KB",sz/1024.0);
                            else                                snprintf(buf,sizeof(buf),"%d B",(int)sz);
                            szc[p.name] = buf;
                            out.push_back(std::move(p.name));
                        }
                    };

                    scan_dir(BEWEPaths::record_iq_dir(),    rec_iq_files,    fsz_cache);
                    scan_dir(BEWEPaths::record_audio_dir(), rec_audio_files, fsz_cache);
                }
            }

            // ── STAT 패널 ─────────────────────────────────────────────────
            // 미션 모달이 떠도 STATUS 패널은 그대로 그림 (모달이 자체적으로 위에 올라옴).
            if(stat_open){
                float px=rpx, py=rp_content_y, pw=disp_w-rpx, ph=rp_content_h;
                ImGui::SetNextWindowPos(ImVec2(px,py));
                ImGui::SetNextWindowSize(ImVec2(pw,ph));
                ImGui::SetNextWindowBgAlpha(0.0f);
                ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(8,8));
                ImGui::PushStyleColor(ImGuiCol_WindowBg, ImVec4(0,0,0,0));
                ImGui::Begin("##stat_panel", nullptr,
                    ImGuiWindowFlags_NoTitleBar|ImGuiWindowFlags_NoResize|
                    ImGuiWindowFlags_NoMove|ImGuiWindowFlags_NoScrollbar|
                    ImGuiWindowFlags_NoDecoration|
                    (vdiv_dragging ? ImGuiWindowFlags_NoInputs : 0));

                {
                    ImGui::BeginChild("##link_scroll", ImVec2(0,0), false,
                        ImGuiWindowFlags_HorizontalScrollbar);

                    // ── System Status (Operators 위) ──────────────────────
                    ImGui::SetNextItemOpen(true, ImGuiCond_Once);
                    if(ImGui::CollapsingHeader("System Status##status")){
                        ImGui::Indent(8.f);
                        draw_system_status(v, "status");
                        ImGui::Unindent(8.f);
                    }
                    ImGui::Spacing();

                    // ── Operators ────────────────────────────────────────
                    ImGui::SetNextItemOpen(true, ImGuiCond_Once);
                    if(ImGui::CollapsingHeader("Operators")){
                        ImGui::Indent(8.f);
                        {
                            // HOST/JOIN 통합 표시 (index=0: HOST, index>=1: JOIN)
                            auto draw_op_entry = [&](const OpEntry& op){
                                bool is_host = (op.index == 0);
                                const char* badge = is_host ? "[HOST]" : "[JOIN]";
                                ImVec4 col = is_host ? ImVec4(0.4f,0.85f,1.f,1.f)
                                                     : ImVec4(0.7f,0.92f,0.7f,1.f);
                                ImGui::TextColored(col, "%s %s  [Tier%d]",
                                    badge, op.name, op.tier);
                            };
                            if(v.net_cli){
                                std::lock_guard<std::mutex> lk(v.net_cli->op_mtx);
                                if(v.net_cli->op_list.count==0){
                                    // Fallback: op_list still in flight after connect.
                                    // Show what we know locally so the panel isn't empty.
                                    ImGui::TextColored(ImVec4(0.7f,0.92f,0.7f,1.f),
                                        "[JOIN] %s  [Tier%d]",
                                        login_get_id(), login_get_tier());
                                    if(!v.station_name.empty())
                                        ImGui::TextDisabled("  station: %s", v.station_name.c_str());
                                    ImGui::TextDisabled("  (waiting for op-list from host)");
                                } else
                                    for(int oi=0;oi<(int)v.net_cli->op_list.count;oi++)
                                        draw_op_entry(v.net_cli->op_list.ops[oi]);
                            }
                        }
                        ImGui::Unindent(8.f);
                    }
                    ImGui::Spacing();

                    // ── Active Channels / Holding Channels 공통 렌더링 ───
                    auto set_local_out = [&](int ci, int lco){
                        int prev = v.local_ch_out[ci];
                        v.local_ch_out[ci] = lco;
                        if(v.net_cli){
                            bool now_mute=(lco==3), was_mute=(prev==3);
                            if(now_mute&&!was_mute) v.net_cli->cmd_toggle_recv(ci,false);
                            else if(!now_mute&&was_mute) v.net_cli->cmd_toggle_recv(ci,true);
                        }
                    };
                    // 한 채널 행 렌더링 — return true면 이 채널은 delete/skip 처리되어 다음으로
                    auto render_channel_row = [&](int ci, bool is_holding) -> void {
                        Channel& ch = v.channels[ci];

                            float cf_mhz=(ch.s+ch.e)/2.0f;
                            float bw_khz=(ch.e-ch.s)*1000.0f;
                            // 디코더 활성이면 mode 무관 'DEMOD'/보라 우선
                            bool has_dec = !is_holding && bewe_mod_ch_decode_on(v.remote_mode, ci);
                            // Detect: 감시 중이면 'DET', 신호를 잡으면 그때의 실제 모드(AM/FM) 표시
                            bool det_locked = !is_holding && ch.det_locked.load();

                            // ── 채널 색상 (draw_all_channels와 동일) ──────
                            bool is_arec = !is_holding && ch.audio_rec_on.load();
                            bool is_irec = !is_holding && (v.rec_on.load()&&ci==v.rec_ch);
                            bool dem = !is_holding && (has_dec || ch.mode!=Channel::DM_NONE);
                            bool gate = !is_holding && ch.sq_gate.load();

                            ImU32 mode_col;
                            if(is_holding)
                                mode_col=IM_COL32(120,120,140,255); // Holding: 어두운 회색
                            else if(is_irec||is_arec)
                                mode_col=IM_COL32(255,60,60,255);
                            else if(det_locked)
                                mode_col=IM_COL32(255,90,190,255);  // Detect 검출 중: 핑크 (스펙트럼과 동일)
                            else if(has_dec)
                                mode_col=IM_COL32(180,80,255,255);  // 디코더 활성(DEMOD): 보라 — mode 무관 우선
                            else if(!dem||ch.mode==Channel::DM_NONE)
                                mode_col=IM_COL32(160,160,160,255);
                            else if(ch.mode==Channel::DM_AM)
                                mode_col=IM_COL32(80,200,255,255);
                            else if(ch.mode==Channel::DM_FM)
                                mode_col=IM_COL32(255,220,50,255);
                            else
                                mode_col=IM_COL32(180,80,255,255);

                            // 게이트 닫힌 시점 추적
                            float now_t=(float)ImGui::GetTime();
                            if(ch.sq_gate_prev && !gate)
                                ch.sq_last_close_t=now_t;
                            ch.sq_gate_prev=gate;
                            bool recently_active=gate || (now_t-ch.sq_last_close_t<3.0f);

                            // 스컬치 게이트: 열리면 밝게, 최근 활동이면 75%, 비활성이면 55%
                            float bright = gate ? 1.0f : (recently_active ? 0.8f : 0.55f);
                            float alpha = gate ? 1.0f : (recently_active ? 0.95f : 0.85f);
                            ImVec4 tc_v=ImVec4(
                                ((mode_col>>IM_COL32_R_SHIFT)&0xFF)/255.f*bright,
                                ((mode_col>>IM_COL32_G_SHIFT)&0xFF)/255.f*bright,
                                ((mode_col>>IM_COL32_B_SHIFT)&0xFF)/255.f*bright, alpha);

                            // 최근 활동 배경 하이라이트
                            if(recently_active && dem && !ch.selected){
                                ImVec2 cp=ImGui::GetCursorScreenPos();
                                float rw=ImGui::GetContentRegionAvail().x;
                                ImGui::GetWindowDrawList()->AddRectFilled(
                                    ImVec2(cp.x-4,cp.y-1),
                                    ImVec2(cp.x+rw,cp.y+ImGui::GetTextLineHeight()+2),
                                    IM_COL32(
                                        (uint8_t)(((mode_col>>IM_COL32_R_SHIFT)&0xFF)*0.15f),
                                        (uint8_t)(((mode_col>>IM_COL32_G_SHIFT)&0xFF)*0.15f),
                                        (uint8_t)(((mode_col>>IM_COL32_B_SHIFT)&0xFF)*0.15f),120));
                                ImGui::GetWindowDrawList()->AddLine(
                                    ImVec2(cp.x-4,cp.y-1),
                                    ImVec2(cp.x-4,cp.y+ImGui::GetTextLineHeight()+2),
                                    mode_col, 2.0f);
                            }

                            // 선택 강조 배경
                            if(ch.selected){
                                ImVec2 cp=ImGui::GetCursorScreenPos();
                                float rw=ImGui::GetContentRegionAvail().x;
                                ImGui::GetWindowDrawList()->AddRectFilled(
                                    ImVec2(cp.x-4,cp.y-1),
                                    ImVec2(cp.x+rw,cp.y+ImGui::GetTextLineHeight()+2),
                                    IM_COL32(
                                        (uint8_t)(((mode_col>>IM_COL32_R_SHIFT)&0xFF)*0.25f),
                                        (uint8_t)(((mode_col>>IM_COL32_G_SHIFT)&0xFF)*0.25f),
                                        (uint8_t)(((mode_col>>IM_COL32_B_SHIFT)&0xFF)*0.25f),180));
                                // 왼쪽 세로줄 (두꺼운 강조)
                                ImGui::GetWindowDrawList()->AddLine(
                                    ImVec2(cp.x-4,cp.y-1),
                                    ImVec2(cp.x-4,cp.y+ImGui::GetTextLineHeight()+2),
                                    mode_col, recently_active?3.0f:1.5f);
                            }

                            // 텍스트 (고정폭 정렬)
                            char label[96];
                            int dn=v.freq_sorted_display_num(ci);
                            // 모드는 아래 AM/FM/DET 버튼이 보여주므로 라벨에서 뺐다.
                            // (상태 색·볼드는 그대로라 어느 채널이 도는지는 여전히 보인다.)
                            snprintf(label,sizeof(label),
                                "[%2d] %10.3f MHz %6.0fkHz",
                                dn,cf_mhz,bw_khz);
                            ImGui::PushID(ci*1000+700);
                            ImGui::PushStyleColor(ImGuiCol_Text,tc_v);
                            // gate open 또는 최근 활동이면 볼드 효과 (1px offset)
                            if(recently_active && dem){
                                ImVec2 cp2=ImGui::GetCursorScreenPos();
                                ImGui::GetWindowDrawList()->AddText(
                                    ImVec2(cp2.x+1,cp2.y),
                                    IM_COL32((uint8_t)(tc_v.x*255*0.4f),
                                             (uint8_t)(tc_v.y*255*0.4f),
                                             (uint8_t)(tc_v.z*255*0.4f),100), label);
                            }
                            ImGui::TextUnformatted(label);
                            ImGui::PopStyleColor();

                            // 클릭 상호작용
                            if(ImGui::IsItemHovered()){
                                // Owner/Listener 툴팁 (비뮤트 멤버만, HOST/JOIN 동기화)
                                {
                                    char tip[512]; int tp=0;
                                    const char* ow = ch.owner[0] ? ch.owner : "?";
                                    tp += snprintf(tip+tp,sizeof(tip)-tp,"Owner: %s\nListener:",ow);
                                    // JOIN은 srv_audio_mask (서버 전체 마스크) 사용
                                    uint32_t mask = v.net_cli
                                        ? v.srv_audio_mask[ci]
                                        : ch.audio_mask.load();
                                    bool any_listener = false;
                                    if(v.net_cli){
                                        // JOIN: op_list에 HOST(index=0)와 JOINs 모두 포함
                                        std::lock_guard<std::mutex> lk2(v.net_cli->op_mtx);
                                        for(int oi=0;oi<(int)v.net_cli->op_list.count;oi++){
                                            auto& op=v.net_cli->op_list.ops[oi];
                                            if(mask & (1u<<op.index)){
                                                tp+=snprintf(tip+tp,sizeof(tip)-tp,"%s%s",any_listener?", ":"",op.name);
                                                any_listener=true;
                                            }
                                        }
                                    }
                                    if(!any_listener) tp+=snprintf(tip+tp,sizeof(tip)-tp," (none)");
                                    ImGui::SetTooltip("%s",tip);
                                }
                                auto delete_ch = [&](){
                                    if(v.channels[ci].audio_rec_on.load()) v.stop_join_audio_rec(ci);
                                    if(v.net_cli) v.net_cli->cmd_delete_ch(ci);
                                    v.channels[ci].reset_slot();
                                    if(v.net_cli) v.net_cli->audio[ci].clear();
                                    v.local_ch_out[ci]=1;
                                    v.ch_created_by_me[ci] = false; v.ch_pending_create[ci] = false;
                                    v.auto_df_on[ci] = false; v.auto_df_last_t[ci] = 0.f;
                                    if(v.selected_ch==ci) v.selected_ch=-1;
                                };
                                if(ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left)){
                                    delete_ch();
                                } else if(ImGui::IsMouseClicked(ImGuiMouseButton_Left)){
                                    if(v.selected_ch>=0) v.channels[v.selected_ch].selected=false;
                                    v.selected_ch=ci; v.channels[ci].selected=true;
                                }
                            }
                            // Del 키 (선택된 채널) — 모달 오버레이(HIST/EID/LOG/LIB) 떠있으면 차단.
                            // STATUS 사이드 패널은 비모달이라 평소 동작하되, 모달이 위에 있으면 그 창 단축키가 우선.
                            if(ch.selected && main_kbd_active && ImGui::IsKeyPressed(ImGuiKey_Delete,false)){
                                if(v.channels[ci].audio_rec_on.load()) v.stop_join_audio_rec(ci);
                                if(v.net_cli) v.net_cli->cmd_delete_ch(ci);
                                v.channels[ci].reset_slot();
                                if(v.net_cli) v.net_cli->audio[ci].clear();
                                v.local_ch_out[ci]=1;
                                v.ch_created_by_me[ci] = false; v.ch_pending_create[ci] = false;
                                v.auto_df_on[ci] = false; v.auto_df_last_t[ci] = 0.f;
                                if(v.selected_ch==ci) v.selected_ch=-1;
                                ImGui::PopID();
                                return;
                            }

                            // L/L+R/R/M 버튼
                            ImGui::SameLine(0,8);
                            int lco=v.local_ch_out[ci];
                            const char* lbl_out[4]={"L","L+R","R","M"};
                            for(int bi=0;bi<4;bi++){
                                bool active=(lco==bi);
                                if(active) ImGui::PushStyleColor(ImGuiCol_Button,
                                    bi==3?ImVec4(0.6f,0.1f,0.1f,1.f):ImVec4(0.1f,0.55f,0.1f,1.f));
                                if(ImGui::SmallButton(lbl_out[bi])) set_local_out(ci,bi);
                                if(active) ImGui::PopStyleColor();
                                if(bi<3) ImGui::SameLine(0,2);
                            }

                            // AUTO DF — 이 기지가 DF 를 못 하면 M(뮤트)과 같은 빨강으로
                            // 잠근다. 가능하면 끈 상태는 기본색, 켠 상태는 L+R 과 같은 초록.
                            {
                                ImGui::SameLine(0,6);
                                bool df_ok = v.df_link_state() != 0;
                                bool on    = df_ok && v.auto_df_on[ci];
                                if(!df_ok)   ImGui::PushStyleColor(ImGuiCol_Button,ImVec4(0.6f,0.1f,0.1f,1.f));
                                else if(on)  ImGui::PushStyleColor(ImGuiCol_Button,ImVec4(0.1f,0.55f,0.1f,1.f));
                                if(ImGui::SmallButton("AUTO DF") && df_ok){
                                    v.auto_df_on[ci] = !v.auto_df_on[ci];
                                    // 켜는 순간 쿨다운을 비워 둔다 — 그 채널이 이미
                                    // 열려 있으면 다음 프레임에 곧바로 한 번 잰다.
                                    // (안 그러면 다음 쿨다운 만료까지 아무 일도 없어
                                    //  버튼이 안 먹은 것처럼 보인다.)
                                    if(v.auto_df_on[ci]) v.auto_df_last_t[ci] = 0.f;
                                }
                                if(!df_ok || on) ImGui::PopStyleColor();
                            }

                            // AM / FM / DET — L/L+R/R/M 과 같은 방식 (현재 선택만 초록).
                            // 같은 버튼을 다시 누르면 해제(복조 없음)다. DET 는 모드가
                            // 아니라 "무엇을 복조할지 스스로 찾는" 상태라 별개 축으로 둔다.
                            {
                                ImGui::SameLine(0,6);
                                const bool det_on = ch.det_on.load();
                                auto set_mode_btn = [&](Channel::DemodMode m){
                                    if(det_on){   // 탐지 중이면 먼저 해제해야 모드가 고정된다
                                        if(v.net_cli) v.net_cli->cmd_set_ch_detect(ci, false);
                                    }
                                    const int nm = (ch.mode == m) ? 0 : (int)m;   // 재클릭 = 해제
                                    if(v.net_cli) v.net_cli->cmd_set_ch_mode(ci, nm);
                                };
                                struct { const char* lbl; Channel::DemodMode m; } mb[2] = {
                                    {"AM", Channel::DM_AM}, {"FM", Channel::DM_FM} };
                                for(int bi=0; bi<2; bi++){
                                    const bool act = !det_on && (ch.mode == mb[bi].m);
                                    if(act) ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.1f,0.55f,0.1f,1.f));
                                    if(ImGui::SmallButton(mb[bi].lbl)) set_mode_btn(mb[bi].m);
                                    if(act) ImGui::PopStyleColor();
                                    ImGui::SameLine(0,2);
                                }
                                // DET: 무장하면 보라 (스펙트럼/DEMOD 창의 DETECT 와 같은 색)
                                if(det_on) ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.45f,0.2f,0.7f,1.f));
                                if(ImGui::SmallButton("DET")){
                                    const bool on2 = !det_on;
                                    if(v.net_cli) v.net_cli->cmd_set_ch_detect(ci, on2);
                                }
                                if(det_on) ImGui::PopStyleColor();
                            }

                            // 모듈이 요청한 채널 버튼 (ch_btn). 코어는 어느 모듈인지 모른다 —
                            // 등록된 것을 훑어 그릴 뿐이라 모듈 폴더를 지우면 버튼도 같이 사라진다.
                            // 색 규약은 AUTO DF 와 동일: 불가=빨강, 가능·꺼짐=기본, 켜짐=초록.
                            {
                                const char* stn = bewe_mod_my_station();
                                for(const auto& mm : bewe_modules()){
                                    if(!mm.ch_btn) continue;
                                    ImGui::SameLine(0,6);
                                    bool avail = bewe_mod_avail(mm.id, stn);
                                    bool on    = avail && (mm.ch_btn_on ? mm.ch_btn_on(ci)
                                                                        : bewe_mod_ch_on(mm.id, stn, ci));
                                    if(!avail)  ImGui::PushStyleColor(ImGuiCol_Button,ImVec4(0.6f,0.1f,0.1f,1.f));
                                    else if(on) ImGui::PushStyleColor(ImGuiCol_Button,ImVec4(0.1f,0.55f,0.1f,1.f));
                                    if(ImGui::SmallButton(mm.ch_btn) && avail){
                                        if(mm.ch_btn_set) mm.ch_btn_set(v, ci, !on);
                                        else              bewe_mod_set_target(v, mm.id, stn, ci, !on);
                                    }
                                    if(!avail || on) ImGui::PopStyleColor();
                                }
                            }

                            ImGui::PopID();
                    }; // end render_channel_row

                    // 주파수 오름차순 정렬 헬퍼
                    auto collect_sorted = [&](bool want_holding, int* out, int& out_n){
                        out_n = 0;
                        for(int i=0;i<MAX_CHANNELS;i++){
                            if(!v.channels[i].filter_active) continue;
                            bool h = v.channels[i].dem_paused.load();
                            if(h != want_holding) continue;
                            out[out_n++] = i;
                        }
                        std::sort(out, out+out_n, [&](int a, int b){
                            float ca=(v.channels[a].s+v.channels[a].e)*0.5f;
                            float cb=(v.channels[b].s+v.channels[b].e)*0.5f;
                            return ca<cb;
                        });
                    };

                    // ── Active Channels ──────────────────────────────────
                    ImGui::SetNextItemOpen(true, ImGuiCond_Once);
                    if(ImGui::CollapsingHeader("Active Channels")){
                        ImGui::Indent(8.f);
                        int ch_order[MAX_CHANNELS]; int ch_count=0;
                        collect_sorted(false, ch_order, ch_count);
                        for(int ci_idx=0; ci_idx<ch_count; ci_idx++)
                            render_channel_row(ch_order[ci_idx], false);
                        if(ch_count==0) ImGui::TextDisabled("  (none)");
                        ImGui::Unindent(8.f);
                    }
                    ImGui::Spacing();

                    // ── Holding Channels (범위 밖으로 나가 자동 pause됨) ──
                    {
                        int hold_order[MAX_CHANNELS]; int hold_count=0;
                        collect_sorted(true, hold_order, hold_count);
                        // 기본으로 열림. 사용자가 이후 토글 가능
                        ImGui::SetNextItemOpen(true, ImGuiCond_FirstUseEver);
                        if(ImGui::CollapsingHeader("Holding Channels")){
                            ImGui::Indent(8.f);
                            for(int hi_idx=0; hi_idx<hold_count; hi_idx++)
                                render_channel_row(hold_order[hi_idx], true);
                            if(hold_count==0) ImGui::TextDisabled("  (none)");
                            ImGui::Unindent(8.f);
                        }
                    }
                    ImGui::Spacing();

                    // ── Record ───────────────────────────────────────────
                    // 채널 삭제·SA 열기는 rec_entries_mtx 를 풀고 나서 (stop_join_audio_rec 이
                    // 같은 mutex 를 잡고, eid/sa cleanup 은 스레드 join 으로 오래 걸린다)
                    int rec_del_ci = -1;
                    std::string rec_open_sa_path;
                    {
                        std::lock_guard<std::mutex> lk(v.rec_entries_mtx);

                        // region_save 진행 중 감지
                        bool region_saving = v.rec_busy_flag.load() && !v.sa_mode;

                        bool any = !v.rec_entries.empty() || region_saving;
                        for(int ci=0;ci<MAX_CHANNELS&&!any;ci++)
                            if(v.channels[ci].audio_rec_on.load()) any=true;

                        ImGui::SetNextItemOpen(true, ImGuiCond_Once);
                        if(ImGui::CollapsingHeader("Record")){
                            ImGui::Indent(8.f);
                            if(!any){
                                ImGui::TextDisabled("  (none)");
                            } else {
                                // ── IQ 목록 ──────────────────────────────
                                // Deny 타이머 감소 + 만료 항목 제거
                                for(auto it=v.rec_entries.begin();it!=v.rec_entries.end();){
                                    if(it->req_state==FFTViewer::RecEntry::REQ_DENIED){
                                        it->req_deny_timer -= io.DeltaTime;
                                        if(it->req_deny_timer <= 0.f){ it=v.rec_entries.erase(it); continue; }
                                    }
                                    ++it;
                                }

                                bool has_iq=false;
                                for(auto& re : v.rec_entries) if(!re.is_audio) has_iq=true;
                                if(region_saving) has_iq=true;

                                bool has_audio=false;
                                for(auto& re : v.rec_entries) if(re.is_audio) has_audio=true;

                                if(has_iq){
                                    ImGui::TextDisabled("  IQ");
                                    ImGui::Indent(6.f);
                                    // region save 진행중 (HOST 본인 녹음만 - JOIN 요청은 REQ_CONFIRMED에서 표시)
                                    if(region_saving){
                                        bool has_req_confirmed = false;
                                        for(auto& re2 : v.rec_entries)
                                            if(re2.is_region && re2.req_state==FFTViewer::RecEntry::REQ_CONFIRMED)
                                                { has_req_confirmed=true; break; }
                                        if(!has_req_confirmed){
                                            float t2=(float)ImGui::GetTime();
                                            bool blink=(fmodf(t2,0.8f)<0.4f);
                                            ImGui::PushStyleColor(ImGuiCol_Text,
                                                blink?IM_COL32(255,80,80,255):IM_COL32(200,60,60,255));
                                            ImGui::Text("[REC]  IQ Recording ...");
                                            ImGui::PopStyleColor();
                                        }
                                    }
                                    // 채널이 삭제된 IQ REC 항목 자동 정리 (HOST 가 실제
                                    // 녹음을 멈추므로 여기선 표시 항목만 걷어낸다)
                                    for(int ri=(int)v.rec_entries.size()-1;ri>=0;ri--){
                                        auto& re=v.rec_entries[ri];
                                        if(re.is_audio || re.finished || re.is_region) continue;
                                        if(re.ch_idx>=0 && !v.channels[re.ch_idx].filter_active)
                                            v.rec_entries.erase(v.rec_entries.begin()+ri);
                                    }
                                    // 파일이 삭제된 finished 항목 정리 (2초마다)
                                    {
                                        static float last_stale_check = -100.f;
                                        float now_t2 = (float)ImGui::GetTime();
                                        if(now_t2 - last_stale_check > 2.f){
                                            last_stale_check = now_t2;
                                            v.rec_entries.erase(
                                                std::remove_if(v.rec_entries.begin(), v.rec_entries.end(),
                                                    [](const FFTViewer::RecEntry& e){
                                                        return e.finished && !e.path.empty() &&
                                                               access(e.path.c_str(), F_OK) != 0;
                                                    }),
                                                v.rec_entries.end());
                                        }
                                    }
                                    using RS = FFTViewer::RecEntry::ReqState;
                                    for(int ri=(int)v.rec_entries.size()-1;ri>=0;ri--){
                                        auto& re=v.rec_entries[ri];
                                        if(re.is_audio) continue;
                                        ImGui::PushID(ri+30000);
                                        if(re.req_state == RS::REQ_NONE && !re.is_region){
                                            // 일반 IQ 녹음 항목 (로컬 녹음)
                                            if(re.finished){
                                                auto it_rz=fsz_cache.find(re.filename);
                                                if(it_rz==fsz_cache.end()) // miss 시 stat() 결과 메모이즈 (매 프레임 stat 방지)
                                                    it_rz=fsz_cache.emplace(re.filename, fmt_filesize("",re.path)).first;
                                                const std::string szstr=it_rz->second;
                                                float pw_r = ImGui::GetContentRegionAvail().x;
                                                ImGui::Selectable(disp_name(re.filename).c_str(), false, ImGuiSelectableFlags_SpanAllColumns|ImGuiSelectableFlags_AllowDoubleClick, ImVec2(pw_r, 0));
                                                if(ImGui::BeginPopupContextItem("##iq_fin_ctx")){
                                                    if(ImGui::MenuItem("Delete")){
                                                        if(!re.path.empty()) ::remove(re.path.c_str());
                                                        ImGui::EndPopup(); ImGui::PopID();
                                                        v.rec_entries.erase(v.rec_entries.begin()+ri);
                                                        break;
                                                    }
                                                    ImGui::EndPopup();
                                                }
                                                if(ImGui::IsItemHovered() && ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left) && !re.path.empty()){
                                                    rec_open_sa_path = re.path;
                                                }
                                                if(!szstr.empty()){
                                                    float tw_r = ImGui::CalcTextSize(szstr.c_str()).x;
                                                    ImGui::SameLine(pw_r - tw_r - 4.f);
                                                    ImGui::TextDisabled("%s", szstr.c_str());
                                                }
                                            } else {
                                                float t2=(float)ImGui::GetTime();
                                                bool blink=(fmodf(t2,0.8f)<0.4f);
                                                bool iq_hld = (re.ch_idx>=0 && v.channels[re.ch_idx].dem_paused.load());
                                                ImU32 iq_col = iq_hld
                                                    ? IM_COL32(150,150,150,255)
                                                    : (blink?IM_COL32(255,80,80,255):IM_COL32(200,60,60,255));
                                                ImGui::PushStyleColor(ImGuiCol_Text, iq_col);
                                                // 녹음 중 파일 크기: 0.5초마다만 갱신 (무한증식 방지 상한)
                                                static std::unordered_map<std::string,std::pair<float,std::string>> rec_sz_cache;
                                                if(rec_sz_cache.size() > 512) rec_sz_cache.clear();
                                                auto& rc=rec_sz_cache[re.filename];
                                                if(t2-rc.first >= 0.5f){ rc.first=t2; rc.second=fmt_filesize("",re.path); }
                                                int iq_rec_secs=0;
                                                if(re.ch_idx>=0){
                                                    if(v.channels[re.ch_idx].iq_rec_on.load() && v.channels[re.ch_idx].iq_rec_sr>0)
                                                        iq_rec_secs=(int)(v.channels[re.ch_idx].iq_rec_frames/v.channels[re.ch_idx].iq_rec_sr);
                                                }
                                                // Holding 중에는 전체 경과 시간 정지
                                                if(!re.finished){
                                                    auto nowt = std::chrono::steady_clock::now();
                                                    if(re.t_last_tick.time_since_epoch().count()==0) re.t_last_tick = re.t_start;
                                                    float dt = std::chrono::duration<float>(nowt - re.t_last_tick).count();
                                                    re.t_last_tick = nowt;
                                                    if(!iq_hld) re.total_elapsed += dt;
                                                }
                                                int iq_total_secs = (int)re.total_elapsed;
                                                int iq_secs=iq_total_secs;
                                                int iq_dn=re.ch_idx>=0?v.freq_sorted_display_num(re.ch_idx):0;
                                                char iq_lbl[512];
                                                const char* iq_tag = iq_hld ? "[HLD]" : "[REC]";
                                                if(!rc.second.empty())
                                                    snprintf(iq_lbl,sizeof(iq_lbl),"%s [%2d] %s  [%d/%ds]  %s",
                                                             iq_tag, iq_dn, disp_name(re.filename).c_str(), iq_rec_secs, iq_secs, rc.second.c_str());
                                                else
                                                    snprintf(iq_lbl,sizeof(iq_lbl),"%s [%2d] %s  [%d/%ds]",
                                                             iq_tag, iq_dn, disp_name(re.filename).c_str(), iq_rec_secs, iq_secs);
                                                ImGui::Selectable(iq_lbl, re.ch_idx>=0 && v.selected_ch==re.ch_idx);
                                                if(ImGui::IsItemHovered()){
                                                    if(ImGui::IsMouseClicked(ImGuiMouseButton_Left)){
                                                        if(re.ch_idx>=0){
                                                            if(v.selected_ch>=0) v.channels[v.selected_ch].selected=false;
                                                            v.selected_ch=re.ch_idx;
                                                            v.channels[re.ch_idx].selected=true;
                                                        }
                                                    }
                                                    // 우클릭: 녹음 중 파일 컨텍스트 메뉴 (실시간 분석용)
                                                    if(ImGui::IsMouseClicked(ImGuiMouseButton_Right)){
                                                        file_ctx={true,io.MousePos.x,io.MousePos.y,re.path,re.filename};
                                                        file_ctx.selected=true;
                                                    }
                                                    // 더블클릭: IQ 녹음 중지 + 채널 삭제
                                                    if(ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left)){
                                                        if(re.ch_idx>=0){
                                                            rec_del_ci = re.ch_idx; // rec_entries_mtx 밖에서 처리
                                                        }
                                                    }
                                                }
                                                ImGui::PopStyleColor();
                                            }
                                        } else {
                                            // 영역 IQ 요청 항목 - 상태별 표시
                                            float t2=(float)ImGui::GetTime();
                                            bool blink=(fmodf(t2,0.8f)<0.4f);
                                            ImU32 col=IM_COL32(200,200,200,255);
                                            if(re.req_state==RS::REQ_CONFIRMED){
                                                // 녹음 중
                                                col=blink?IM_COL32(255,80,80,255):IM_COL32(200,60,60,255);
                                                ImGui::PushStyleColor(ImGuiCol_Text,col);
                                                ImGui::Text("[REC]  IQ Recording ...");
                                                ImGui::PopStyleColor();
                                            } else if(re.req_state==RS::REQ_TRANSFERRING && !re.finished){
                                                // 전송 중
                                                col=IM_COL32(80,180,255,255);
                                                ImGui::PushStyleColor(ImGuiCol_Text,col);
                                                if(re.xfer_total>0)
                                                    ImGui::Text("[Transferring]  %s  (%.1f / %.1f MB)",
                                                        disp_name(re.filename).c_str(),
                                                        re.xfer_done/1048576.0, re.xfer_total/1048576.0);
                                                else
                                                    ImGui::Text("[Transferring]  %s", disp_name(re.filename).c_str());
                                                ImGui::PopStyleColor();
                                            } else if((re.req_state==RS::REQ_NONE || re.req_state==RS::REQ_TRANSFERRING) && re.finished){
                                                // 전송 완료
                                                std::string sz_s;
                                                if(re.xfer_total > 0){
                                                    char b[32]; double sz=(double)re.xfer_total;
                                                    if(sz>=1024.0*1024.0*1024.0) snprintf(b,sizeof(b),"%.1f GB",sz/(1024.0*1024.0*1024.0));
                                                    else if(sz>=1024.0*1024.0)   snprintf(b,sizeof(b),"%.1f MB",sz/(1024.0*1024.0));
                                                    else if(sz>=1024.0)          snprintf(b,sizeof(b),"%.1f KB",sz/1024.0);
                                                    else                          snprintf(b,sizeof(b),"%d B",(int)sz);
                                                    sz_s=b;
                                                } else {
                                                    auto it_rz2=fsz_cache.find(re.filename);
                                                    if(it_rz2==fsz_cache.end()) // miss 시 stat() 결과 메모이즈 (매 프레임 stat 방지)
                                                        it_rz2=fsz_cache.emplace(re.filename, fmt_filesize("",re.path)).first;
                                                    sz_s=it_rz2->second;
                                                }
                                                float pw_rg = ImGui::GetContentRegionAvail().x;
                                                ImGui::Selectable(disp_name(re.filename).c_str(), false, ImGuiSelectableFlags_SpanAllColumns|ImGuiSelectableFlags_AllowDoubleClick, ImVec2(pw_rg,0));
                                                if(ImGui::BeginPopupContextItem("##riq_fin_ctx")){
                                                    if(ImGui::MenuItem("Delete")){
                                                        if(!re.path.empty()) ::remove(re.path.c_str());
                                                        ImGui::EndPopup(); ImGui::PopID();
                                                        v.rec_entries.erase(v.rec_entries.begin()+ri);
                                                        break;
                                                    }
                                                    ImGui::EndPopup();
                                                }
                                                if(ImGui::IsItemHovered() && ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left) && !re.path.empty()){
                                                    rec_open_sa_path = re.path;
                                                }
                                                if(!sz_s.empty()){
                                                    float tw=ImGui::CalcTextSize(sz_s.c_str()).x;
                                                    ImGui::SameLine(pw_rg-tw-4.f);
                                                    ImGui::TextDisabled("%s",sz_s.c_str());
                                                }
                                            } else if(re.req_state==RS::REQ_DENIED){
                                                col=IM_COL32(200,80,80,255);
                                                ImGui::PushStyleColor(ImGuiCol_Text,col);
                                                ImGui::Text("[Denied]  %s  %.0fs", disp_name(re.filename).c_str(), re.req_deny_timer);
                                                ImGui::PopStyleColor();
                                            } else {
                                                ImGui::PushStyleColor(ImGuiCol_Text,col);
                                                ImGui::Text("%s", disp_name(re.filename).c_str());
                                                ImGui::PopStyleColor();
                                            }
                                        }
                                        ImGui::PopID();
                                    }
                                    ImGui::Unindent(6.f);
                                }

                                if(has_iq && has_audio){
                                    ImGui::PushStyleColor(ImGuiCol_Separator,ImVec4(0.3f,0.3f,0.3f,0.6f));
                                    ImGui::Separator();
                                    ImGui::PopStyleColor();
                                }

                                if(has_audio){
                                    ImGui::TextDisabled("  DEMOD");
                                    ImGui::Indent(6.f);
                                    // Pass 1: [REC] 항목 (녹음 중) - 주파수순 정렬
                                    std::vector<int> aud_rec_order;
                                    for(int ri=0;ri<(int)v.rec_entries.size();ri++){
                                        auto& re=v.rec_entries[ri];
                                        if(re.is_audio && !re.finished) aud_rec_order.push_back(ri);
                                    }
                                    std::sort(aud_rec_order.begin(),aud_rec_order.end(),[&](int a,int b){
                                        int ca=v.rec_entries[a].ch_idx, cb=v.rec_entries[b].ch_idx;
                                        if(ca<0||cb<0) return a<b;
                                        float fa=(v.channels[ca].s+v.channels[ca].e)*0.5f;
                                        float fb=(v.channels[cb].s+v.channels[cb].e)*0.5f;
                                        return fa<fb;
                                    });
                                    for(int oi=0;oi<(int)aud_rec_order.size();oi++){
                                        int ri=aud_rec_order[oi];
                                        auto& re=v.rec_entries[ri];
                                        ImGui::PushID(ri+32000);
                                        {
                                            int rec_secs=0; // 스컬치 넘긴 실 녹음 시간
                                            bool is_hld = (re.ch_idx>=0 && v.channels[re.ch_idx].dem_paused.load());
                                            if(re.ch_idx>=0){
                                                if(v.channels[re.ch_idx].audio_rec_on.load() && v.channels[re.ch_idx].audio_rec_sr>0)
                                                    rec_secs=(int)(v.channels[re.ch_idx].audio_rec_frames/v.channels[re.ch_idx].audio_rec_sr);
                                            }
                                            // Holding 중에는 전체 경과 시간 정지, 아니면 실 delta 누적
                                            if(!re.finished){
                                                auto nowt = std::chrono::steady_clock::now();
                                                if(re.t_last_tick.time_since_epoch().count()==0) re.t_last_tick = re.t_start;
                                                float dt = std::chrono::duration<float>(nowt - re.t_last_tick).count();
                                                re.t_last_tick = nowt;
                                                if(!is_hld) re.total_elapsed += dt;
                                            }
                                            int total_secs = (int)re.total_elapsed;
                                            int secs=total_secs;
                                            float t2=(float)ImGui::GetTime();
                                            bool blink=(fmodf(t2,0.8f)<0.4f);
                                            ImU32 col_active = is_hld
                                                ? IM_COL32(150,150,150,255)
                                                : (blink?IM_COL32(255,80,80,255):IM_COL32(200,60,60,255));
                                            ImGui::PushStyleColor(ImGuiCol_Text, col_active);
                                            static std::unordered_map<std::string,std::pair<float,std::string>> aud_sz_cache;
                                            if(aud_sz_cache.size() > 512) aud_sz_cache.clear();
                                            auto& ac=aud_sz_cache[re.filename];
                                            if(t2-ac.first >= 0.5f){ ac.first=t2; ac.second=fmt_filesize("",re.path); }
                                            char rec_lbl[512];
                                            int dn=re.ch_idx>=0?v.freq_sorted_display_num(re.ch_idx):0;
                                            const char* tag = is_hld ? "[HLD]" : "[REC]";
                                            if(!ac.second.empty())
                                                snprintf(rec_lbl,sizeof(rec_lbl),"%s [%2d] %s  [%d/%ds]  %s", tag, dn, disp_name(re.filename).c_str(), rec_secs, secs, ac.second.c_str());
                                            else
                                                snprintf(rec_lbl,sizeof(rec_lbl),"%s [%2d] %s  [%d/%ds]", tag, dn, disp_name(re.filename).c_str(), rec_secs, secs);
                                            ImGui::Selectable(rec_lbl, re.ch_idx>=0 && v.selected_ch==re.ch_idx);
                                            if(ImGui::IsItemHovered()){
                                                if(ImGui::IsMouseClicked(ImGuiMouseButton_Left)){
                                                    if(re.ch_idx>=0){
                                                        if(v.selected_ch>=0) v.channels[v.selected_ch].selected=false;
                                                        v.selected_ch=re.ch_idx;
                                                        v.channels[re.ch_idx].selected=true;
                                                    }
                                                }
                                                if(ImGui::IsMouseClicked(ImGuiMouseButton_Right)){
                                                    file_ctx={true,io.MousePos.x,io.MousePos.y,re.path,re.filename};
                                                    file_ctx.selected=true;
                                                }
                                            }
                                            ImGui::PopStyleColor();
                                        }
                                        ImGui::PopID();
                                    }
                                    // Pass 2: [Done] 항목
                                    for(int ri=(int)v.rec_entries.size()-1;ri>=0;ri--){
                                        auto& re=v.rec_entries[ri];
                                        if(!re.is_audio || !re.finished) continue;
                                        ImGui::PushID(ri+32000);
                                        {
                                            auto it_az=fsz_cache.find(re.filename);
                                            if(it_az==fsz_cache.end()) // miss 시 stat() 결과 메모이즈 (매 프레임 stat 방지)
                                                it_az=fsz_cache.emplace(re.filename, fmt_filesize("",re.path)).first;
                                            const std::string szstr=it_az->second;
                                            float pw_a = ImGui::GetContentRegionAvail().x;
                                            ImGui::Selectable(disp_name(re.filename).c_str(), false, ImGuiSelectableFlags_SpanAllColumns|ImGuiSelectableFlags_AllowDoubleClick, ImVec2(pw_a, 0));
                                            if(ImGui::BeginPopupContextItem("##aud_fin_ctx")){
                                                if(ImGui::MenuItem("Delete")){
                                                    if(!re.path.empty()) ::remove(re.path.c_str());
                                                    ImGui::EndPopup(); ImGui::PopID();
                                                    v.rec_entries.erase(v.rec_entries.begin()+ri);
                                                    break;
                                                }
                                                ImGui::EndPopup();
                                            }
                                            if(ImGui::IsItemHovered() && ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left) && !re.path.empty()){
                                                rec_open_sa_path = re.path;
                                            }
                                            if(!szstr.empty()){
                                                float tw_a = ImGui::CalcTextSize(szstr.c_str()).x;
                                                ImGui::SameLine(pw_a - tw_a - 4.f);
                                                ImGui::TextDisabled("%s", szstr.c_str());
                                            }
                                        }
                                        ImGui::PopID();
                                    }
                                    ImGui::Unindent(6.f);
                                }
                            }
                            ImGui::Unindent(8.f);
                        }
                        ImGui::Spacing();

                        // ── 모듈이 요청한 STATUS 섹션 (panel/draw_panel) ──────
                        // Record 와 같은 접이식 헤더를 그대로 쓴다. 코어는 제목도
                        // 내용도 모르고 모듈이 준 것을 그릴 뿐이라, 모듈을 지우면
                        // 이 섹션 자체가 사라진다.
                        for(const auto& mm : bewe_modules()){
                            if(!mm.panel || !mm.draw_panel) continue;
                            if(ImGui::CollapsingHeader(mm.panel)){
                                ImGui::Indent(8.f);
                                mm.draw_panel(v);
                                ImGui::Unindent(8.f);
                            }
                            ImGui::Spacing();
                        }

                    }
                    if(rec_del_ci>=0){
                        int ci=rec_del_ci;
                        if(v.channels[ci].audio_rec_on.load()) v.stop_join_audio_rec(ci);
                        if(v.net_cli) v.net_cli->cmd_delete_ch(ci);
                        v.channels[ci].reset_slot();
                        if(v.net_cli) v.net_cli->audio[ci].clear();
                        v.local_ch_out[ci]=1;
                        v.ch_created_by_me[ci] = false; v.ch_pending_create[ci] = false;
                        v.auto_df_on[ci] = false; v.auto_df_last_t[ci] = 0.f;
                        if(v.selected_ch==ci) v.selected_ch=-1;
                    }
                    if(!rec_open_sa_path.empty()){
                        v.eid_panel_open=true;
                        v.audio_play_stop(); v.eid_audio_cursor_sample=0;
                        v.eid_cleanup(); v.eid_start(rec_open_sa_path);
                        v.sa_cleanup(); v.sa_mode=false;
                        v.sa_view_x0=0.f; v.sa_view_x1=1.f; v.sa_view_y0=0.f; v.sa_view_y1=1.f;
                        v.sa_start(rec_open_sa_path);
                    }
                    ImGui::Spacing();

                    ImGui::EndChild(); // ##link_scroll
                }

                ImGui::End();
                ImGui::PopStyleColor();
                ImGui::PopStyleVar();
            }



            // ── DB 우클릭 팝업: Download / Delete ─────────────────────
            if(db_ctx.open){
                ImGui::OpenPopup("##db_ctx_popup");
                db_ctx.open = false;
            }
            ImGui::SetNextWindowSize(ImVec2(120.f, 0.f));
            ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 6.f);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(6.f,6.f));
            ImGui::PushStyleColor(ImGuiCol_WindowBg, ImVec4(0.10f,0.12f,0.18f,1.f));
            if(ImGui::BeginPopup("##db_ctx_popup")){
                if(ImGui::Selectable("Download")){
                    if(v.net_cli){
                        bewe_log_push(0,"[UI] DB_DOWNLOAD_REQ: '%s' by '%s'\n", db_ctx.filename.c_str(), db_ctx.operator_name.c_str());
                        v.net_cli->cmd_db_download(db_ctx.filename.c_str(), db_ctx.operator_name.c_str());
                    }
                }
                ImGui::Separator();
                ImGui::PushStyleColor(ImGuiCol_Text, IM_COL32(255,80,80,255));
                if(ImGui::Selectable("Delete")){
                    if(v.net_cli){
                        bewe_log_push(0,"[UI] DB_DELETE_REQ: '%s' by '%s'\n", db_ctx.filename.c_str(), db_ctx.operator_name.c_str());
                        v.net_cli->cmd_db_delete(db_ctx.filename.c_str(), db_ctx.operator_name.c_str());
                    }
                }
                ImGui::PopStyleColor();
                ImGui::EndPopup();
            }
            ImGui::PopStyleColor();
            ImGui::PopStyleVar(2);

            // (Signal Analysis는 별도 독립 오버레이로 이동 - 아래 참고)

        }

        // ── Bottom bar ────────────────────────────────────────────────────
        float bot_y=disp_h-TOPBAR_H;
        dl->AddRectFilled(ImVec2(0,bot_y),ImVec2(disp_w,disp_h),IM_COL32(30,30,30,255));
        dl->AddLine(ImVec2(0,bot_y),ImVec2(disp_w,bot_y),IM_COL32(60,60,60,255),1);
        {
            float ty_b=bot_y+(TOPBAR_H-ImGui::GetFontSize())/2;

            // ── 중앙: HH:MM:SS ───────────────────────────────────────────
            {
                // CPU 온도 (1초마다, STATUS 패널의 sysmon_cpu_temp_c 용) —
                // 종전 매초 detached 스레드 + sysfs 48회 재탐색을 경로 캐시 후
                // 인라인 읽기 1회로 대체. (문자열 표시는 STATUS 와 중복이라 없음.)
                static float  cpu_temp_timer = 1.f;
                static char   temp_path[80]  = "";
                static time_t rediscover_at  = 0;
                cpu_temp_timer += io.DeltaTime;
                if(cpu_temp_timer >= 1.0f){
                    cpu_temp_timer = 0.f;
                    if(!temp_path[0] && time(nullptr) >= rediscover_at){
                        // 1) hwmon coretemp → 2) thermal_zone x86_pkg_temp/TCPU → 3) zone0
                        for(int i = 0; i < 32 && !temp_path[0]; i++){
                            char np[64]; snprintf(np, sizeof(np), "/sys/class/hwmon/hwmon%d/name", i);
                            FILE* fn = fopen(np, "r"); if(!fn) continue;
                            char name[32] = {}; fgets(name, sizeof(name), fn); fclose(fn);
                            if(strncmp(name, "coretemp", 8) == 0)
                                snprintf(temp_path, sizeof(temp_path),
                                         "/sys/class/hwmon/hwmon%d/temp1_input", i);
                        }
                        for(int i = 0; i < 16 && !temp_path[0]; i++){
                            char tt[80]; snprintf(tt, sizeof(tt), "/sys/class/thermal/thermal_zone%d/type", i);
                            FILE* ft = fopen(tt, "r"); if(!ft) continue;
                            char zt[32] = {}; fgets(zt, sizeof(zt), ft); fclose(ft);
                            if(strncmp(zt, "x86_pkg_temp", 12) == 0 || strncmp(zt, "TCPU", 4) == 0)
                                snprintf(temp_path, sizeof(temp_path),
                                         "/sys/class/thermal/thermal_zone%d/temp", i);
                        }
                        if(!temp_path[0]){
                            FILE* fv = fopen("/sys/class/thermal/thermal_zone0/temp", "r");
                            if(fv){
                                int milli = 0;
                                if(fscanf(fv, "%d", &milli) == 1 && milli > 0)
                                    snprintf(temp_path, sizeof(temp_path),
                                             "/sys/class/thermal/thermal_zone0/temp");
                                fclose(fv);
                            }
                        }
                        if(!temp_path[0]) rediscover_at = time(nullptr) + 60;  // 센서 없음 → 60초 백오프
                    }
                    if(temp_path[0]){
                        FILE* f = fopen(temp_path, "r");
                        int milli = 0;
                        if(f){
                            if(fscanf(f, "%d", &milli) == 1 && milli > 0)
                                v.sysmon_cpu_temp_c.store(milli / 1000);
                            else temp_path[0] = '\0';       // 소스 사라짐 → 재탐색
                            fclose(f);
                        } else temp_path[0] = '\0';
                    }
                }

                // 시계 (KST 기준) — time_t 가 바뀐 프레임에만 재포맷
                time_t tnow = time(nullptr);
                static time_t clock_prev = 0;
                static char clock_str[16] = "";
                if(tnow != clock_prev){
                    clock_prev = tnow;
                    struct tm tlocal{}; KST::to_tm(tnow, tlocal);
                    strftime(clock_str, sizeof(clock_str), "%H:%M:%S", &tlocal);
                }

                // 중앙 하단: 시간만 표시 (CPU/SDR 온도는 STATUS 패널과 중복이라 생략)
                ImVec2 csz = ImGui::CalcTextSize(clock_str);
                dl->AddText(ImVec2((disp_w - csz.x) / 2.f, ty_b),
                            IM_COL32(200,200,200,255), clock_str);
            }

            // ── 우측: 상태 인디케이터 (오른쪽>왼쪽) ─────────────────────
            // 초록=활성, 빨간=비활성
            bool fft_panel_on    = v.render_visible.load(); // 수직바: false이면 FFT 연산 스킵
            bool tm_on           = v.tm_active.load();
            // IQ: HOST의 iq 상태를 표시
            bool iq_on = v.net_cli && (v.net_cli->remote_iq_on.load() != 0);

            // ── FFT / WF LED ──────────────────────────────────────────────
            // fft_seq가 최근 3초 이내에 변한 경우 > 실제 데이터 수신 중
            int fft_led = 0, wf_led = 0; // 0=빨간, 1=초록
            if(v.net_cli){
                static int   join_last_fft_seq = -1;
                static float join_fft_stall    = 0.f;
                int cur_seq = v.net_cli->fft_seq.load();
                if(cur_seq != join_last_fft_seq){ join_last_fft_seq=cur_seq; join_fft_stall=0.f; }
                else join_fft_stall += io.DeltaTime;
                bool connected  = v.net_cli->is_connected();
                int  hs         = v.net_cli->host_state.load();
                bool host_paused = (hs == 2);  // HOST spectrum pause / 수직바 끝
                bool fft_recv   = connected && (join_fft_stall < 3.f);
                // host_state 2 = HOST 의도적 정지 > 노란, 연결 끊김/stall > 빨간, 수신 중 > 초록
                // JOIN 로컬 수직바(fft_panel_on=false) > FFT/WF 빨간
                // JOIN 로컬 수평바(wf_area_visible=false) > WF만 빨간
                bool local_fft_hidden = !fft_panel_on;   // 수직바 왼쪽 끝
                bool local_wf_hidden  = !v.wf_area_visible.load(); // 수평바 아래 끝
                if(!connected || local_fft_hidden)
                                      { fft_led = 0; wf_led = 0; } // 빨간: 연결 없음 or 수직바
                else if(host_paused)  { fft_led = 2; wf_led = local_wf_hidden ? 0 : 2; } // 노란(HOST멈춤)
                else if(fft_recv)     { fft_led = 1; wf_led = local_wf_hidden ? 0 : 1; } // 초록: 수신 중
                else                  { fft_led = 0; wf_led = 0; } // 빨간: stall
            }

            // SDR LED — HOST 의 상태를 HEARTBEAT 로 받아 그린다.
            // 0=빨강(연결/HB 끊김 또는 HOST SDR 에러) 1=초록(정상) 2=노랑(HOST 가 /rx stop 등으로 중단)
            bool sdr_on = false;
            int  sdr_led = 0;
            double hb_age = 1e9;   // 마지막 하트비트 이후 초 (LINK 도 같이 쓴다)
            if(v.net_cli){
                double lht = v.net_cli->last_heartbeat_time.load();
                // last_heartbeat_time 은 steady_clock 이다. 예전엔 여기만 glfwGetTime()
                // 으로 뺐는데, 그쪽은 GLFW 초기화 기준이라 차가 큰 음수가 나와
                // hb_ok 가 항상 참이었다 — 즉 이 램프의 stall 검사가 한 번도 동작한
                // 적이 없다. HOST 가 멈춰 하트비트가 끊겨도 마지막으로 받은
                // remote_sdr_state 를 계속 초록으로 그려서, 정작 제대로 빨강이 된
                // LINK 와 모순되는 화면이 나왔다 (2026-08-12 DGS-2).
                double now_sc = std::chrono::duration<double>(
                    std::chrono::steady_clock::now().time_since_epoch()).count();
                bool connected = v.net_cli->is_connected();
                if(lht > 0.0) hb_age = now_sc - lht;
                bool hb_ok = (lht > 0.0) ? (hb_age < 5.0) : connected;
                uint8_t rst = v.net_cli->remote_sdr_state.load();
                sdr_on = connected && hb_ok && rst == 0;
                sdr_led = (!connected || !hb_ok) ? 0 : (rst == 0 ? 1 : rst == 2 ? 2 : 0);
            }

            // LINK: HOST 연결 상태
            int link_state = 0; // 0=빨간, 1=초록, 2=노란
            if(v.net_cli){
                bool connected = v.net_cli->is_connected();
                int  hs        = v.net_cli->host_state.load();
                double lht2    = v.net_cli->last_heartbeat_time.load();
                bool hb_ok     = (lht2 > 0.0) ? (hb_age < 5.0) : connected;
                // LINK 은 오직 "HOST 에게서 정보가 오고 있는가" 다. RX 가 멈췄는지
                // 스펙트럼이 정지됐는지는 SDR·FFT 램프가 말한다 — 그걸 LINK 로
                // 옮겨 칠하면 링크가 멀쩡한데 노랑이 떠서 운용자가 통신을 의심한다.
                //
                // 노랑은 "의도적이고 임시적인 네트워크 차단" 하나뿐이다. HOST 는
                // /chassis 2 reset 을 걸기 직전에 host_state=2 를 한 번 뿌리고
                // 약 1초 침묵한 뒤 0 으로 돌아온다. 스펙트럼 정지도 같은 값 2 를
                // 쓰지만 그쪽은 하트비트가 1 Hz 로 계속 오므로, 마지막 하트비트가
                // 오래됐는지로 둘을 가른다 (와이어 포맷을 안 바꾸고 구분하는 방법).
                const bool net_cut_announced = (hs == 2) && (hb_age > 1.5);
                if(!connected || !hb_ok)   link_state = 0;
                else if(net_cut_announced) link_state = 2;
                else                       link_state = 1;
            }

            // ── DF LED: 방탐 가용 상태 ───────────────────────────────────
            // 초록 = heimdall 링크 + 캘리브레이션 완료 (지금 측정 가능)
            // 노란 = 링크는 살아있는데 아직 못 쓴다 (캘리브레이션 중 / CAL 버스트),
            //        또는 측정이 진행 중
            // 빨강 = Kraken 백엔드가 아니거나 DAQ 가 없다
            // df_link_state() 가 HOST/JOIN 양쪽을 같은 규약(0=down 1=준비중 2=가능)
            // 으로 돌려주므로 분기하지 않는다. JOIN 은 HOST 가 하트비트로 보내준
            // df_state 를 그대로 옮겨 담는다 — 그래서 방탐이 되는 상태면 양쪽 다 초록.
            int df_state = 0;
            if(v.net_cli || v.hw.type == HWType::KRAKEN){
                const int ls = v.df_link_state();
                if(v.df_measuring())      df_state = 2;   // 측정 중 = 노랑
                else if(ls == 2)          df_state = 1;   // 가능 = 초록
                else if(ls == 1)          df_state = 2;   // 캘리브레이션 중 = 노랑
                else                      df_state = 0;   // 불가 = 빨강
            }

            // ── AUD LED: 오디오 출력 상태 ────────────────────────────────
            // 채널 없음=빨간, 채널있으나 수신 안됨=노란, 오디오 수신 중=초록
            int aud_led = 0; // 0=빨간, 1=초록, 2=노란
            if(v.net_cli){
                // JOIN: 채널 존재 여부 + 실제 오디오 수신
                bool any_ch = false;
                bool audio_active = false;
                for(int ci=0;ci<MAX_CHANNELS;ci++){
                    if(v.channels[ci].mode == Channel::DM_NONE) continue;
                    any_ch = true;
                    // 뮤트(local_ch_out==3)가 아니고 NetAudioRing에 데이터 있으면 활성
                    if(v.local_ch_out[ci] != 3){
                        auto& ar = v.net_cli->audio[ci];
                        size_t wp = ar.wp.load(std::memory_order_acquire);
                        size_t rp = ar.rp.load(std::memory_order_relaxed);
                        if(wp != rp) audio_active = true;
                    }
                }
                if(!any_ch)           aud_led = 0; // 빨간: 채널 없음
                else if(audio_active) aud_led = 1; // 초록: 오디오 수신 중
                else                  aud_led = 2; // 노란: 채널 있으나 수신 없음(스컬치 등)
            }

            // ── HOST 연결 끊김 시 AUD/IQ 빨간 ──
            if(link_state == 0){
                aud_led = 0;
                iq_on = false;
            }

            // 인디케이터 그리기 헬퍼: state 0=빨간, 1=초록, 2=노란
            auto draw_ind=[&](float rx, const char* txt, int state) -> float {
                ImVec2 sz=ImGui::CalcTextSize(txt);
                float x=rx-sz.x;
                ImU32 col = (state==1) ? IM_COL32(80,220,80,255)
                          : (state==2) ? IM_COL32(255,200,0,255)
                          :              IM_COL32(220,60,60,255);
                if(state>0) dl->AddText(ImVec2(x+1,ty_b),col,txt); // bold shadow
                dl->AddText(ImVec2(x,ty_b),col,txt);
                return x-14.0f;
            };
            // 클릭 가능 인디케이터 헬퍼 (state 0=빨간, 1=초록, 2=노란)
            auto click_ind=[&](float& rx2, const char* txt, int state) -> bool {
                ImVec2 sz=ImGui::CalcTextSize(txt);
                float x=rx2-sz.x;
                ImU32 col = (state==1) ? IM_COL32(80,220,80,255)
                          : (state==2) ? IM_COL32(255,200,0,255)
                          :              IM_COL32(220,60,60,255);
                if(state>0) dl->AddText(ImVec2(x+1,ty_b),col,txt);
                dl->AddText(ImVec2(x,ty_b),col,txt);
                bool clicked=ImGui::IsMouseClicked(ImGuiMouseButton_Left)&&!mouse_blocked&&
                    io.MousePos.x>=x&&io.MousePos.x<=x+sz.x&&
                    io.MousePos.y>=ty_b&&io.MousePos.y<=ty_b+sz.y;
                rx2=x-14.0f;
                return clicked;
            };
            // 오른쪽 그룹의 오버레이 토글용. click_ind 와 같지만 mouse_blocked 를
            // 보지 않는다 — df_panel_open 이 overlay_blocking() 에 들어가는 순간
            // click_ind 로는 열어둔 패널을 이 바에서 다시 눌러 닫을 수 없다.
            // (click_ind_left 가 mouse_blocked 를 무시하는 것과 같은 이유, 아래 주석 참조)
            auto click_ind_ov=[&](float& rx2, const char* txt, int state) -> bool {
                ImVec2 sz=ImGui::CalcTextSize(txt);
                float x=rx2-sz.x;
                ImU32 col = (state==1) ? IM_COL32(80,220,80,255)
                          : (state==2) ? IM_COL32(255,200,0,255)
                          :              IM_COL32(220,60,60,255);
                if(state>0) dl->AddText(ImVec2(x+1,ty_b),col,txt);
                dl->AddText(ImVec2(x,ty_b),col,txt);
                bool clicked=ImGui::IsMouseClicked(ImGuiMouseButton_Left)&&
                    io.MousePos.x>=x&&io.MousePos.x<=x+sz.x&&
                    io.MousePos.y>=ty_b&&io.MousePos.y<=ty_b+sz.y;
                rx2=x-14.0f;
                return clicked;
            };

            // ── 왼쪽>오른쪽: 서브프로그램 상태 인디케이터 (EID LOG DIGI) ─
            // 3-state: 0=닫힘(red), 1=열림+최상단(green), 2=열림+백그라운드(yellow)
            auto ov_st = [&](bool is_open, int ov_id) -> int {
                if(!is_open) return 0;
                return (top_ov() == ov_id) ? 1 : 2;
            };
            // 왼쪽>오른쪽 방향 인디케이터 헬퍼 (색상/shadow는 draw_ind와 동일)
            auto click_ind_left = [&](float& lx, const char* txt, int state) -> bool {
                ImVec2 sz=ImGui::CalcTextSize(txt);
                ImU32 col = (state==1) ? IM_COL32(80,220,80,255)
                          : (state==2) ? IM_COL32(255,200,0,255)
                          :              IM_COL32(220,60,60,255);
                if(state>0) dl->AddText(ImVec2(lx+1,ty_b),col,txt);
                dl->AddText(ImVec2(lx,ty_b),col,txt);
                // 하단바 오버레이 토글은 mouse_blocked 로 막지 않는다 — 이 바가
                // 열린 오버레이를 끄는 유일한 수단이라, 막으면 켠 창을 다시 눌러도
                // 안 꺼진다 (모든 하단 좌측 바 창의 공통 규칙: 다시 누르면 닫힘).
                bool clicked=ImGui::IsMouseClicked(ImGuiMouseButton_Left)&&
                    io.MousePos.x>=lx&&io.MousePos.x<=lx+sz.x&&
                    io.MousePos.y>=ty_b&&io.MousePos.y<=ty_b+sz.y;
                lx += sz.x + 14.0f;
                return clicked;
            };
            float lx = 8.0f;
            // Mutually-exclusive overlays — same rule as keyboard shortcuts above.
            auto bar_other_open = [&](int self) -> bool {
                if(self != 0 && v.eid_panel_open) return true;
                if(self != 1 && v.log_panel_open) return true;
                if(self != 3 && v.lwf_modal_open) return true;
                if(self != 4 && v.sig_lib_panel_open) return true;
                if(self != 5 && v.mission_modal_open) return true;
                if(self != 6 && v.demod_panel_open) return true;
                if(self != 7 && v.df_panel_open) return true;
                return false;
            };
            auto bar_try_toggle = [&](int self, bool& flag){
                if(flag){ flag = false; return true; }
                if(bar_other_open(self)) return false;
                flag = true; return true;
            };
            if(click_ind_left(lx, "SA", ov_st(v.eid_panel_open, 1))){
                if(bar_try_toggle(0, v.eid_panel_open) && v.eid_panel_open){
                    if(!v.sa_temp_path.empty() &&
                       !v.eid_computing.load() && !v.eid_data_ready.load())
                        v.eid_start(v.sa_temp_path);
                }
            }
            if(click_ind_left(lx, "LOG", ov_st(v.log_panel_open, 2))){
                bar_try_toggle(1, v.log_panel_open);
            }
            if(click_ind_left(lx, "BAND", v.band_show ? 1 : 0)){
                v.band_show = !v.band_show;
            }
            if(click_ind_left(lx, "HIST", v.lwf_modal_open ? 1 : 0)){
                bar_try_toggle(3, v.lwf_modal_open);
            }
            if(click_ind_left(lx, "LIB", ov_st(v.sig_lib_panel_open, 5))){
                if(bar_try_toggle(4, v.sig_lib_panel_open) && v.sig_lib_panel_open){
                    v.sig_lib_dirty = true;
                }
            }
            // MSN — 미션 모달 토글 (M키와 동일).
            // 켜져있으면 초록(state=1), 꺼져있으면 빨강(state=0).
            if(click_ind_left(lx, "MSN", v.mission_modal_open ? 1 : 0)){
                bar_try_toggle(5, v.mission_modal_open);
            }
            if(!bewe_modules().empty() && click_ind_left(lx, "DEMOD", ov_st(v.demod_panel_open, 7))){
                bar_try_toggle(6, v.demod_panel_open);
            }

            // 오른쪽>왼쪽: FRZ TM IQ AUD WF FFT LINK SDR
            // 토글되는 건 IQ / TM / FRZ 셋뿐 — 나머지(AUD/WF/FFT/LINK/SDR)는
            // 상태 표시등이라 누를 이유가 없다. 셋 다 대응 단축키와 동일 동작:
            //   IQ = I 키, TM = 스페이스바, FRZ = P 키
            float rx=disp_w-8.0f;

            // FRZ (클릭 가능 — P 키와 동일 동작)
            if(click_ind(rx,"FRZ", v.spectrum_pause.load() ? 1 : 0)){
                toggle_freeze();
            }

            // TM (클릭 가능 — 스페이스바와 동일 동작)
            if(click_ind(rx,"TM", tm_on ? 1 : 0)){
                toggle_tm();
            }

            // IQ (클릭 가능 — I 키와 동일 동작)
            if(click_ind(rx,"IQ", iq_on ? 1 : 0)){
                v.toggle_tm_iq();
            }

            // AUD (3색) — 표시 전용
            rx=draw_ind(rx,"AUD", aud_led);

            // WF (3색) — 표시 전용
            rx=draw_ind(rx,"WF", wf_led);

            // FFT (3색) — 표시 전용
            rx=draw_ind(rx,"FFT", fft_led);

            // LINK (3색) — 표시 전용
            // DF: 클릭하면 설정 오버레이 토글. rx 가 왼쪽으로 행진하므로 여기에
            // 넣어야 화면상 LINK 바로 오른쪽에 온다 (SDR LINK DF FFT WF ...).
            // 위 주석의 "IQ/TM/FRZ 만 토글" 은 이제 DF 도 포함이다.
            if(click_ind_ov(rx,"DF", df_state)){
                bar_try_toggle(7, v.df_panel_open);
            }
            rx=draw_ind(rx,"LINK", link_state);

            // SDR — 표시 전용
            rx=draw_ind(rx,"SDR", sdr_led);

            // FPGA — HOST 가 BladeRF 일 때만. 클릭하면 /fpga on|off 를 HOST 에 보낸다.
            // 색은 HOST 하트비트의 fpga_state (0=빨강 꺼짐, 1=초록 켜짐, 2=노랑 전환중).
            if(v.net_cli && v.net_cli->is_connected()){
                bool blade = false;
                {
                    std::lock_guard<std::mutex> lk(v.net_cli->remote_antenna_mtx);
                    blade = strncmp(v.net_cli->remote_sdr_kind, "BladeRF", 7) == 0;
                }
                if(blade){
                    const uint8_t fs = v.net_cli->remote_fpga_state.load();
                    const int fpga_led = fs == 1 ? 1 : fs == 2 ? 2 : 0;
                    if(click_ind(rx, "FPGA", fpga_led) && fs != 2)
                        v.net_cli->send_chat(fs == 1 ? "/fpga off" : "/fpga on");
                }
            }

        }
        ImGui::End();

                // Chat panel (C key toggle) HOST/JOIN unified
                // Chat panel (C key toggle) HOST/JOIN unified
        // ── mission_view LOCAL 우클릭 → main file_ctx 메뉴 트리거 옮김 ────
        // FFTViewer::pending_file_ctx 는 mission_view.cpp 가 set;
        // 여기서 소비해 메인 페이지와 동일 메뉴를 그 좌표에 띄움.
        // ── DF 측정 결과 -> 채팅 + LOG (+ HOST 면 JOIN 에게도) ──────────
        // 엔진 스레드가 pending_df_result 를 채우고 여기서 소비한다.
        // JOIN 도 거절 사유(df_post_refusal)를 이 슬롯으로 받는다 — 드레인이 없으면
        // 운용자는 눌렀는지조차 모른다.
        v.df_pump();
        if(v.pending_df_result.pending.exchange(false)){
            auto& r = v.pending_df_result;
            char line[256], logline[320];
            v.df_format_line(line,    sizeof line,    /*detailed=*/false);
            v.df_format_line(logline, sizeof logline, /*detailed=*/true);

            // 채팅창에는 성공한 측정만 넣는다. 실패(no signal / Not Available)는
            // AUTO DF 가 도는 동안 끝없이 쌓여 대화 로그를 통째로 덮는다.
            // 사유가 필요하면 로그에 그대로 남아 있다 (바로 아래 줄).
            if(v.net_cli && r.ok){
                std::lock_guard<std::mutex> lk(v.net_cli->chat_mtx);
                NetClient::ChatMsg lm{}; lm.is_error = false;
                strncpy(lm.from,"DF",31); strncpy(lm.msg,line,255);
                if((int)v.net_cli->chat_log.size() >= 200)
                    v.net_cli->chat_log.erase(v.net_cli->chat_log.begin());
                v.net_cli->chat_log.push_back(lm);
                chat_scroll_bottom = true;
            }
            bewe_log_push(r.ok?0:2, "[DF] %s\n", logline);
        }

        if(v.pending_file_ctx.pending.exchange(false)){
            file_ctx.open      = true;
            file_ctx.x         = v.pending_file_ctx.x;
            file_ctx.y         = v.pending_file_ctx.y;
            file_ctx.filepath  = v.pending_file_ctx.filepath;
            file_ctx.filename  = v.pending_file_ctx.filename;
            file_ctx.selected  = false;
            file_ctx.type      = FileCtxMenu::FT_LOCAL;
        }

        // ── 파일 우클릭 컨텍스트 메뉴 ────────────────────────────────────
        if(file_ctx.open){
            ImGui::SetNextWindowPos(ImVec2(file_ctx.x, file_ctx.y));
            ImGui::SetNextWindowSize(ImVec2(220.f, 0.f)); // 높이 자동
            ImGui::SetNextWindowBgAlpha(0.95f);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 6.f);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(6.f,6.f));
            ImGui::PushStyleColor(ImGuiCol_WindowBg, ImVec4(0.10f,0.12f,0.18f,1.f));
            ImGui::Begin("##file_ctx", nullptr,
                ImGuiWindowFlags_NoTitleBar|ImGuiWindowFlags_NoResize|
                ImGuiWindowFlags_NoMove|ImGuiWindowFlags_NoScrollbar|
                ImGuiWindowFlags_AlwaysAutoResize|ImGuiWindowFlags_NoDecoration);

            // Signal Analysis > 독립 오버레이
            if(ImGui::Selectable("  Signal Analysis")){
                v.sa_temp_path = file_ctx.filepath;
                v.eid_panel_open = true;
                // 기존 audio 재생 정지 + cursor 리셋
                v.audio_play_stop();
                v.eid_audio_cursor_sample = 0;
                // 시간 도메인 데이터 로드
                v.eid_cleanup();
                v.eid_start(file_ctx.filepath);
                // 스펙트로그램 데이터 로드 (새 파일 > 뷰 리셋)
                v.sa_cleanup();
                v.sa_mode = false;
                v.sa_view_x0=0.f; v.sa_view_x1=1.f;
                v.sa_view_y0=0.f; v.sa_view_y1=1.f;
                v.sa_start(file_ctx.filepath);
                file_ctx.open = false;
                // EID 분석 중 Del 키로 원본 파일이 삭제되는 것을 방지
                file_ctx.selected = false;
                file_ctx.filepath = "";
                file_ctx.filename = "";
            }

            // ── Info / Add Info ────────────────────────────────────────
            {
                std::string ip = file_ctx.filepath + ".info";
                bool has_info = (access(ip.c_str(), F_OK) == 0);
                if(ImGui::Selectable(has_info ? "  Info" : "  Add Info")){
                    info_modal.open = true;
                    info_modal.save_and_write = false;
                    info_modal.save_file_fn = nullptr;
                    info_modal.src_filepath.clear();
                    info_modal.filepath = file_ctx.filepath;
                    info_modal.info_path = ip;
                    info_modal.exists = has_info;
                    info_modal.utc_off_override = v.utc_offset_hours();
                    if(has_info){
                        memset(info_modal.fields, 0, sizeof(info_modal.fields));
                        info_modal.load();
                    }
                    else info_modal.autofill(file_ctx.filename);
                    info_modal.init_ext();
                    file_ctx.open = false;
                }
            }

            ImGui::Separator();

            // ── Report ────────────────────────────────────────────────
            if(ImGui::Selectable("  Report")){
                // 파일 복사 없음 — 제목 + .info 전체를 Central에 전송 (운영자 매칭 입력).
                {
                    char info_buf[1024] = {};
                    std::string ip2 = SigMF::sidecar_path(file_ctx.filepath);
                    FILE* fis = fopen(ip2.c_str(), "r");
                    if(fis){
                        size_t nr = fread(info_buf, 1, sizeof(info_buf)-1, fis);
                        info_buf[nr] = 0;
                        fclose(fis);
                    }
                    if(v.net_cli){
                        v.net_cli->cmd_report_add(file_ctx.filename.c_str(), info_buf);
                    }
                }
                file_ctx.open = false;
            }

            // ── Save DB (Central Server) ──────────────────────────────
            if(ImGui::Selectable("  Save DB")){
                // DB 저장: Central server의 ~/BEWE/DataBase/ 에 저장
                // JOIN → HOST(relay) → Central, HOST → Central(relay)
                std::string op_name = login_get_id();
                std::string fp_cap = file_ctx.filepath;
                std::string fn_cap = file_ctx.filename;
                std::string op_cap = op_name;
                // 파일 크기 미리 측정 (진행률 표시용)
                uint64_t file_total = 0;
                {
                    FILE* fmeasure = fopen(fp_cap.c_str(),"rb");
                    if(fmeasure){
                        fseek(fmeasure,0,SEEK_END);
                        file_total = (uint64_t)ftell(fmeasure);
                        fclose(fmeasure);
                    }
                }
                // file_xfers에 등록 (UI에서 진행률 표시)
                {
                    std::lock_guard<std::mutex> lk(v.file_xfer_mtx);
                    FFTViewer::FileXfer xf{};
                    xf.filename = fn_cap;
                    xf.total_bytes = file_total;
                    xf.done_bytes = 0;
                    xf.dir = FFTViewer::FileXfer::DIR_UPLOAD;
                    v.file_xfers.push_back(xf);
                }
                if(v.net_cli){
                    // JOIN: cmd_db_save (HOST→Central relay로 전달됨)
                    NetClient* cli_cap = v.net_cli;
                    auto* viewer = &v;
                    db_save_busy.fetch_add(1);
                    std::thread([cli_cap, fp_cap, op_cap, fn_cap, viewer](){
                        bool ok = cli_cap->cmd_db_save(fp_cap.c_str(), op_cap.c_str());
                        // 완료 표시 (cmd_db_save 동기 — 끝나면 done). 실패면 진행 행 제거
                        {
                            std::lock_guard<std::mutex> lk(viewer->file_xfer_mtx);
                            for(auto it=viewer->file_xfers.begin(); it!=viewer->file_xfers.end(); ++it)
                                if(it->filename == fn_cap && !it->finished){
                                    if(ok){ it->finished = true; it->done_bytes = it->total_bytes; }
                                    else viewer->file_xfers.erase(it);
                                    break;
                                }
                        }
                        if(!ok) bewe_log_push(0,"[DB] Save failed: %s\n", fn_cap.c_str());
                        db_save_busy.fetch_sub(1);
                    }).detach();
                }
                file_ctx.open = false;
            }

            ImGui::Separator();

            // Delete > 파일 삭제
            {
                ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.f,0.35f,0.35f,1.f));
                if(ImGui::Selectable("  Delete")){
                    remove(file_ctx.filepath.c_str());
                    remove(SigMF::sidecar_path(file_ctx.filepath).c_str()); // 동반 sidecar 삭제
                    auto rm_from = [&](std::vector<std::string>& v2){
                        v2.erase(std::remove(v2.begin(),v2.end(),file_ctx.filename),v2.end());
                    };
                    rm_from(rec_iq_files); rm_from(rec_audio_files);
                    {
                        std::lock_guard<std::mutex> lk(v.rec_entries_mtx);
                        v.rec_entries.erase(std::remove_if(v.rec_entries.begin(),v.rec_entries.end(),
                            [&](const FFTViewer::RecEntry& e){return e.path==file_ctx.filepath;}),
                            v.rec_entries.end());
                    }
                    file_ctx.open = false;
                }
                ImGui::PopStyleColor();
            }

            // 창 밖 클릭 또는 ESC > 닫기
            if(!ImGui::IsWindowHovered(ImGuiHoveredFlags_AllowWhenBlockedByActiveItem) &&
               ImGui::IsMouseClicked(ImGuiMouseButton_Left)){
                file_ctx.open = false;
            }
            if(ImGui::IsKeyPressed(ImGuiKey_Escape, false)){
                file_ctx.open = false;
            }

            ImGui::End();
            ImGui::PopStyleColor();
            ImGui::PopStyleVar(2);
        }

        // ── Info 모달 ─────────────────────────────────────────────────
        if(info_modal.open){
            ImVec2 center(disp_w * 0.5f, disp_h * 0.5f);
            ImGui::SetNextWindowPos(center, ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
            ImGui::SetNextWindowSize(ImVec2(500, 560), ImGuiCond_Appearing);
            ImGui::PushStyleColor(ImGuiCol_WindowBg, ImVec4(0.08f,0.08f,0.12f,0.98f));
            const char* modal_title = info_modal.save_and_write
                ? "Save File##info_modal" : "File Info##info_modal";
            ImGui::Begin(modal_title, &info_modal.open,
                ImGuiWindowFlags_NoCollapse);

            // 엔터 감지: 이 모달 내 아무 InputText에서 Enter 시 Save 처리
            bool submit = false;

            for(int i=0; i<info_modal.N_FIELDS; i++){
                ImGui::Text("%-18s", info_modal.names[i]);
                ImGui::SameLine(140);
                char id[32]; snprintf(id, sizeof(id), "##inf_%d", i);
                // 파일명(0)은 옆에 확장자 라벨 표시
                if(i == 0 && info_modal.ext_buf[0]){
                    float ext_w = ImGui::CalcTextSize(info_modal.ext_buf).x
                                + ImGui::GetStyle().ItemSpacing.x + 6.f;
                    ImGui::SetNextItemWidth(-ext_w);
                    bool e = ImGui::InputText(id, info_modal.fields[i], 256,
                        ImGuiInputTextFlags_EnterReturnsTrue);
                    ImGui::SameLine();
                    ImGui::TextDisabled("%s", info_modal.ext_buf);
                    if(e) submit = true;
                } else if(i == 13){
                    // Notes: 멀티라인 (멀티라인은 엔터가 개행)
                    ImGui::SetNextItemWidth(-1);
                    ImGui::InputTextMultiline(id, info_modal.fields[i], 256,
                        ImVec2(-1, ImGui::GetTextLineHeight()*3));
                } else {
                    ImGui::SetNextItemWidth(-1);
                    bool e = ImGui::InputText(id, info_modal.fields[i], 256,
                        ImGuiInputTextFlags_EnterReturnsTrue);
                    if(e) submit = true;
                    // Up Time(2) / Down Time(3): 포커스 잃을 때 자동 포맷 변환
                    if((i == 2 || i == 3) && ImGui::IsItemDeactivatedAfterEdit())
                        fmt_time_field(info_modal.fields[i]);
                }
            }

            ImGui::Spacing();
            ImGui::Separator();
            ImGui::Spacing();

            // ── 버튼 중앙정렬 (Save/Add + Cancel) ────────────────────
            const char* primary_label = info_modal.save_and_write ? "Add" : "Save";
            float bw = 80.f*2 + ImGui::GetStyle().ItemSpacing.x;
            ImGui::SetCursorPosX((ImGui::GetWindowWidth() - bw) * 0.5f);
            bool pressed = ImGui::Button(primary_label, ImVec2(80,0));
            ImGui::SameLine();
            bool cancelled = ImGui::Button("Cancel", ImVec2(80,0))
                          || ImGui::IsKeyPressed(ImGuiKey_Escape, false);

            if(pressed || submit){
                // 0) Up/Down Time 필드 마지막 자동 포맷 (포커스 놓치지 않은 경우 대비)
                fmt_time_field(info_modal.fields[2]);
                fmt_time_field(info_modal.fields[3]);

                // 1) Rename 수행 (fields[0] stem이 바뀌었으면)
                std::string new_path = info_modal.filepath;
                {
                    size_t slash = info_modal.filepath.rfind('/');
                    std::string dir = (slash==std::string::npos) ? "."
                                     : info_modal.filepath.substr(0, slash);
                    std::string old_base = (slash==std::string::npos)
                                     ? info_modal.filepath
                                     : info_modal.filepath.substr(slash+1);
                    size_t dot = old_base.rfind('.');
                    std::string old_stem = (dot==std::string::npos) ? old_base
                                           : old_base.substr(0, dot);
                    std::string new_stem_s = info_modal.fields[0];
                    if(new_stem_s.empty()) new_stem_s = old_stem;
                    if(new_stem_s != old_stem){
                        auto p_exists = [](const std::string& p){
                            struct stat st; return ::stat(p.c_str(), &st) == 0;
                        };
                        std::string cand = dir + "/" + new_stem_s + info_modal.ext_buf;
                        for(int n=2; p_exists(cand); n++){
                            cand = dir + "/" + new_stem_s + "_" + std::to_string(n)
                                 + info_modal.ext_buf;
                            if(n>9999) break;
                        }
                        new_path = cand;
                    }
                }

                // 2) EID Save File 플로우
                if(info_modal.save_and_write && info_modal.save_file_fn){
                    std::string written = info_modal.save_file_fn(new_path);
                    if(!written.empty()) new_path = written;
                    info_modal.filepath = new_path;
                    info_modal.info_path = new_path + ".info";
                    // 실제 저장 후 File Name 필드도 최종 stem으로 맞춤
                    {
                        size_t s = new_path.rfind('/');
                        std::string bn = (s==std::string::npos) ? new_path : new_path.substr(s+1);
                        size_t d = bn.rfind('.');
                        std::string fs = (d==std::string::npos) ? bn : bn.substr(0, d);
                        strncpy(info_modal.fields[0], fs.c_str(), 255);
                    }
                } else if(new_path != info_modal.filepath){
                    if(rename(info_modal.filepath.c_str(), new_path.c_str()) == 0){
                        // .info도 함께 이동: 새 wav 옆에 동반 (한 쌍 보장)
                        std::string new_info = new_path + ".info";
                        if(access(info_modal.info_path.c_str(), F_OK) == 0)
                            ::rename(info_modal.info_path.c_str(), new_info.c_str());
                        // IQ 는 .sigmf-meta 가 없으면 열리지 않는다 — 같이 이동
                        if(SigMF::is_sigmf_data(info_modal.filepath) && SigMF::is_sigmf_data(new_path)){
                            std::string old_meta = SigMF::sidecar_path(info_modal.filepath);
                            if(access(old_meta.c_str(), F_OK) == 0)
                                ::rename(old_meta.c_str(), SigMF::sidecar_path(new_path).c_str());
                        }
                        {
                            std::lock_guard<std::mutex> lk(v.rec_entries_mtx);
                            size_t sl = new_path.rfind('/');
                            for(auto& e : v.rec_entries)
                                if(e.path == info_modal.filepath){
                                    e.path = new_path;
                                    e.filename = (sl==std::string::npos) ? new_path : new_path.substr(sl+1);
                                }
                        }
                        info_modal.filepath = new_path;
                        info_modal.info_path = new_info;
                    }
                }

                // 3) .info 저장 (위 rename 후 새 경로에 작성)
                info_modal.save();
                info_modal.open = false;
                g_arch_rescan.store(true);  // 파일 목록도 재스캔: 옛 이름이 사라진 듯 보이는 현상 방지
            }
            if(cancelled){
                info_modal.open = false;
            }
            ImGui::End();
            ImGui::PopStyleColor();
        }

        if(chat_open){
            const float CW=360.f, CH=320.f;
            ImGui::SetNextWindowPos(ImVec2(io.DisplaySize.x-CW-10,
                                           io.DisplaySize.y-CH-TOPBAR_H-10));
            ImGui::SetNextWindowSize(ImVec2(CW,CH));
            ImGui::SetNextWindowBgAlpha(0.92f);
            // ── 포커스와 z-order 를 분리한다 ──────────────────────────────
            // 예전엔 매 프레임 무조건 SetNextWindowFocus() 를 불렀다. 그게 채팅을
            // 맨 위로 올려주긴 했지만 동시에 **포커스를 계속 뺏어서**, 채팅을 켜 둔
            // 내내 io.WantTextInput 이 true 로 굳고 메인페이지 단축키가 전부 죽었다.
            // 주파수 하나 바꾸려 해도 채팅을 닫았다 다시 켜야 했다.
            //
            // 그렇다고 포커스를 그냥 안 잡으면 이번엔 채팅이 묻힌다 — ImGui 의
            // z-order 는 제출 순서가 아니라 g.Windows 순서라 포커스 이벤트로만
            // 바뀌고, DF/SA/LOG 는 자기 열릴 때 SetNextWindowFocus() 로 맨 위에
            // 올라온 뒤 0.97 불투명으로 화면을 덮는다.
            //
            // 그래서 둘을 나눈다: 포커스는 열리는 순간에만, z-order 는 매 프레임.
            // BringWindowToDisplayFront 는 g.Windows 순서만 바꾸고 ActiveId·NavWindow
            // 는 안 건드리므로 단축키가 살아 있는 채로 채팅이 항상 보인다.
            if(!chat_was_open) ImGui::SetNextWindowFocus();
            ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding,8.f);
            ImGui::PushStyleColor(ImGuiCol_WindowBg,ImVec4(0.05f,0.07f,0.12f,1.f));
            ImGui::PushStyleColor(ImGuiCol_FrameBg,ImVec4(0.10f,0.12f,0.20f,1.f));
            ImGui::Begin("##chat",nullptr,
                ImGuiWindowFlags_NoTitleBar|ImGuiWindowFlags_NoResize|
                ImGuiWindowFlags_NoMove|ImGuiWindowFlags_NoScrollbar);

            // 매 프레임 맨 앞으로 (포커스는 안 건드린다 — 위 주석 참조).
            ImGui::BringWindowToDisplayFront(ImGui::GetCurrentWindow());

            ImGui::TextColored(ImVec4(0.4f,0.7f,1.f,1.f),"Chat");
            ImGui::Separator();

            float msg_h=CH-60.f;
            ImGui::BeginChild("##chat_msgs",ImVec2(0,msg_h),false);

            auto print_chat=[&](const char* from, const char* msg){
                const char* myname = v.net_cli ? v.net_cli->my_name : login_get_id();
                bool is_me=(strcmp(from,myname)==0);
                bool is_sys=(strcmp(from,"SYSTEM")==0);
                ImVec4 col = is_sys  ? ImVec4(1.f,0.3f,0.3f,1.f) :
                             is_me   ? ImVec4(0.3f,1.f,0.5f,1.f) :
                                       ImVec4(0.85f,0.85f,0.85f,1.f);
                ImGui::PushStyleColor(ImGuiCol_Text, col);
                ImGui::TextWrapped("[%s] %s", from, msg);
                ImGui::PopStyleColor();
            };

            if(v.net_cli){
                std::unique_lock<std::mutex> lk(v.net_cli->chat_mtx, std::try_to_lock);
                if(lk.owns_lock()){
                    for(auto& m : v.net_cli->chat_log){
                        if(m.is_error){
                            ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.f,0.3f,0.3f,1.f));
                            ImGui::TextWrapped("[%s] %s", m.from, m.msg);
                            ImGui::PopStyleColor();
                        } else {
                            print_chat(m.from, m.msg);
                        }
                    }
                    if(v.net_cli->chat_updated.exchange(false)) chat_scroll_bottom=true;
                }
            }
            if(chat_scroll_bottom){ ImGui::SetScrollHereY(1.f); chat_scroll_bottom=false; }
            ImGui::EndChild();

            ImGui::Separator();
            bool send_chat_msg=false;
            // 슬래시 명령 자동완성 목록 (입력칸 위). InputText 보다 먼저 그려야 같은
            // 프레임 콜백에서 완성 문자열이 적용된다.
            ImVec2 in_pos_c = ImGui::GetCursorScreenPos();
            bool chat_in_active = chat_in_was_active || chat_focus_input;
            const char* chat_fill = draw_chat_cmd_popup(chat_input, chat_cmd_sel,
                                                        /*early_mode=*/false, in_pos_c, CW-16.f,
                                                        chat_in_active);
            // Tab 완성 시 ImGui 기본 nav 가 포커스를 다음 위젯으로 옮기므로 다시 잡아준다.
            // 포커스 재설정은 buf 로부터 편집버퍼를 다시 초기화하므로 buf 도 같이 갱신.
            if(chat_fill){
                snprintf(chat_input, sizeof(chat_input), "%s", chat_fill);
                chat_cb.fill = chat_fill;
                chat_cb.cursor_end = true;
                chat_focus_input = true;
            }
            // 엔터 또는 외부 포커스 요청 시 InputText 포커스
            if(chat_focus_input){
                ImGui::SetKeyboardFocusHere(0);
                chat_focus_input = false;
            }
            ImGui::SetNextItemWidth(CW-16.f);
            if(ImGui::InputText("##chat_in",chat_input,sizeof(chat_input),
                               ImGuiInputTextFlags_EnterReturnsTrue | ImGuiInputTextFlags_CallbackAlways,
                               chat_input_callback, &chat_cb))
                send_chat_msg=true;
            chat_in_was_active = ImGui::IsItemActive(); // 다음 프레임 팝업 표시 판정
            // ESC 로 입력칸을 빠져나오는 건 ImGui InputText 가 이미 한다
            // (imgui_widgets.cpp 의 is_cancel → ClearActiveID). 별도 핸들러를 두면
            // 그때는 이미 비활성이라 도달하지 않는다. 그래서 채팅창을 열어 둔 채
            // ESC 한 번이면 메인 단축키로 돌아간다.

            if(send_chat_msg && chat_input[0]){
                std::string chat_str = chat_input;
                // ── 로컬 메시지 추가 헬퍼 ────────────────────────────────
                // 로컬 생성 메시지도 JOIN 의 chat_log 에 넣는다. 예전엔 host_chat_log
                // 로 갔는데 JOIN 은 그 로그를 그리지 않아 시스템 메시지가 안 보였다.
                auto push_local = [&](const char* from, const char* msg, bool is_err=false){
                    if(!v.net_cli) return;
                    std::lock_guard<std::mutex> lk(v.net_cli->chat_mtx);
                    NetClient::ChatMsg lm{}; lm.is_error=is_err;
                    strncpy(lm.from, from, 31);
                    strncpy(lm.msg,  msg,  255);
                    if((int)v.net_cli->chat_log.size() >= 200)
                        v.net_cli->chat_log.erase(v.net_cli->chat_log.begin());
                    v.net_cli->chat_log.push_back(lm);
                    chat_scroll_bottom = true;
                };
                if(chat_str[0] == '/'){
                    if(chat_str == "/Update TLEs" || chat_str == "/update_tle"
                       || chat_str == "/UpdateTLEs"){
                        push_local("System", "TLE update started ...", false);
                        push_local("System", sat_view_update_tle_status().c_str(), false);
                    } else if(chat_str == "/shutdown"){
                        // 프로그램 완전 종료
                        glfwSetWindowShouldClose(win, GLFW_TRUE);

                    } else if(chat_str == "/chassis 1 reset"){
                        // HOST 의 SDR 을 USB 재열거로 되살린다. 실제 동작은 HOST 가 한다.
                        bewe_log_push(0, "[CMD:%s] /chassis 1 reset\n", login_get_id());
                        if(v.net_cli){
                            push_local("SYSTEM", "Chassis 1 reset ...", false);
                            v.net_cli->cmd_chassis_reset();
                        }

                    } else if(chat_str == "/chassis 2 reset"){
                        // HOST 의 네트워크 스택 재시작.
                        bewe_log_push(0, "[CMD:%s] /chassis 2 reset\n", login_get_id());
                        if(v.net_cli){
                            push_local("SYSTEM", "Chassis 2 reset ...", false);
                            v.net_cli->cmd_net_reset();
                        }

                    } else if(chat_str == "/rx stop"){
                        bewe_log_push(0, "[CMD:%s] /rx stop\n", login_get_id());
                        if(v.net_cli){
                            push_local("SYSTEM", "RX stop ...", false);
                            v.net_cli->cmd_rx_stop();
                        }

                    } else if(chat_str == "/rx start"){
                        bewe_log_push(0, "[CMD:%s] /rx start\n", login_get_id());
                        if(v.net_cli){
                            push_local("SYSTEM", "RX start ...", false);
                            v.net_cli->cmd_rx_start();
                        }

                    } else if(chat_str.rfind("/mission", 0) == 0 || chat_str.rfind("/hist", 0) == 0
                              || chat_str.rfind("/powercycle", 0) == 0
                              || chat_str == "/autoscale"){
                        // HOST 가 실행해야 하는 명령 — 채팅 그대로 넘긴다.
                        // (/rx·/chassis 처럼 전용 패킷을 새로 만들지 않고 on_chat 경로 재사용.)
                        bewe_log_push(0, "[CMD:%s] %s\n", login_get_id(), chat_str.c_str());
                        if(v.net_cli){
                            v.net_cli->send_chat(chat_str.c_str());
                        } else {
                            push_local("System", "Not connected — command needs a HOST.", true);
                        }
                    } else {
                        char errmsg[280];
                        snprintf(errmsg, sizeof(errmsg), "Unknown command: %s", chat_str.c_str());
                        push_local("System", errmsg, true);
                    }
                } else {
                    // ── 일반 메시지 ──────────────────────────────────────
                    if(v.net_cli) v.net_cli->send_chat(chat_input);
                }
                chat_input[0]='\0';
                ImGui::SetWindowFocus(nullptr);
            }

            ImGui::End();
            ImGui::PopStyleColor(2); ImGui::PopStyleVar();
        }
        chat_was_open = chat_open;


        // ╔══════════════════════════════════════════════════════════════════╗
        // ║  Signal Analysis 독립 오버레이 (E키 토글)                        ║
        // ╚══════════════════════════════════════════════════════════════════╝
        if(v.eid_panel_open){
            // SA 텍스처 업로드 (right panel 없이 EID 오버레이만 열려있을 때도 동작)
            if(v.sa_pixel_ready.load()) v.sa_upload_texture();
            // 미션 모달 위로 떠올라야 ESC가 이 창에 작용.
            static bool s_sa_prev_open = false;
            bool sa_first_open = !s_sa_prev_open;
            if(sa_first_open) ImGui::SetNextWindowFocus();
            s_sa_prev_open = true;
            ImGui::SetNextWindowPos(ImVec2(0,0));
            ImGui::SetNextWindowSize(ImVec2(disp_w, disp_h - TOPBAR_H));
            ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0,0));
            ImGui::PushStyleColor(ImGuiCol_WindowBg, ImVec4(0.047f,0.047f,0.07f,0.98f));
            ImGui::Begin("##sig_analysis", nullptr,
                ImGuiWindowFlags_NoTitleBar|ImGuiWindowFlags_NoResize|
                ImGuiWindowFlags_NoMove|ImGuiWindowFlags_NoScrollbar);
            // ESC로 SA 패널 닫기 (포커스된 경우만)
            if(ImGui::IsWindowFocused(ImGuiFocusedFlags_RootAndChildWindows) &&
               ImGui::IsKeyPressed(ImGuiKey_Escape, false)){
                v.eid_panel_open = false;
                v.audio_play_stop();
            }
            ImDrawList* fg = ImGui::GetWindowDrawList();
            const float SB_H = 22.f;  // 서브바 높이
            float ov_x0 = 0.f, ov_y0 = 0.f;
            float ov_x1 = disp_w, ov_y1 = disp_h - TOPBAR_H;
            float ov_w = ov_x1 - ov_x0;

            // ── 서브바 ──────────────────────────────────────────────────
            float sb_y0 = ov_y0, sb_y1 = ov_y0 + SB_H;
            fg->AddRectFilled(ImVec2(ov_x0,sb_y0), ImVec2(ov_x1,sb_y1), IM_COL32(20,20,30,255));
            fg->AddLine(ImVec2(ov_x0,sb_y1), ImVec2(ov_x1,sb_y1), IM_COL32(60,60,80,255));

            // 서브바 버튼
            struct SaBtn { const char* lbl; int mode; ImU32 col; };
            SaBtn sa_btns[] = {
                {"Spectrogram", 0, IM_COL32(255,200,80,255)},
                {"Amp",         1, IM_COL32(80,255,140,255)},
                {"Freq",        2, IM_COL32(255,120,200,255)},
                {"Phase",       3, IM_COL32(255,220,80,255)},
                {"I/Q",         4, IM_COL32(80,180,255,255)},
                {"Const",       5, IM_COL32(200,80,255,255)},
                {"Audio",       8, IM_COL32(80,255,200,255)},
                {"Power",       6, IM_COL32(255,100,100,255)},
                {"Bits",        7, IM_COL32(120,220,255,255)},
            };
            float bx = ov_x0 + 8.f;
            float btn_ty = sb_y0 + 3.f;
            for(auto& b : sa_btns){
                ImVec2 tsz = ImGui::CalcTextSize(b.lbl);
                bool active = (v.eid_view_mode == b.mode);
                bool hov = (io.MousePos.x >= bx && io.MousePos.x <= bx + tsz.x + 2 &&
                            io.MousePos.y >= sb_y0 && io.MousePos.y < sb_y1);
                ImU32 col = active ? b.col : (hov ? IM_COL32(160,160,180,255) : IM_COL32(110,110,130,255));
                fg->AddText(ImVec2(bx, btn_ty), col, b.lbl);
                if(hov && ImGui::IsMouseClicked(ImGuiMouseButton_Left)){
                    int prev_mode = v.eid_view_mode;
                    v.eid_view_mode = b.mode;
                    // 뷰 전환 시 줌 상태 동기화: 스펙트로그램 ↔ 시간 도메인
                    double eid_total = (double)v.eid_total_samples;
                    if(eid_total > 0){
                        if(prev_mode == 0 && b.mode != 0){
                            // 스펙트로그램 > 시간 도메인: UV > 샘플 인덱스
                            v.eid_view_t0 = v.sa_view_y0 * eid_total;
                            v.eid_view_t1 = v.sa_view_y1 * eid_total;
                        } else if(prev_mode != 0 && b.mode == 0){
                            // 시간 도메인 > 스펙트로그램: 샘플 인덱스 > UV
                            v.sa_view_y0 = (float)(v.eid_view_t0 / eid_total);
                            v.sa_view_y1 = (float)(v.eid_view_t1 / eid_total);
                            v.sa_view_y0 = std::max(0.f, std::min(1.f, v.sa_view_y0));
                            v.sa_view_y1 = std::max(0.f, std::min(1.f, v.sa_view_y1));
                        }
                    }
                }
                bx += tsz.x + 14.f;
            }

            // FFT size + Window 콤보 (Spectrogram 모드일 때만)
            if(v.eid_view_mode == 0){
                bool computing = v.sa_computing.load();
                float combo_y = sb_y0 + (SB_H - ImGui::GetFontSize() - 4)/2;

                // ── FFT size 콤보 (닫기 버튼 왼쪽) ──────────────────────
                static const int fft_sizes[] = {32,64,128,256,512,1024,2048,4096,8192};
                static const char* fft_labels[] = {"32","64","128","256","512","1024","2048","4096","8192"};
                char cur_fft[16]; snprintf(cur_fft,16,"%d",v.sa_fft_size);
                float fft_combo_w = 62;
                float fft_combo_x = ov_x1 - fft_combo_w - 30.f; // 닫기 버튼 공간 확보
                ImGui::SetCursorScreenPos(ImVec2(fft_combo_x, combo_y));
                ImGui::SetNextItemWidth(fft_combo_w);
                ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(4,2));
                if(computing) ImGui::BeginDisabled();
                if(ImGui::BeginCombo("##ov_fft", cur_fft)){
                    for(int i=0;i<9;i++){
                        bool sel = (v.sa_fft_size == fft_sizes[i]);
                        if(ImGui::Selectable(fft_labels[i], sel)){
                            if(v.sa_fft_size != fft_sizes[i]){
                                v.sa_fft_size = fft_sizes[i];
                                v.sa_recompute_from_iq(true);
                            }
                        }
                    }
                    ImGui::EndCombo();
                }
                if(computing) ImGui::EndDisabled();
                ImGui::PopStyleVar();
                fg->AddText(ImVec2(fft_combo_x - ImGui::CalcTextSize("FFT").x - 6, btn_ty),
                            IM_COL32(130,130,150,255), "FFT");

                // ── Window 콤보 (FFT 왼쪽) ───────────────────────────────
                static const char* win_labels[] = {"Blackman-Harris","Hann","Nuttall"};
                const char* cur_win = win_labels[v.sa_window_type < 3 ? v.sa_window_type : 0];
                float win_combo_w = 120;
                float win_combo_x = fft_combo_x - ImGui::CalcTextSize("FFT").x - win_combo_w - 20;
                ImGui::SetCursorScreenPos(ImVec2(win_combo_x, combo_y));
                ImGui::SetNextItemWidth(win_combo_w);
                ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(4,2));
                if(computing) ImGui::BeginDisabled();
                if(ImGui::BeginCombo("##ov_win", cur_win)){
                    for(int i=0;i<3;i++){
                        bool sel = (v.sa_window_type == i);
                        if(ImGui::Selectable(win_labels[i], sel)){
                            if(v.sa_window_type != i){
                                v.sa_window_type = i;
                                v.sa_recompute_from_iq(true);
                            }
                        }
                    }
                    ImGui::EndCombo();
                }
                if(computing) ImGui::EndDisabled();
                ImGui::PopStyleVar();
                fg->AddText(ImVec2(win_combo_x - ImGui::CalcTextSize("Window").x - 6, btn_ty),
                            IM_COL32(130,130,150,255), "Window");
            }

            // Phase 모드: Sweep line 슬라이더 (우측 정렬)
            if(v.eid_view_mode == 3){
                float max_hz = v.eid_sample_rate > 0 ? (float)v.eid_sample_rate * 0.5f : 10000.f;
                ImVec2 swp_tsz = ImGui::CalcTextSize("Sweep");
                float combo_w = 160;
                float combo_x = ov_x1 - combo_w - 8.f;
                float swp_lx = combo_x - swp_tsz.x - 8.f;
                float combo_y = sb_y0 + (SB_H - ImGui::GetFontSize() - 4)/2;
                fg->AddText(ImVec2(swp_lx, btn_ty), IM_COL32(255,200,80,255), "Sweep");
                ImGui::SetCursorScreenPos(ImVec2(combo_x, combo_y));
                ImGui::SetNextItemWidth(combo_w);
                ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(4,2));
                ImGui::SliderFloat("##sweep_hz", &v.eid_phase_detrend_hz, -max_hz, max_hz, "%.1f Hz");
                bool sweep_hovered = ImGui::IsItemHovered();
                if(sweep_hovered && ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left))
                    v.eid_phase_detrend_hz = 0.0f;
                if(sweep_hovered && io.MouseWheel != 0.f){
                    v.eid_phase_detrend_hz += io.MouseWheel * 1.0f;
                    v.eid_phase_detrend_hz = std::max(-max_hz, std::min(max_hz, v.eid_phase_detrend_hz));
                }
                if(sweep_hovered){
                    if(ImGui::IsKeyPressed(ImGuiKey_RightArrow,true))
                        v.eid_phase_detrend_hz = std::min(max_hz, v.eid_phase_detrend_hz + 1.0f);
                    if(ImGui::IsKeyPressed(ImGuiKey_LeftArrow,true))
                        v.eid_phase_detrend_hz = std::max(-max_hz, v.eid_phase_detrend_hz - 1.0f);
                    if(ImGui::IsKeyPressed(ImGuiKey_UpArrow,true))
                        v.eid_phase_detrend_hz = std::min(max_hz, v.eid_phase_detrend_hz + 10.0f);
                    if(ImGui::IsKeyPressed(ImGuiKey_DownArrow,true))
                        v.eid_phase_detrend_hz = std::max(-max_hz, v.eid_phase_detrend_hz - 10.0f);
                }
                ImGui::PopStyleVar();
            }

            // 1~9 키로 뷰 전환 (뷰 동기화 포함) — EID가 가장 상단일 때만
            if(!io.WantTextInput && top_ov() == 1){
                int new_mode=-1;
                if(ImGui::IsKeyPressed(ImGuiKey_1,false)) new_mode=0;
                if(ImGui::IsKeyPressed(ImGuiKey_2,false)) new_mode=1;
                if(ImGui::IsKeyPressed(ImGuiKey_3,false)) new_mode=2;
                if(ImGui::IsKeyPressed(ImGuiKey_4,false)) new_mode=3;
                if(ImGui::IsKeyPressed(ImGuiKey_5,false)) new_mode=4;
                if(ImGui::IsKeyPressed(ImGuiKey_6,false)) new_mode=5;
                if(ImGui::IsKeyPressed(ImGuiKey_7,false)) new_mode=8; // Audio
                if(ImGui::IsKeyPressed(ImGuiKey_8,false)) new_mode=6; // Power
                if(ImGui::IsKeyPressed(ImGuiKey_9,false)) new_mode=7; // Bits
                if(new_mode>=0 && new_mode!=v.eid_view_mode){
                    int prev=v.eid_view_mode;
                    v.eid_view_mode=new_mode;
                    double et=(double)v.eid_total_samples;
                    if(et>0){
                        if(prev==0 && new_mode!=0){
                            v.eid_view_t0=v.sa_view_y0*et;
                            v.eid_view_t1=v.sa_view_y1*et;
                        } else if(prev!=0 && new_mode==0){
                            v.sa_view_y0=(float)(v.eid_view_t0/et);
                            v.sa_view_y1=(float)(v.eid_view_t1/et);
                            v.sa_view_y0=std::max(0.f,std::min(1.f,v.sa_view_y0));
                            v.sa_view_y1=std::max(0.f,std::min(1.f,v.sa_view_y1));
                        }
                    }
                }
            }

            // ── 콘텐츠 영역 ────────────────────────────────────────────
            float ca_y0 = sb_y1;
            float ca_y1 = ov_y1;
            float ca_h  = ca_y1 - ca_y0;

            int eid_mode = v.eid_view_mode;

            // 태그 컨텍스트 메뉴 상태 (spectrogram/time-domain 공유)
            static struct {
                bool open=false; float x=0,y=0; int tag_idx=-1;
                bool renaming=false; bool rename_focused=false; char rename_buf[32]={};
                bool is_pending=false; // true=임시 영역 메뉴, false=확정 태그 메뉴
            } eid_tag_ctx;

            // Spectrogram 빈 영역 우클릭 > Save File 메뉴
            static struct { bool open=false; float x=0,y=0; } eid_save_ctx;

            // ── Ctrl+Z: Undo / Ctrl+Shift+Z: Redo ──────────────────────
            if(v.eid_data_ready.load() && !io.WantTextInput){
                if(io.KeyCtrl && !io.KeyShift && ImGui::IsKeyPressed(ImGuiKey_Z, false)){
                    v.eid_do_undo();
                    eid_tag_ctx.open=false;
                }
                if(io.KeyCtrl && io.KeyShift && ImGui::IsKeyPressed(ImGuiKey_Z, false)){
                    v.eid_do_redo();
                    eid_tag_ctx.open=false;
                }
            }

            // ── 로딩 ────────────────────────────────────────────────────
            bool loading = v.eid_computing.load() || (eid_mode == 0 && v.sa_computing.load());
            if(loading){
                v.eid_anim_timer += io.DeltaTime;
                int dots = ((int)(v.eid_anim_timer / 0.5f) % 3) + 1;
                char msg[32]; snprintf(msg, sizeof(msg), "Loading %.*s", dots, "...");
                ImVec2 msz = ImGui::CalcTextSize(msg);
                fg->AddText(ImVec2(ov_x0+(ov_w-msz.x)/2, ca_y0+(ca_h-msz.y)/2),
                            IM_COL32(255,100,180,255), msg);

            // ── Spectrogram 모드 (mode 0) ─── 가로: X=시간, Y=주파수 ────
            } else if(eid_mode == 0){
                if(v.sa_texture){
                    const float LM = 60.f, RM = 10.f, TM = 24.f, BM = 30.f;
                    float ea_x0 = ov_x0 + LM, ea_y0 = ca_y0 + TM;
                    float ea_x1 = ov_x1 - RM, ea_y1 = ca_y1 - BM;
                    float ea_w = ea_x1 - ea_x0, ea_h = ea_y1 - ea_y0;

                    if(ea_w > 10.f && ea_h > 10.f){

                    // 파일 정보 헤더
                    {
                        uint32_t sr = v.sa_sample_rate > 0 ? v.sa_sample_rate : 1;
                        double total_time = (double)v.sa_total_rows * v.sa_actual_fft_n / sr;
                        double visible_time = (v.sa_view_y1 - v.sa_view_y0) * total_time;
                        char hdr[256];
                        if(v.sa_center_freq_hz > 0)
                            snprintf(hdr, sizeof(hdr), "Duration: %.4fs | CF: %.3f MHz", visible_time, v.sa_center_freq_hz/1e6);
                        else
                            snprintf(hdr, sizeof(hdr), "Duration: %.4fs", visible_time);
                        fg->AddText(ImVec2(ea_x0, ca_y0 + 4), IM_COL32(160,160,180,220), hdr);
                        // 선택된 태그 PRI/PRF (spectrogram)
                        {
                            float hx = ea_x0 + ImGui::CalcTextSize(hdr).x + 12.f;
                            uint32_t esr = v.eid_sample_rate > 0 ? v.eid_sample_rate : 1;
                            for(auto& tag : v.eid_tags){
                                if(!tag.selected) continue;
                                double tdur = (tag.s1-tag.s0)/(double)esr;
                                double tdur_us = tdur*1e6, trate = tdur>0?1.0/tdur:0;
                                char ti[128]; snprintf(ti,sizeof(ti),"| PRI:%.2fus PRF:%.0fHz PD:%.2fus Baud:%.0f",
                                                       tdur_us,trate,tdur_us,trate);
                                fg->AddText(ImVec2(hx,ca_y0+4),IM_COL32(255,200,100,255),ti);
                                hx+=ImGui::CalcTextSize(ti).x+10.f;
                                if(tag.auto_pulse_count>=2){
                                    char ai[96]; snprintf(ai,sizeof(ai),"[Auto] PRI:%.2fus PRF:%.0fHz Pulses:%d",
                                                          tag.auto_pri_us,tag.auto_prf_hz,tag.auto_pulse_count);
                                    fg->AddText(ImVec2(hx,ca_y0+4),IM_COL32(100,220,255,255),ai);
                                }
                                break;
                            }
                        }
                        if(!v.sa_temp_path.empty()){
                            const char* fn=v.sa_temp_path.c_str();
                            const char* sep=strrchr(fn,'/'); if(sep) fn=sep+1;
                            ImVec2 fsz=ImGui::CalcTextSize(fn);
                            fg->AddText(ImVec2(ea_x1-fsz.x, ca_y0+4), IM_COL32(160,160,180,220), fn);
                        }
                    }

                    // 배경
                    fg->AddRectFilled(ImVec2(ea_x0, ea_y0), ImVec2(ea_x1, ea_y1), IM_COL32(8,8,12,255));

                    // 스펙트로그램 텍스처
                    ImTextureID tid = (ImTextureID)(intptr_t)v.sa_texture;
                    float fy0 = v.sa_view_x0, fy1 = v.sa_view_x1;
                    float tx0 = v.sa_view_y0, tx1 = v.sa_view_y1;
                    ImVec2 uv_tl(fy1, tx0), uv_tr(fy1, tx1);
                    ImVec2 uv_br(fy0, tx1), uv_bl(fy0, tx0);
                    fg->AddImageQuad(tid,
                        ImVec2(ea_x0, ea_y0), ImVec2(ea_x1, ea_y0),
                        ImVec2(ea_x1, ea_y1), ImVec2(ea_x0, ea_y1),
                        uv_tl, uv_tr, uv_br, uv_bl);

                    // Y축 라벨 (주파수 MHz) - top=고주파, bottom=저주파
                    {
                        double sr_d = v.sa_sample_rate > 0 ? (double)v.sa_sample_rate : 1.0;
                        double cf = v.sa_center_freq_hz > 0 ? (double)v.sa_center_freq_hz : sr_d * 0.5;
                        double freq_lo = cf - sr_d * 0.5;
                        double vis_flo = freq_lo + fy0 * sr_d;
                        double vis_fhi = freq_lo + fy1 * sr_d;
                        int n_divs = std::max(2, std::min(10, (int)(ea_h / 50.f)));
                        for(int i = 0; i <= n_divs; i++){
                            float frac = (float)i / n_divs;
                            float yy = ea_y0 + frac * ea_h;
                            double freq_val = vis_fhi - frac * (vis_fhi - vis_flo);
                            // 그리드 라인 제거 — 라벨만 유지
                            char lbl[32];
                            if(v.sa_center_freq_hz > 0)
                                snprintf(lbl, sizeof(lbl), "%.3f", freq_val / 1e6);
                            else
                                snprintf(lbl, sizeof(lbl), "%.1f", freq_val);
                            ImVec2 tsz = ImGui::CalcTextSize(lbl);
                            fg->AddText(ImVec2(ea_x0 - tsz.x - 4, yy - tsz.y * 0.5f), IM_COL32(150,150,180,255), lbl);
                        }
                    }

                    // X축 라벨 (시간)
                    if(v.sa_total_rows > 0 && v.sa_actual_fft_n > 0 && v.sa_sample_rate > 0){
                        uint32_t sr = v.sa_sample_rate;
                        double row_sec = (double)v.sa_actual_fft_n / (double)sr;
                        double total_sec = v.sa_total_rows * row_sec;
                        double t0_sec = tx0 * total_sec;
                        double t1_sec = tx1 * total_sec;
                        double dt = t1_sec - t0_sec;

                        int n_divs = std::max(2, std::min(10, (int)(ea_w / 120.f)));
                        // nice step
                        double raw_step = dt / n_divs;
                        double mag = pow(10.0, floor(log10(raw_step)));
                        double nm = raw_step / mag;
                        double nice_step = (nm<=1.0)?1.0*mag : (nm<=2.0)?2.0*mag : (nm<=5.0)?5.0*mag : 10.0*mag;
                        double t_start = ceil(t0_sec / nice_step) * nice_step;

                        const char* unit = "s"; double ud = 1.0;
                        if(dt < 0.001){ unit = "us"; ud = 1e-6; }
                        else if(dt < 1.0){ unit = "ms"; ud = 1e-3; }

                        for(double ts = t_start; ts <= t1_sec + nice_step*0.1; ts += nice_step){
                            float frac_t = (float)((ts - t0_sec) / dt);
                            float xx = ea_x0 + frac_t * ea_w;
                            if(xx < ea_x0 || xx > ea_x1) continue;
                            // 그리드 라인 제거 — 라벨만 유지
                            char lbl[32]; snprintf(lbl, sizeof(lbl), "%.4g%s", ts / ud, unit);
                            ImVec2 tsz = ImGui::CalcTextSize(lbl);
                            fg->AddText(ImVec2(xx - tsz.x*0.5f, ea_y1+4), IM_COL32(130,130,160,255), lbl);
                        }
                    }

                    // 테두리
                    fg->AddRect(ImVec2(ea_x0, ea_y0), ImVec2(ea_x1, ea_y1), IM_COL32(60,60,80,255));

                    // 스크롤 줌 (시간축 = 화면 X)
                    ImVec2 mp = io.MousePos;
                    bool in_sa = (mp.x >= ea_x0 && mp.x < ea_x1 && mp.y >= ea_y0 && mp.y < ea_y1);
                    // 스펙트로그램 줌 > eid_view 동기화 헬퍼
                    auto sync_sa_to_eid = [&](){
                        double et = (double)v.eid_total_samples;
                        if(et > 0){ v.eid_view_t0 = v.sa_view_y0 * et; v.eid_view_t1 = v.sa_view_y1 * et; }
                    };

                    if(in_sa && io.MouseWheel != 0.f){
                        float zf = (io.MouseWheel > 0) ? 0.8f : 1.25f;
                        if(io.KeyCtrl){
                            // Ctrl+wheel = Y(주파수)축 cursor-anchored zoom
                            // Screen Y=0(top) → sa_view_x1, Y=ea_h(bottom) → sa_view_x0.
                            float frac_y = (mp.y - ea_y0) / ea_h;
                            if(frac_y < 0) frac_y = 0; else if(frac_y > 1) frac_y = 1;
                            float old_span = v.sa_view_x1 - v.sa_view_x0;
                            float mf = v.sa_view_x1 - frac_y * old_span;
                            float new_span = old_span * zf;
                            v.sa_view_x1 = mf + frac_y * new_span;
                            v.sa_view_x0 = v.sa_view_x1 - new_span;
                            if(v.sa_view_x0 < 0.f){ v.sa_view_x1 -= v.sa_view_x0; v.sa_view_x0 = 0.f; }
                            if(v.sa_view_x1 > 1.f){ v.sa_view_x0 -= (v.sa_view_x1 - 1.f); v.sa_view_x1 = 1.f; }
                            v.sa_view_x0 = std::max(0.f, v.sa_view_x0);
                            v.sa_view_x1 = std::min(1.f, v.sa_view_x1);
                            if(v.sa_view_x1 - v.sa_view_x0 < 0.001f){
                                float mid = (v.sa_view_x0 + v.sa_view_x1) * 0.5f;
                                v.sa_view_x0 = mid - 0.0005f; v.sa_view_x1 = mid + 0.0005f;
                            }
                        } else {
                            // 일반 wheel = X(시간)축 cursor-anchored zoom (기존 동작)
                            float frac = (mp.x - ea_x0) / ea_w;
                            float mt = v.sa_view_y0 + frac * (v.sa_view_y1 - v.sa_view_y0);
                            float new_range = (v.sa_view_y1 - v.sa_view_y0) * zf;
                            v.sa_view_y0 = mt - frac * new_range;
                            v.sa_view_y1 = mt + (1.0f - frac) * new_range;
                            if(v.sa_view_y0 < 0.f){ v.sa_view_y1 -= v.sa_view_y0; v.sa_view_y0 = 0.f; }
                            if(v.sa_view_y1 > 1.f){ v.sa_view_y0 -= (v.sa_view_y1 - 1.f); v.sa_view_y1 = 1.f; }
                            v.sa_view_y0 = std::max(0.f, v.sa_view_y0);
                            v.sa_view_y1 = std::min(1.f, v.sa_view_y1);
                            sync_sa_to_eid();
                        }
                    }

                    // Ctrl+좌클릭 드래그: Y축 (주파수) 줌 = BPF
                    static bool sa_ctrl_drag = false;
                    static float sa_ctrl_sy0 = 0, sa_ctrl_sy1 = 0;
                    if(in_sa && io.KeyCtrl && ImGui::IsMouseClicked(ImGuiMouseButton_Left)){
                        sa_ctrl_drag=true; sa_ctrl_sy0=mp.y; sa_ctrl_sy1=mp.y;
                    }
                    if(sa_ctrl_drag){
                        if(ImGui::IsMouseDown(ImGuiMouseButton_Left)){
                            sa_ctrl_sy1=mp.y;
                            float sy0=std::max(ea_y0,std::min(sa_ctrl_sy0,sa_ctrl_sy1));
                            float sy1=std::min(ea_y1,std::max(sa_ctrl_sy0,sa_ctrl_sy1));
                            if(sy1-sy0>1.f){
                                fg->AddRectFilled(ImVec2(ea_x0,sy0),ImVec2(ea_x1,sy1),IM_COL32(100,200,255,40));
                                fg->AddRect(ImVec2(ea_x0,sy0),ImVec2(ea_x1,sy1),IM_COL32(100,200,255,160),0.f,0,1.f);
                                // 주파수 범위 표시
                                double sr_d=v.sa_sample_rate>0?(double)v.sa_sample_rate:1.0;
                                double cf=v.sa_center_freq_hz>0?(double)v.sa_center_freq_hz:sr_d*0.5;
                                double freq_lo_full=cf-sr_d*0.5;
                                float fy0v=v.sa_view_x0,fy1v=v.sa_view_x1;
                                double vis_flo=freq_lo_full+fy0v*sr_d, vis_fhi=freq_lo_full+fy1v*sr_d;
                                float ft=(sy0-ea_y0)/ea_h, fb=(sy1-ea_y0)/ea_h;
                                double f_hi=vis_fhi-ft*(vis_fhi-vis_flo), f_lo=vis_fhi-fb*(vis_fhi-vis_flo);
                                double bw_hz=f_hi-f_lo;
                                char fi[96];
                                if(bw_hz>=1e6) snprintf(fi,sizeof(fi),"BPF: %.3f - %.3f MHz  |  BW: %.3f MHz",f_lo/1e6,f_hi/1e6,bw_hz/1e6);
                                else if(bw_hz>=1e3) snprintf(fi,sizeof(fi),"BPF: %.3f - %.3f MHz  |  BW: %.1f kHz",f_lo/1e6,f_hi/1e6,bw_hz/1e3);
                                else snprintf(fi,sizeof(fi),"BPF: %.3f - %.3f MHz  |  BW: %.1f Hz",f_lo/1e6,f_hi/1e6,bw_hz);
                                ImVec2 tsz=ImGui::CalcTextSize(fi);
                                float tx2=ea_x0+(ea_w-tsz.x)*0.5f;
                                float ty2=sy0+(sy1-sy0-tsz.y)*0.5f;
                                fg->AddRectFilled(ImVec2(tx2-2,ty2-1),ImVec2(tx2+tsz.x+2,ty2+tsz.y+1),IM_COL32(0,0,0,180),3.f);
                                fg->AddText(ImVec2(tx2,ty2),IM_COL32(100,200,255,255),fi);
                            }
                        } else {
                            sa_ctrl_drag=false;
                            float sy0=std::min(sa_ctrl_sy0,sa_ctrl_sy1);
                            float sy1=std::max(sa_ctrl_sy0,sa_ctrl_sy1);
                            if(sy1-sy0>5.f){
                                v.eid_push_undo();
                                v.sa_view_history.push_back({v.sa_view_x0,v.sa_view_x1,v.sa_view_y0,v.sa_view_y1,true});
                                float frac_top=(sy0-ea_y0)/ea_h;
                                float frac_bot=(sy1-ea_y0)/ea_h;
                                float new_x1=v.sa_view_x1-frac_top*(v.sa_view_x1-v.sa_view_x0);
                                float new_x0=v.sa_view_x1-frac_bot*(v.sa_view_x1-v.sa_view_x0);
                                new_x0=std::max(0.f,new_x0);
                                new_x1=std::min(1.f,new_x1);
                                v.eid_apply_bpf(new_x0,new_x1);
                                v.sa_view_x0=0.f; v.sa_view_x1=1.f;
                            }
                        }
                    }

                    // 좌클릭 드래그 줌 (시간축 = X축)
                    static bool sa_sel_drag = false;
                    static float sa_sel_sx0 = 0, sa_sel_sx1 = 0;
                    if(in_sa && !io.KeyCtrl && ImGui::IsMouseClicked(ImGuiMouseButton_Left)){
                        sa_sel_drag=true; sa_sel_sx0=mp.x; sa_sel_sx1=mp.x;
                    }
                    if(sa_sel_drag){
                        if(ImGui::IsMouseDown(ImGuiMouseButton_Left)){
                            sa_sel_sx1=mp.x;
                            float sx0=std::max(ea_x0,std::min(sa_sel_sx0,sa_sel_sx1));
                            float sx1=std::min(ea_x1,std::max(sa_sel_sx0,sa_sel_sx1));
                            if(sx1-sx0>1.f){
                                fg->AddRectFilled(ImVec2(sx0,ea_y0),ImVec2(sx1,ea_y1),IM_COL32(200,200,220,50));
                                fg->AddRect(ImVec2(sx0,ea_y0),ImVec2(sx1,ea_y1),IM_COL32(200,200,220,160),0.f,0,1.f);
                            }
                        } else {
                            sa_sel_drag=false;
                            float sx0=std::min(sa_sel_sx0,sa_sel_sx1);
                            float sx1=std::max(sa_sel_sx0,sa_sel_sx1);
                            if(sx1-sx0>5.f){
                                v.eid_push_undo(false);  // 뷰 줌만 — IQ 미변경 (light)
                                v.sa_view_history.push_back({v.sa_view_x0,v.sa_view_x1,v.sa_view_y0,v.sa_view_y1,false});
                                float f0=v.sa_view_y0+((sx0-ea_x0)/ea_w)*(v.sa_view_y1-v.sa_view_y0);
                                float f1=v.sa_view_y0+((sx1-ea_x0)/ea_w)*(v.sa_view_y1-v.sa_view_y0);
                                v.sa_view_y0=std::max(0.f,f0);
                                v.sa_view_y1=std::min(1.f,f1);
                                sync_sa_to_eid();
                            }
                        }
                    }

                    // 우클릭: 드래그>임시 선택 영역, 클릭>컨텍스트 메뉴
                    static bool sa_tag_drag = false;
                    static float sa_tag_dx0 = 0, sa_tag_dx1 = 0;
                    if(in_sa && ImGui::IsMouseClicked(ImGuiMouseButton_Right) && !eid_tag_ctx.open){
                        sa_tag_drag=true; sa_tag_dx0=mp.x; sa_tag_dx1=mp.x;
                    }
                    if(sa_tag_drag && ImGui::IsMouseDown(ImGuiMouseButton_Right)){
                        sa_tag_dx1=mp.x;
                        float sx0=std::max(ea_x0,std::min(sa_tag_dx0,sa_tag_dx1));
                        float sx1=std::min(ea_x1,std::max(sa_tag_dx0,sa_tag_dx1));
                        if(sx1-sx0>1.f){
                            fg->AddRectFilled(ImVec2(sx0,ea_y0),ImVec2(sx1,ea_y1),IM_COL32(200,200,220,40));
                            fg->AddRect(ImVec2(sx0,ea_y0),ImVec2(sx1,ea_y1),IM_COL32(200,200,220,160),0.f,0,1.f);
                        }
                    }
                    if(sa_tag_drag && ImGui::IsMouseReleased(ImGuiMouseButton_Right)){
                        sa_tag_drag=false;
                        float dx=fabsf(sa_tag_dx1-sa_tag_dx0);
                        if(dx>5.f){
                            // 임시 선택 영역으로 저장 (태그 즉시 생성 안 함)
                            float sx0=std::max(ea_x0,std::min(sa_tag_dx0,sa_tag_dx1));
                            float sx1=std::min(ea_x1,std::max(sa_tag_dx0,sa_tag_dx1));
                            double total=(double)v.eid_total_samples;
                            if(total>0){
                                float uv0=v.sa_view_y0+((sx0-ea_x0)/ea_w)*(v.sa_view_y1-v.sa_view_y0);
                                float uv1=v.sa_view_y0+((sx1-ea_x0)/ea_w)*(v.sa_view_y1-v.sa_view_y0);
                                v.eid_pending_s0=std::max(0.0,(double)uv0*total);
                                v.eid_pending_s1=std::min(total,(double)uv1*total);
                                v.eid_pending_active=true;
                            }
                        } else {
                            // 짧은 클릭: 임시 영역 내부 → 컨텍스트 메뉴, 태그 위 → 태그 메뉴, 밖 → undo
                            double total=(double)v.eid_total_samples;
                            if(total>0){
                                float uv=v.sa_view_y0+((mp.x-ea_x0)/ea_w)*(v.sa_view_y1-v.sa_view_y0);
                                double click_s=uv*total;
                                // 임시 영역 내부 클릭 확인
                                bool in_pending = v.eid_pending_active &&
                                                  click_s>=v.eid_pending_s0 && click_s<=v.eid_pending_s1;
                                if(in_pending){
                                    eid_tag_ctx.open=true; eid_tag_ctx.x=mp.x; eid_tag_ctx.y=mp.y;
                                    eid_tag_ctx.tag_idx=-1; eid_tag_ctx.renaming=false;
                                    eid_tag_ctx.is_pending=true;
                                } else {
                                    int hit_tag=-1;
                                    for(int ti=0;ti<(int)v.eid_tags.size();ti++)
                                        if(click_s>=v.eid_tags[ti].s0&&click_s<=v.eid_tags[ti].s1){ hit_tag=ti; break; }
                                    if(hit_tag>=0){
                                        eid_tag_ctx.open=true; eid_tag_ctx.x=mp.x; eid_tag_ctx.y=mp.y;
                                        eid_tag_ctx.tag_idx=hit_tag; eid_tag_ctx.renaming=false;
                                        eid_tag_ctx.is_pending=false;
                                        strncpy(eid_tag_ctx.rename_buf,v.eid_tags[hit_tag].label,31);
                                    } else {
                                        // 빈 영역 단순 클릭: Save File 메뉴
                                        v.eid_pending_active=false;
                                        eid_save_ctx.open=true;
                                        eid_save_ctx.x=mp.x; eid_save_ctx.y=mp.y;
                                    }
                                }
                            } else {
                                v.eid_pending_active=false;
                            }
                        }
                    }
                    // 임시 선택 영역 렌더링 (드래그 중 아닐 때도 유지)
                    if(v.eid_pending_active && !sa_tag_drag){
                        double total=(double)v.eid_total_samples;
                        if(total>0){
                            float uv0=(float)(v.eid_pending_s0/total);
                            float uv1=(float)(v.eid_pending_s1/total);
                            float px0=ea_x0+((uv0-v.sa_view_y0)/(v.sa_view_y1-v.sa_view_y0))*ea_w;
                            float px1=ea_x0+((uv1-v.sa_view_y0)/(v.sa_view_y1-v.sa_view_y0))*ea_w;
                            px0=std::max(ea_x0,std::min(ea_x1,px0));
                            px1=std::max(ea_x0,std::min(ea_x1,px1));
                            if(px1>px0+1.f){
                                fg->AddRectFilled(ImVec2(px0,ea_y0),ImVec2(px1,ea_y1),IM_COL32(200,200,220,30));
                                fg->AddRect(ImVec2(px0,ea_y0),ImVec2(px1,ea_y1),IM_COL32(200,200,220,140),0.f,0,1.f);
                            }
                        }
                    }

                    // Home 키: 전체 보기
                    if(in_sa && ImGui::IsKeyPressed(ImGuiKey_Home,false)){
                        // BPF 해제(eid_undo_bpf)는 push 없는 유일한 IQ 변경 경로 —
                        // light 엔트리 정합성 위해 FULL 스냅샷 선행 (Home 도 undo 가능해짐)
                        if(v.eid_bpf_active) v.eid_push_undo();
                        v.sa_view_y0=0.f; v.sa_view_y1=1.f;
                        v.sa_view_x0=0.f; v.sa_view_x1=1.f;
                        v.sa_view_history.clear();
                        if(v.eid_bpf_active) v.eid_undo_bpf();
                        sync_sa_to_eid();
                    }

                    // Delete 키 / 더블클릭: 임시 영역 또는 태그 삭제 (마우스 위치 기반)
                    auto sa_delete_at = [&](double ms){
                        if(v.eid_pending_active && ms>=v.eid_pending_s0 && ms<=v.eid_pending_s1){
                            v.eid_push_undo(false);  // 태그/영역만 — IQ 미변경 (light)
                            v.eid_pending_active=false;
                        } else {
                            for(auto it=v.eid_tags.begin();it!=v.eid_tags.end();++it){
                                if(ms>=it->s0&&ms<=it->s1){ v.eid_push_undo(false); v.eid_tags.erase(it); break; }
                            }
                        }
                    };
                    if(in_sa && ImGui::IsKeyPressed(ImGuiKey_Delete,false)){
                        double total=(double)v.eid_total_samples;
                        if(total>0){
                            float uv=v.sa_view_y0+((mp.x-ea_x0)/ea_w)*(v.sa_view_y1-v.sa_view_y0);
                            sa_delete_at(uv*total);
                        }
                    }
                    if(in_sa && ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left)){
                        double total=(double)v.eid_total_samples;
                        if(total>0){
                            float uv=v.sa_view_y0+((mp.x-ea_x0)/ea_w)*(v.sa_view_y1-v.sa_view_y0);
                            sa_delete_at(uv*total);
                        }
                        sa_sel_drag=false; // 더블클릭 시 줌 드래그 시작 방지
                    }

                    // 커서 오버레이 (십자선 + Freq/Time 정보)
                    if(in_sa){
                        fg->AddLine(ImVec2(mp.x,ea_y0),ImVec2(mp.x,ea_y1),IM_COL32(255,255,255,60));
                        fg->AddLine(ImVec2(ea_x0,mp.y),ImVec2(ea_x1,mp.y),IM_COL32(255,255,255,60));

                        if(v.sa_center_freq_hz > 0 && v.sa_actual_fft_n > 0 && v.sa_sample_rate > 0){
                            float fx = (mp.x - ea_x0) / ea_w;
                            float fy = (mp.y - ea_y0) / ea_h;
                            float tv = v.sa_view_y0 + fx * (v.sa_view_y1 - v.sa_view_y0);
                            float fu = v.sa_view_x1 - fy * (v.sa_view_x1 - v.sa_view_x0);
                            double freq_hz = (double)v.sa_center_freq_hz - (double)v.sa_sample_rate*0.5 + fu*(double)v.sa_sample_rate;
                            double row_sec = (double)v.sa_actual_fft_n / (double)v.sa_sample_rate;
                            double t_off = tv * v.sa_total_rows * row_sec;
                            time_t ta = (time_t)(v.sa_start_time + (int64_t)t_off);
                            struct tm tmv; KST::to_tm(ta, tmv);
                            char tb[16]="--:--:--";
                            strftime(tb, sizeof(tb), "%H:%M:%S", &tmv);
                            char fb[32]; snprintf(fb, sizeof(fb), "Freq : %.3fMHz", freq_hz/1e6);
                            char tt[32]; snprintf(tt, sizeof(tt), "Time : %s", tb);
                            float fw = std::max(ImGui::CalcTextSize(fb).x, ImGui::CalcTextSize(tt).x);
                            float fh = ImGui::GetFontSize() * 2.5f;
                            float ox = ea_x1 - fw - 14.f, oy = ea_y0 + 8.f;
                            fg->AddRectFilled(ImVec2(ox-4,oy-2), ImVec2(ox+fw+4,oy+fh), IM_COL32(0,0,0,180), 4.f);
                            fg->AddText(ImVec2(ox,oy), IM_COL32(200,230,255,255), fb);
                            fg->AddText(ImVec2(ox,oy+ImGui::GetFontSize()+2.f), IM_COL32(200,230,255,255), tt);
                        }
                    }

                    } // end if(ea_w > 10 && ea_h > 10)
                } else {
                    const char* msg = "No spectrogram data";
                    ImVec2 msz = ImGui::CalcTextSize(msg);
                    fg->AddText(ImVec2(ov_x0+(ov_w-msz.x)/2, ca_y0+(ca_h-msz.y)/2),
                                IM_COL32(100,100,120,255), msg);
                }

            // ── Constellation 모드 (mode 5) ─────────────────────────────
            } else if(eid_mode == 5 && v.eid_data_ready.load()){
                const float LM=60.f, RM=10.f, TM=54.f, BM=16.f; // 컨트롤 상단 이동: TM 확보, BM 축소
                float ea_x0=ov_x0+LM, ea_y0=ca_y0+TM;
                float ea_x1=ov_x1-RM, ea_y1=ca_y1-BM;
                float ea_w=ea_x1-ea_x0, ea_h=ea_y1-ea_y0;
                if(ea_w>10.f && ea_h>10.f){
                    uint32_t sr=v.eid_sample_rate>0?v.eid_sample_rate:1;

                    // 뷰 범위 사용 (다른 모드와 동기화)
                    int64_t vw0=(int64_t)v.eid_view_t0;
                    int64_t vw1=(int64_t)v.eid_view_t1;
                    if(vw0<0) vw0=0;
                    if(vw1>v.eid_total_samples) vw1=v.eid_total_samples;
                    if(vw1<=vw0){ vw0=0; vw1=v.eid_total_samples; }
                    int64_t view_n=vw1-vw0;

                    // 서브윈도우: 설정값(eid_const_win)은 보존하고 실제 렌더 윈도우만
                    // 가용 데이터(view_n)로 클램프. eid_const_win 자체를 깎으면 여는 순간
                    // view_n=0 → 64 로 ratchet 되어 데이터가 쌓여도 영영 안 올라온다.
                    int win_eff=std::max(64,std::min(v.eid_const_win,(int)view_n));

                    // 자동 재생
                    if(v.eid_const_playing){
                        float speed=(float)sr*0.05f;
                        v.eid_const_pos+=speed*io.DeltaTime*10.0;
                        if(v.eid_const_pos+win_eff>=(double)vw1)
                            v.eid_const_pos=(double)vw0;
                    }
                    // 클램프 (뷰 범위 내)
                    v.eid_const_pos=std::max((double)vw0,std::min(v.eid_const_pos,
                        (double)(vw1-win_eff)));

                    // 파일명만 우하단에 표시.
                    if(!v.sa_temp_path.empty()){
                        const char* fn=v.sa_temp_path.c_str();
                        const char* sep=strrchr(fn,'/'); if(sep) fn=sep+1;
                        ImVec2 fsz=ImGui::CalcTextSize(fn);
                        fg->AddText(ImVec2(ea_x1-fsz.x,ca_y1-15),IM_COL32(160,160,180,220),fn);
                    }
                    // 정사각형 플롯 영역
                    float side=std::min(ea_w,ea_h);
                    float plot_cx=ea_x0+ea_w*0.5f, plot_cy=ea_y0+ea_h*0.5f;
                    float px0=plot_cx-side*0.5f, py0=plot_cy-side*0.5f;
                    float px1=plot_cx+side*0.5f, py1=plot_cy+side*0.5f;

                    // 윈도우 범위 & 데시메이션
                    int64_t w0=(int64_t)v.eid_const_pos;
                    int64_t w1=std::min((int64_t)(w0+win_eff),v.eid_total_samples);
                    int64_t win_n=w1-w0;
                    int64_t step=std::max((int64_t)1,win_n/30000);

                    // Phase 탭의 Sweep 값을 캐리어 오프셋으로 사용
                    double phase_inc=2.0*M_PI*v.eid_phase_detrend_hz/(double)sr;

                    // 스케일: 수동줌이면 자동스케일용 전체 윈도우 스캔 자체를 생략
                    // (auto_scale 은 자동 모드에서만 계산·사용 — 휠 전환 경로 포함)
                    float auto_scale=0.0f;
                    float scale;
                    if(v.eid_const_zoom>0.0f){
                        scale=side*0.5f*v.eid_const_zoom;
                    } else {
                        // 자동 스케일: 현재 윈도우의 IQ 최대 진폭 계산
                        float max_amp=0.0f;
                        for(int64_t s=w0;s<w1;s+=step){
                            float ri=v.eid_ch_i[s], rq=v.eid_ch_q[s];
                            float amp=ri*ri+rq*rq;
                            if(amp>max_amp) max_amp=amp;
                        }
                        max_amp=sqrtf(max_amp);
                        if(max_amp<1e-9f) max_amp=1.0f;
                        auto_scale=side*0.45f/max_amp;
                        scale=auto_scale;
                    }

                    // 배경
                    fg->AddRectFilled(ImVec2(px0,py0),ImVec2(px1,py1),IM_COL32(8,8,12,255));
                    // 십자 축선
                    fg->AddLine(ImVec2(px0,plot_cy),ImVec2(px1,plot_cy),IM_COL32(60,60,80,180));
                    fg->AddLine(ImVec2(plot_cx,py0),ImVec2(plot_cx,py1),IM_COL32(60,60,80,180));
                    // 격자 (0.25 간격)
                    for(int g=1;g<=3;g++){
                        float off=g*0.25f*side*0.5f;
                        fg->AddLine(ImVec2(plot_cx+off,py0),ImVec2(plot_cx+off,py1),IM_COL32(40,40,55,100));
                        fg->AddLine(ImVec2(plot_cx-off,py0),ImVec2(plot_cx-off,py1),IM_COL32(40,40,55,100));
                        fg->AddLine(ImVec2(px0,plot_cy+off),ImVec2(px1,plot_cy+off),IM_COL32(40,40,55,100));
                        fg->AddLine(ImVec2(px0,plot_cy-off),ImVec2(px1,plot_cy-off),IM_COL32(40,40,55,100));
                    }
                    // 단위원
                    fg->AddCircle(ImVec2(plot_cx,plot_cy),side*0.5f,IM_COL32(80,80,120,120),64,1.f);
                    // 축 라벨
                    fg->AddText(ImVec2(px1+4,plot_cy-7),IM_COL32(150,150,180,255),"I");
                    fg->AddText(ImVec2(plot_cx-4,py0-16),IM_COL32(150,150,180,255),"Q");

                    // 데이터 플로팅 (캐리어 제거)
                    fg->PushClipRect(ImVec2(px0,py0),ImVec2(px1,py1),true);
                    if(phase_inc==0.0){
                        // 회전 없음 — 점당 cos/sin 생략 fast path
                        for(int64_t s=w0;s<w1;s+=step){
                            float ri=v.eid_ch_i[s], rq=v.eid_ch_q[s];
                            float sx=plot_cx+ri*scale;
                            float sy=plot_cy-rq*scale;
                            fg->AddRectFilled(ImVec2(sx-1.5f,sy-1.5f),ImVec2(sx+1.5f,sy+1.5f),IM_COL32(80,255,140,120)); // 비-AA 사각 (원 대비 정점 1/10)
                        }
                    } else {
                        // 점당 cos/sin 대신 Givens 회전 점화식 (첫 점 theta=0, emit 후 회전)
                        double dth=-phase_inc*(double)step;
                        double dct=cos(dth), dst=sin(dth);
                        double ct=1.0, st=0.0;
                        for(int64_t s=w0;s<w1;s+=step){
                            float ri=v.eid_ch_i[s], rq=v.eid_ch_q[s];
                            float iv=ri*(float)ct-rq*(float)st;
                            float qv=ri*(float)st+rq*(float)ct;
                            float sx=plot_cx+iv*scale;
                            float sy=plot_cy-qv*scale;
                            fg->AddRectFilled(ImVec2(sx-1.5f,sy-1.5f),ImVec2(sx+1.5f,sy+1.5f),IM_COL32(80,255,140,120)); // 비-AA 사각 (원 대비 정점 1/10)
                            double nct=ct*dct-st*dst;
                            st=ct*dst+st*dct; ct=nct;
                        }
                    }
                    fg->PopClipRect();
                    // 테두리
                    fg->AddRect(ImVec2(px0,py0),ImVec2(px1,py1),IM_COL32(60,60,80,255));

                    // ── 상단(좌) 컨트롤: Play/Pause + 슬라이더 + Window + Sync ──
                    float ctrl_y=ca_y0+4.f;
                    ImGui::SetCursorScreenPos(ImVec2(ea_x0,ctrl_y));
                    if(ImGui::SmallButton(v.eid_const_playing?"||":" > ")){
                        v.eid_const_playing=!v.eid_const_playing;
                    }
                    ImGui::SameLine(0,8);
                    // 위치 슬라이더 (뷰 범위 내에서)
                    float slider_w=ea_w-240.f;
                    if(slider_w<50.f) slider_w=50.f;
                    ImGui::SetNextItemWidth(slider_w);
                    float pos_f=(float)v.eid_const_pos;
                    float pos_min_f=(float)vw0;
                    float pos_max_f=(float)std::max((int64_t)1,vw1-(int64_t)win_eff);
                    if(ImGui::SliderFloat("##const_pos",&pos_f,pos_min_f,pos_max_f,"")){
                        v.eid_const_pos=(double)pos_f;
                    }
                    if(ImGui::IsItemActive()) v.eid_const_playing=false;
                    ImGui::SameLine(0,8);
                    // Window 크기 콤보
                    ImGui::Text("Win:"); ImGui::SameLine(0,4);
                    {
                        const int wsizes[]={64,128,256,512,1024,2048,4096,8192,16384,32768,65536};
                        int cur_idx=4;
                        for(int i=0;i<11;i++) if(wsizes[i]==v.eid_const_win) cur_idx=i;
                        char wl[16]; snprintf(wl,sizeof(wl),"%d",v.eid_const_win);
                        ImGui::SetNextItemWidth(80.f);
                        if(ImGui::BeginCombo("##const_win",wl,ImGuiComboFlags_NoArrowButton)){
                            for(int i=0;i<11;i++){
                                // view_n 보다 큰 사이즈도 선택 허용 (렌더는 win_eff로 클램프)
                                char ll[16]; snprintf(ll,sizeof(ll),"%d",wsizes[i]);
                                bool is_sel=(wsizes[i]==v.eid_const_win);
                                if(ImGui::Selectable(ll,is_sel))
                                    v.eid_const_win=wsizes[i];
                                if(is_sel) ImGui::SetItemDefaultFocus();
                            }
                            ImGui::EndCombo();
                        }
                    }
                    // 마우스 휠로 줌 조절 (플롯 위에서)
                    ImVec2 mp2=io.MousePos;
                    if(mp2.x>=px0&&mp2.x<=px1&&mp2.y>=py0&&mp2.y<=py1){
                        if(io.MouseWheel!=0.f){
                            if(v.eid_const_zoom<=0.0f)
                                v.eid_const_zoom=auto_scale/(side*0.5f);
                            float factor=io.MouseWheel>0?1.25f:0.8f;
                            v.eid_const_zoom*=factor;
                            v.eid_const_zoom=std::max(0.001f,std::min(v.eid_const_zoom,10000.f));
                        }
                        if(ImGui::IsMouseDoubleClicked(0))
                            v.eid_const_zoom=0.0f;
                    }
                }

            // ── Audio 모드 (mode 8): WAV 재생 + bipolar waveform + cursor ──
            } else if(eid_mode == 8 && v.eid_data_ready.load()){
                const float LM=20.f, RM=10.f, TM=24.f, BM=30.f;
                float ea_x0=ov_x0+LM, ea_y0=ca_y0+TM;
                float ea_x1=ov_x1-RM, ea_y1=ca_y1-BM;
                float ea_w=ea_x1-ea_x0, ea_h=ea_y1-ea_y0;
                if(ea_w>10.f && ea_h>10.f){
                    uint32_t sr=v.eid_sample_rate; if(sr==0) sr=1;
                    ImDrawList* fg2=ImGui::GetForegroundDrawList();

                    // 배경
                    fg2->AddRectFilled(ImVec2(ea_x0,ea_y0), ImVec2(ea_x1,ea_y1),
                                       IM_COL32(22,22,28,255));
                    fg2->AddRect(ImVec2(ea_x0,ea_y0), ImVec2(ea_x1,ea_y1),
                                 IM_COL32(60,60,80,255));

                    // ── 상단 컨트롤: IQ 파일이면 AM/FM 복조 선택 (재생은 Space) ──
                    // 우측 정렬 + 좌상단 시간표시(ca_y0+4)와 같은 Y 로 위아래 정렬.
                    if(v.eid_is_iq){
                        ImGuiStyle& _st=ImGui::GetStyle(); float _fp=_st.FramePadding.x;
                        auto _bw=[&](const char* t){ return ImGui::CalcTextSize(t).x + _fp*2.f; };
                        float _btot=_bw("AM")+4.f+_bw("FM");
                        float _bx=ea_x1-_btot; if(_bx<ea_x0) _bx=ea_x0;
                        ImGui::SetCursorScreenPos(ImVec2(_bx, ca_y0+4.f));
                        auto modebtn=[&](const char* lbl, int m){
                            bool on=(v.eid_audio_demod==m);
                            if(on) ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.20f,0.50f,0.80f,1.f));
                            if(ImGui::SmallButton(lbl) && v.eid_audio_demod!=m){
                                v.eid_audio_demod=m;
                                if(v.audio_play_active()){   // 재생 중 전환 → 현 위치에서 새 복조로 재시작
                                    double pos=(double)v.audio_play_pos_sec();
                                    v.audio_play_stop(); v.eid_audio_play(pos);
                                }
                            }
                            if(on) ImGui::PopStyleColor();
                        };
                        modebtn("AM",0); ImGui::SameLine(0,4); modebtn("FM",1);
                    }

                    double vt0=v.eid_view_t0, vt1=v.eid_view_t1;
                    double vis_samp=vt1-vt0; if(vis_samp<1.0) vis_samp=1.0;
                    int pixels=(int)ea_w; if(pixels<1) pixels=1;
                    double spp=vis_samp/pixels;

                    float y_mid  = (ea_y0 + ea_y1) * 0.5f;
                    float half_h = (ea_y1 - ea_y0) * 0.5f;
                    // 파형이 쓰는 실제 반높이 — 상하 20%씩 헤드룸 (여유)
                    float usable_h = half_h * 0.6f;

                    // 시간 포맷 헬퍼: MM:SS.ss 또는 H:MM:SS.ss
                    auto fmt_time = [](double t_sec, char* buf, size_t bufsz, bool subsec){
                        if(t_sec < 0) t_sec = 0;
                        int h = (int)(t_sec / 3600.0);
                        int m = (int)((t_sec - h*3600.0) / 60.0);
                        double s = t_sec - h*3600.0 - m*60.0;
                        if(h > 0){
                            if(subsec) snprintf(buf,bufsz,"%d:%02d:%05.2f",h,m,s);
                            else       snprintf(buf,bufsz,"%d:%02d:%02d",h,m,(int)s);
                        } else if(subsec){
                            snprintf(buf,bufsz,"%02d:%05.2f",m,s);
                        } else {
                            snprintf(buf,bufsz,"%02d:%02d",m,(int)s);
                        }
                    };

                    // 중앙선 (0 기준선)
                    fg2->AddLine(ImVec2(ea_x0,y_mid), ImVec2(ea_x1,y_mid),
                                 IM_COL32(70,70,90,255));

                    // X축 시간 그리드 + MM:SS 라벨 (상단)
                    {
                        double t0s=(double)vt0/sr, t1s=(double)vt1/sr, dts=t1s-t0s;
                        double rs = dts / std::max(2.0, (double)(pixels/120));
                        double mg = pow(10.0, floor(log10(rs)));
                        double nm = rs/mg;
                        double ns = (nm<=1.0)?1.0*mg:(nm<=2.0)?2.0*mg
                                  :(nm<=5.0)?5.0*mg:10.0*mg;
                        if(ns < 0.001) ns = 0.001; // 최소 1ms
                        double su = ceil(t0s/ns)*ns;
                        bool subsec = (dts < 10.0);
                        for(double ts=su; ts<=t1s+ns*0.5; ts+=ns){
                            float xx=ea_x0+(float)((ts*sr-vt0)/vis_samp)*ea_w;
                            if(xx<ea_x0||xx>ea_x1) continue;
                            fg2->AddLine(ImVec2(xx,ea_y0), ImVec2(xx,ea_y1),
                                         IM_COL32(40,40,55,255));
                            char lbl[32]; fmt_time(ts, lbl, sizeof(lbl), subsec);
                            ImVec2 tsz=ImGui::CalcTextSize(lbl);
                            fg2->AddText(ImVec2(xx-tsz.x*0.5f, ea_y1+4),
                                         IM_COL32(130,130,160,255), lbl);
                        }
                    }

                    // Waveform (Audacity 스타일) — Peak(반투명) + RMS(진함)
                    // 픽셀당 min/max(peak)와 RMS를 동시에 계산해서 이중 렌더링
                    fg2->PushClipRect(ImVec2(ea_x0,ea_y0), ImVec2(ea_x1,ea_y1), true);
                    {
                        const auto& ch = v.eid_ch_i;
                        int64_t total = (int64_t)ch.size();
                        if(total > 0){
                            const ImU32 col_rms = IM_COL32(240,70,70,255); // RMS 진한 빨강
                            if(spp<=1.0){
                                // 픽셀당 샘플 1개 이하 — 그냥 라인 한 줄
                                static thread_local std::vector<ImVec2> pts;
                                pts.clear();
                                int64_t s0c=std::max((int64_t)0,(int64_t)vt0);
                                int64_t s1c=std::min(total,(int64_t)ceil(vt1)+1);
                                pts.reserve((size_t)(s1c-s0c));
                                for(int64_t s=s0c; s<s1c; s++){
                                    float val = ch[s];
                                    if(val<-1.f) val=-1.f;
                                    if(val>1.f)  val=1.f;
                                    float yy = y_mid - val*usable_h;
                                    float xx = ea_x0 + (float)((s-vt0)/vis_samp)*ea_w;
                                    pts.push_back(ImVec2(xx,yy));
                                }
                                if(pts.size()>=2)
                                    fg2->AddPolyline(pts.data(),(int)pts.size(),
                                                     col_rms,ImDrawFlags_None,1.2f);
                            } else {
                                // 픽셀당 여러 샘플 — Peak + RMS 이중 렌더링
                                // per-pixel RMS 컬럼 캐시: 뷰/데이터 그대로면 전체 재스캔 생략
                                // (rms 값만 캐시 — y_mid/usable_h 는 매 프레임 geometry 에서)
                                static thread_local std::vector<float> au_rms;
                                static thread_local double au_vt0=-1.0, au_vt1=-1.0;
                                static thread_local int au_px=-1;
                                static thread_local uint64_t au_gen=(uint64_t)-1;
                                static thread_local int64_t au_total=-1;
                                static thread_local std::string au_path;
                                bool au_ok = au_vt0==vt0 && au_vt1==vt1 && au_px==pixels
                                          && au_gen==v.eid_edit_gen
                                          && au_total==v.eid_total_samples
                                          && au_path==v.sa_temp_path
                                          && (int)au_rms.size()==pixels;
                                if(!au_ok){
                                    au_rms.resize(pixels);
                                    for(int px=0; px<pixels; px++){
                                        int64_t s0=(int64_t)(vt0+px*spp);
                                        int64_t s1=(int64_t)(vt0+(px+1)*spp);
                                        s0=std::max((int64_t)0,std::min(s0,total-1));
                                        s1=std::max(s0+1,std::min(s1,total));
                                        double sum_sq=0.0; int64_t n=0;
                                        for(int64_t s=s0; s<s1; s++){
                                            float val=ch[s];
                                            sum_sq += (double)val*val;
                                            n++;
                                        }
                                        float rms = (n>0) ? (float)sqrt(sum_sq/(double)n) : 0.f;
                                        if(rms>1.f) rms=1.f;
                                        au_rms[px]=rms;
                                    }
                                    au_vt0=vt0; au_vt1=vt1; au_px=pixels;
                                    au_gen=v.eid_edit_gen; au_total=v.eid_total_samples;
                                    au_path=v.sa_temp_path;
                                }
                                for(int px=0; px<pixels; px++){
                                    float rms=au_rms[px];
                                    // RMS 수직 막대 — 말하는 구간이 두툼하게 부풀어 오름
                                    float y_hi_rms = y_mid - rms*usable_h;
                                    float y_lo_rms = y_mid + rms*usable_h;
                                    fg2->AddRectFilled(ImVec2((float)(ea_x0+px),     y_hi_rms),
                                                       ImVec2((float)(ea_x0+px+1.f), y_lo_rms),
                                                       col_rms);
                                }
                            }
                        }
                    }

                    // 재생 중 BPF 등 IQ 수정 발생 → 현 위치에서 새 복조로 자동 재시작
                    if(v.eid_is_iq && v.audio_play_active() && v.eid_iq_tmp_gen != v.eid_edit_gen){
                        double pos = (double)v.audio_play_pos_sec();
                        v.audio_play_stop();
                        v.eid_audio_play(pos);
                    }
                    // 재생 중이면 cursor = 현재 재생 위치로 실시간 동기화
                    if(v.audio_play_active()){
                        double pos_sec = (double)v.audio_play_pos_sec();
                        v.eid_audio_cursor_sample = (int64_t)(pos_sec * sr);
                    }

                    // Cursor 밴드 + 중심선 (노란색) — 재생 중이면 자연스럽게 움직임
                    {
                        int64_t cs = v.eid_audio_cursor_sample;
                        if(cs >= (int64_t)vt0 && cs <= (int64_t)vt1){
                            float cxp = ea_x0 + (float)(((double)cs-vt0)/vis_samp)*ea_w;
                            fg2->AddRectFilled(ImVec2(cxp-3,ea_y0),
                                               ImVec2(cxp+3,ea_y1),
                                               IM_COL32(255,235,80,40));
                            fg2->AddLine(ImVec2(cxp,ea_y0), ImVec2(cxp,ea_y1),
                                         IM_COL32(255,235,80,255), 1.5f);
                        }
                    }
                    fg2->PopClipRect();

                    // 상태 헤더 (PLAY/PAUSE + cursor - total)
                    {
                        bool is_playing = v.audio_play_active() && !v.audio_play_paused();
                        const char* state = is_playing ? "PLAY" : "PAUSE";
                        ImU32 scol = is_playing ? IM_COL32(80,255,140,255)
                                                : IM_COL32(255,180,80,255);
                        double cs_sec    = (double)v.eid_audio_cursor_sample / sr;
                        double total_sec = (double)v.eid_total_samples / sr;
                        char ct[32]; fmt_time(cs_sec,    ct, sizeof(ct), true);
                        char tt[32]; fmt_time(total_sec, tt, sizeof(tt), true);
                        char info[128];
                        snprintf(info, sizeof(info), "%s   %s - %s", state, ct, tt);
                        fg2->AddText(ImVec2(ov_x0+8, ca_y0+4), scol, info);
                    }

                    // ── 인터랙션 ──
                    bool hov = (io.MousePos.x >= ea_x0 && io.MousePos.x <= ea_x1
                             && io.MousePos.y >= ea_y0 && io.MousePos.y <= ea_y1);

                    // 마우스 휠 → X축 줌 (마우스 위치 기준)
                    if(hov && io.MouseWheel != 0.f){
                        double zoom_f = (io.MouseWheel > 0) ? 0.8 : 1.25;
                        double mouse_t = vt0 + ((io.MousePos.x - ea_x0) / ea_w) * vis_samp;
                        double frac = (mouse_t - vt0) / vis_samp;
                        if(frac < 0.0) frac = 0.0;
                        if(frac > 1.0) frac = 1.0;
                        double new_vis = vis_samp * zoom_f;
                        double nt0 = mouse_t - new_vis * frac;
                        double nt1 = nt0 + new_vis;
                        if(nt0 < 0){ nt1 -= nt0; nt0 = 0; }
                        if(nt1 > (double)v.eid_total_samples){
                            nt0 -= (nt1 - (double)v.eid_total_samples);
                            nt1 = (double)v.eid_total_samples;
                        }
                        nt0 = std::max(0.0, nt0);
                        nt1 = std::min((double)v.eid_total_samples, nt1);
                        if(nt1 - nt0 < 32.0){
                            double mid = (nt0 + nt1) * 0.5;
                            nt0 = mid - 16.0; nt1 = mid + 16.0;
                        }
                        v.eid_view_t0 = nt0;
                        v.eid_view_t1 = nt1;
                    }

                    // 좌클릭 → cursor 설정 (재생 중이면 정지 후 새 위치 대기)
                    if(hov && ImGui::IsMouseClicked(ImGuiMouseButton_Left)){
                        double sx = vt0 + ((io.MousePos.x - ea_x0) / ea_w) * vis_samp;
                        if(sx<0) sx=0;
                        if(sx>(double)v.eid_total_samples) sx=(double)v.eid_total_samples;
                        v.eid_audio_cursor_sample = (int64_t)sx;
                        if(v.audio_play_active()) v.audio_play_stop();
                    }

                    // 스페이스 → 재생/일시정지 토글
                    if(!io.WantTextInput && ImGui::IsKeyPressed(ImGuiKey_Space, false)){
                        if(!v.audio_play_active()){
                            double off_sec = (double)v.eid_audio_cursor_sample / sr;
                            v.eid_audio_play(off_sec);   // IQ면 AM/FM 복조, 아니면 원본
                        } else if(v.audio_play_paused()){
                            v.audio_play_resume();
                        } else {
                            v.audio_play_pause();
                        }
                    }
                }

            // ── M-th Power Spectrum 모드 (mode 6) ────────────────────────
            } else if(eid_mode == 6 && v.eid_data_ready.load()){
                const float LM=60.f, RM=10.f, TM=24.f, BM=50.f;
                float ea_x0=ov_x0+LM, ea_y0=ca_y0+TM;
                float ea_x1=ov_x1-RM, ea_y1=ca_y1-BM;
                float ea_w=ea_x1-ea_x0, ea_h=ea_y1-ea_y0;
                if(ea_w>10.f && ea_h>10.f){
                    uint32_t sr=v.eid_sample_rate;
                    if(sr==0) sr=1;
                    ImDrawList* fg=ImGui::GetForegroundDrawList();

                    // 현재 뷰 범위 사용 (다른 모드에서 줌한 상태 그대로)
                    int64_t pw0=(int64_t)v.eid_view_t0;
                    int64_t pw1=(int64_t)v.eid_view_t1;
                    if(pw0<0) pw0=0;
                    if(pw1>v.eid_total_samples) pw1=v.eid_total_samples;
                    if(pw1<=pw0){ pw0=0; pw1=v.eid_total_samples; }
                    int64_t pwin=pw1-pw0;

                    int fft_n=v.eid_power_fft_n;
                    int M=v.eid_power_order;

                    // 헤더 정보
                    {
                        double t0_ms=pw0/(double)sr*1000.0;
                        double t1_ms=pw1/(double)sr*1000.0;
                        char hdr[256];
                        snprintf(hdr,sizeof(hdr),"M=%d  |  FFT: %d  |  %.1f-%.1fms (%lld samp)  |  CF: %.3f MHz",
                            M, fft_n, t0_ms, t1_ms, (long long)pwin,
                            v.eid_center_freq_hz/1e6);
                        fg->AddText(ImVec2(ea_x0,ca_y0+4),IM_COL32(200,200,220,255),hdr);
                        if(!v.sa_temp_path.empty()){
                            const char* fn=v.sa_temp_path.c_str();
                            const char* sep=strrchr(fn,'/'); if(sep) fn=sep+1;
                            ImVec2 fsz=ImGui::CalcTextSize(fn);
                            fg->AddText(ImVec2(ea_x1-fsz.x,ca_y0+4),IM_COL32(160,160,180,220),fn);
                        }
                    }

                    // M-th power FFT 계산 — (pw0,pw1,fft_n,M,...) 키 캐시:
                    // 뷰/파라미터/데이터 그대로면 풀 FFT 파이프라인 재계산 생략
                    static thread_local std::vector<float> psd_db;
                    static thread_local int pw_n_avg=0;
                    static thread_local int64_t pw_c0=-1, pw_c1=-1;
                    static thread_local int pw_cfft=-1, pw_cM=-1;
                    static thread_local uint64_t pw_cgen=(uint64_t)-1;
                    static thread_local int64_t pw_ctotal=-1;
                    static thread_local std::string pw_cpath;
                    // fftwf plan/버퍼 + Nuttall 윈도우는 fft_n 변경 시에만 재생성
                    static thread_local fftwf_complex* pw_fin=nullptr;
                    static thread_local fftwf_complex* pw_fout=nullptr;
                    static thread_local fftwf_plan pw_plan=nullptr;
                    static thread_local int pw_plan_n=-1;
                    static thread_local std::vector<float> pw_win;
                    static thread_local uint64_t pw_calc_gen=0;   // psd_db 재계산 세대 (피크 캐시용)
                    bool pw_ok = pw_c0==pw0 && pw_c1==pw1 && pw_cfft==fft_n && pw_cM==M
                              && pw_cgen==v.eid_edit_gen && pw_ctotal==v.eid_total_samples
                              && pw_cpath==v.sa_temp_path
                              && (int)psd_db.size()==fft_n;
                    if(!pw_ok){
                        pw_calc_gen++;
                        std::vector<float> psd(fft_n,0.f);
                        pw_n_avg=0;
                        if(pwin>=fft_n){
                            if(pw_plan_n!=fft_n){
                                if(pw_plan) bewe_fftw_destroy(pw_plan);
                                if(pw_fin)  fftwf_free(pw_fin);
                                if(pw_fout) fftwf_free(pw_fout);
                                pw_fin=(fftwf_complex*)fftwf_malloc(sizeof(fftwf_complex)*fft_n);
                                pw_fout=(fftwf_complex*)fftwf_malloc(sizeof(fftwf_complex)*fft_n);
                                pw_plan=bewe_fftw_locked([&]{ return fftwf_plan_dft_1d(fft_n,pw_fin,pw_fout,FFTW_FORWARD,FFTW_ESTIMATE); });
                                pw_win.resize(fft_n);
                                for(int i=0;i<fft_n;i++){
                                    double x=2.0*M_PI*i/(fft_n-1);
                                    pw_win[i]=(float)(0.35875-0.48829*cos(x)+0.14128*cos(2*x)-0.01168*cos(3*x));
                                }
                                pw_plan_n=fft_n;
                            }
                            int hop=fft_n/2; if(hop<1)hop=1;
                            for(int64_t seg=pw0; seg+fft_n<=pw1; seg+=hop){
                                for(int i=0;i<fft_n;i++){
                                    float ri=v.eid_ch_i[seg+i], rq=v.eid_ch_q[seg+i];
                                    float zr=ri, zi=rq;
                                    for(int p=1;p<M;p++){
                                        float nr=zr*ri-zi*rq;
                                        float ni=zr*rq+zi*ri;
                                        zr=nr; zi=ni;
                                    }
                                    pw_fin[i][0]=zr*pw_win[i];
                                    pw_fin[i][1]=zi*pw_win[i];
                                }
                                fftwf_execute(pw_plan);
                                for(int i=0;i<fft_n;i++){
                                    float mag=pw_fout[i][0]*pw_fout[i][0]+pw_fout[i][1]*pw_fout[i][1];
                                    psd[i]+=mag;
                                }
                                pw_n_avg++;
                            }
                        }

                        // 평균 & dB 변환
                        psd_db.resize(fft_n);
                        for(int i=0;i<fft_n;i++){
                            float val=pw_n_avg>0? psd[i]/pw_n_avg : 1e-20f;
                            psd_db[i]=10.f*log10f(val+1e-20f);
                        }
                        pw_c0=pw0; pw_c1=pw1; pw_cfft=fft_n; pw_cM=M;
                        pw_cgen=v.eid_edit_gen; pw_ctotal=v.eid_total_samples;
                        pw_cpath=v.sa_temp_path;
                    }
                    int n_avg=pw_n_avg;
                    // 피크는 psd_db 가 갱신될 때만 변한다 — 재계산 세대에 편승
                    static thread_local float pw_cmax=-999.f;
                    static thread_local uint64_t pw_cmax_seen=~0ull;
                    if(pw_cmax_seen!=pw_calc_gen){
                        pw_cmax_seen=pw_calc_gen;
                        pw_cmax=-999.f;
                        for(int i=0;i<fft_n;i++)
                            if(psd_db[i]>pw_cmax) pw_cmax=psd_db[i];
                    }
                    float psd_max=pw_cmax+10.f;
                    float psd_min=psd_max-80.f;

                    // 배경
                    fg->AddRectFilled(ImVec2(ea_x0,ea_y0),ImVec2(ea_x1,ea_y1),IM_COL32(8,8,12,255));

                    // X축 격자 & 라벨
                    int n_grid=8;
                    for(int g=0;g<=n_grid;g++){
                        float frac=(float)g/n_grid;
                        float gx=ea_x0+frac*ea_w;
                        fg->AddLine(ImVec2(gx,ea_y0),ImVec2(gx,ea_y1),IM_COL32(40,40,55,100));
                        float bin_freq=((float)g/n_grid-0.5f)*(float)sr;
                        char flbl[32];
                        if(fabsf(bin_freq)>=1000.f)
                            snprintf(flbl,sizeof(flbl),"%.1fk",bin_freq/1000.f);
                        else
                            snprintf(flbl,sizeof(flbl),"%.0f",bin_freq);
                        ImVec2 tsz=ImGui::CalcTextSize(flbl);
                        fg->AddText(ImVec2(gx-tsz.x*0.5f,ea_y1+2),IM_COL32(140,140,160,255),flbl);
                    }
                    // Y축 격자 (dB)
                    for(int g=0;g<=4;g++){
                        float frac=(float)g/4;
                        float gy=ea_y0+frac*ea_h;
                        fg->AddLine(ImVec2(ea_x0,gy),ImVec2(ea_x1,gy),IM_COL32(40,40,55,100));
                        float db_val=psd_max-(psd_max-psd_min)*frac;
                        char dlbl[16]; snprintf(dlbl,sizeof(dlbl),"%.0fdB",db_val);
                        ImVec2 tsz=ImGui::CalcTextSize(dlbl);
                        fg->AddText(ImVec2(ea_x0-tsz.x-4,gy-tsz.y*0.5f),IM_COL32(140,140,160,255),dlbl);
                    }

                    // PSD 그리기 (FFT shift: DC 중앙)
                    fg->PushClipRect(ImVec2(ea_x0,ea_y0),ImVec2(ea_x1,ea_y1),true);
                    float db_range=psd_max-psd_min;
                    if(db_range<1.f) db_range=1.f;
                    ImVec2 prev_pt;
                    // 빈 수가 픽셀보다 훨씬 많으면 픽셀 열마다 min/max 세로선 + 열 간 연결선만 그린다
                    const bool psd_decim = fft_n > (int)ea_w*2;
                    int   pcol=-1; float pymn=0.f,pymx=0.f,pyfirst=0.f,pylast=0.f; bool phave=false;
                    auto pflush=[&](){
                        float x=ea_x0+(float)pcol;
                        if(phave) fg->AddLine(prev_pt,ImVec2(x,pyfirst),IM_COL32(255,100,100,220),1.2f);
                        if(pymx>pymn) fg->AddLine(ImVec2(x,pymn),ImVec2(x,pymx),IM_COL32(255,100,100,220),1.2f);
                        prev_pt=ImVec2(x,pylast); phave=true;
                    };
                    for(int i=0;i<fft_n;i++){
                        int si=(i+fft_n/2)%fft_n;
                        float fx=ea_x0+((float)i/(fft_n-1))*ea_w;
                        float fy=ea_y0+(1.f-(psd_db[si]-psd_min)/db_range)*ea_h;
                        fy=std::max(ea_y0,std::min(ea_y1,fy));
                        if(psd_decim){
                            int c=(int)(fx-ea_x0);
                            if(c!=pcol){
                                if(pcol>=0) pflush();
                                pcol=c; pymn=pymx=pyfirst=fy;
                            } else { pymn=std::min(pymn,fy); pymx=std::max(pymx,fy); }
                            pylast=fy;
                            continue;
                        }
                        ImVec2 pt(fx,fy);
                        if(i>0)
                            fg->AddLine(prev_pt,pt,IM_COL32(255,100,100,220),1.2f);
                        prev_pt=pt;
                    }
                    if(psd_decim && pcol>=0) pflush();
                    fg->PopClipRect();
                    fg->AddRect(ImVec2(ea_x0,ea_y0),ImVec2(ea_x1,ea_y1),IM_COL32(60,60,80,255));

                    // ── 하단 컨트롤: M 버튼 + FFT size 콤보 ──
                    float ctrl_y=ea_y1+20.f;
                    ImGui::SetCursorScreenPos(ImVec2(ea_x0,ctrl_y));

                    // M 값 선택 버튼
                    ImGui::Text("M:"); ImGui::SameLine(0,4);
                    for(int mv : {1,2,4,8}){
                        char ml[8]; snprintf(ml,sizeof(ml),"%d",mv);
                        bool sel=(v.eid_power_order==mv);
                        if(sel) ImGui::PushStyleColor(ImGuiCol_Button,ImVec4(0.6f,0.2f,0.2f,1.f));
                        if(ImGui::SmallButton(ml)) v.eid_power_order=mv;
                        if(sel) ImGui::PopStyleColor();
                        ImGui::SameLine(0,4);
                    }
                    ImGui::SameLine(0,16);

                    // FFT size 콤보
                    ImGui::Text("FFT:"); ImGui::SameLine(0,4);
                    {
                        const int fft_sizes[]={256,512,1024,2048,4096,8192,16384,32768,65536};
                        const char* fft_labels[]={"256","512","1024","2048","4096","8192","16384","32768","65536"};
                        int cur_idx=4; // default 4096
                        for(int i=0;i<9;i++) if(fft_sizes[i]==v.eid_power_fft_n) cur_idx=i;
                        ImGui::SetNextItemWidth(80.f);
                        if(ImGui::BeginCombo("##pw_fft",fft_labels[cur_idx],ImGuiComboFlags_NoArrowButton)){
                            for(int i=0;i<9;i++){
                                bool is_sel=(i==cur_idx);
                                if(ImGui::Selectable(fft_labels[i],is_sel))
                                    v.eid_power_fft_n=fft_sizes[i];
                                if(is_sel) ImGui::SetItemDefaultFocus();
                            }
                            ImGui::EndCombo();
                        }
                    }

                    // 뷰 범위 안내
                    ImGui::SameLine(0,16);
                    {
                        char vinfo[128];
                        if(pwin<fft_n)
                            snprintf(vinfo,sizeof(vinfo),"View: %lld samp (need >= %d, zoom out)",(long long)pwin,fft_n);
                        else
                            snprintf(vinfo,sizeof(vinfo),"View: %lld samp (%d avg)",(long long)pwin,n_avg);
                        ImGui::TextDisabled("%s",vinfo);
                    }

                    // 마우스 호버 시 주파수 표시
                    ImVec2 mpos=io.MousePos;
                    if(mpos.x>=ea_x0&&mpos.x<=ea_x1&&mpos.y>=ea_y0&&mpos.y<=ea_y1){
                        float frac=(mpos.x-ea_x0)/ea_w;
                        float hz=(frac-0.5f)*(float)sr;
                        float real_hz=hz/(float)M;
                        int bin=(int)(frac*fft_n);
                        bin=std::max(0,std::min(fft_n-1,bin));
                        int sbin=(bin+fft_n/2)%fft_n;
                        float db=psd_db[sbin];
                        char tip[128];
                        snprintf(tip,sizeof(tip),"%.1f Hz (real: %.1f Hz)  %.1f dB",hz,real_hz,db);
                        fg->AddText(ImVec2(mpos.x+12,mpos.y-18),IM_COL32(255,255,200,255),tip);
                        fg->AddLine(ImVec2(mpos.x,ea_y0),ImVec2(mpos.x,ea_y1),
                            IM_COL32(255,200,100,120));
                    }
                }

            // ── Time-domain 모드 (Amp/Freq/Phase/IQ: mode 1-4) ──────────
            } else if(eid_mode <= 4 && v.eid_data_ready.load()){
                const float LM = 60.f, RM = 10.f, TM = 24.f, BM = 30.f;
                float ea_x0 = ov_x0 + LM, ea_y0 = ca_y0 + TM;
                float ea_x1 = ov_x1 - RM, ea_y1 = ca_y1 - BM;
                float ea_w = ea_x1 - ea_x0, ea_h = ea_y1 - ea_y0;
                if(ea_w > 10.f && ea_h > 10.f){

                // 파일 정보 헤더
                {
                    uint32_t sr = v.eid_sample_rate > 0 ? v.eid_sample_rate : 1;
                    double visible_dur = (v.eid_view_t1 - v.eid_view_t0) / sr;
                    char hdr[256];
                    if(v.eid_center_freq_hz > 0)
                        snprintf(hdr, sizeof(hdr), "Duration: %.4fs | CF: %.3f MHz", visible_dur, v.eid_center_freq_hz/1e6);
                    else
                        snprintf(hdr, sizeof(hdr), "Duration: %.4fs", visible_dur);
                    fg->AddText(ImVec2(ea_x0, ca_y0 + 4), IM_COL32(160,160,180,220), hdr);
                    // 선택된 태그 PRI/PRF 표시
                    float hdr_next_x = ea_x0 + ImGui::CalcTextSize(hdr).x + 12.f;
                    for(auto& tag : v.eid_tags){
                        if(!tag.selected) continue;
                        double tdur = (tag.s1-tag.s0) / (double)sr;
                        double tdur_us = tdur * 1e6;
                        double trate = (tdur > 0) ? 1.0/tdur : 0;
                        char ti[128]; snprintf(ti,sizeof(ti),"| PRI:%.2fus PRF:%.0fHz PD:%.2fus Baud:%.0f",
                                               tdur_us, trate, tdur_us, trate);
                        fg->AddText(ImVec2(hdr_next_x, ca_y0+4), IM_COL32(255,200,100,255), ti);
                        hdr_next_x += ImGui::CalcTextSize(ti).x + 10.f;
                        // 자동 분석 결과
                        if(tag.auto_pulse_count >= 2){
                            char ai[96]; snprintf(ai,sizeof(ai),"[Auto] PRI:%.2fus PRF:%.0fHz Pulses:%d",
                                                  tag.auto_pri_us, tag.auto_prf_hz, tag.auto_pulse_count);
                            fg->AddText(ImVec2(hdr_next_x, ca_y0+4), IM_COL32(100,220,255,255), ai);
                            hdr_next_x += ImGui::CalcTextSize(ai).x + 10.f;
                        }
                        break; // 첫 번째 선택 태그만
                    }
                    // Baud 모드 표시
                    if(v.eid_baud_mode && v.eid_baud_s0>=0 && v.eid_baud_s1>=0){
                        double baud_interval=v.eid_baud_s1-v.eid_baud_s0;
                        if(baud_interval>0){
                            double baud_rate=(double)sr/baud_interval;
                            char bi[64]; snprintf(bi,sizeof(bi),"| Baud: %.0f",baud_rate);
                            fg->AddText(ImVec2(hdr_next_x,ca_y0+4),IM_COL32(255,255,0,255),bi);
                            hdr_next_x+=ImGui::CalcTextSize(bi).x+10.f;
                        }
                    }
                    if(!v.sa_temp_path.empty()){
                        const char* fn=v.sa_temp_path.c_str();
                        const char* sep=strrchr(fn,'/'); if(sep) fn=sep+1;
                        ImVec2 fsz=ImGui::CalcTextSize(fn);
                        fg->AddText(ImVec2(ea_x1-fsz.x, ca_y0+4), IM_COL32(160,160,180,220), fn);
                    }
                }

                // 배경
                fg->AddRectFilled(ImVec2(ea_x0, ea_y0), ImVec2(ea_x1, ea_y1), IM_COL32(8,8,12,255));
                fg->AddRect(ImVec2(ea_x0, ea_y0), ImVec2(ea_x1, ea_y1), IM_COL32(60,60,80,255));

                // 내부 모드 매핑: eid_view_mode 1=Amp, 2=Freq, 3=Phase, 4=I/Q
                // > 내부: 0=envelope, 1=I/Q, 2=Phase, 3=Freq
                int imode;
                if(eid_mode == 1) imode = 0;      // Amp > envelope
                else if(eid_mode == 2) imode = 3;  // Freq > inst_freq
                else if(eid_mode == 3) imode = 2;  // Phase > phase
                else imode = 1;                     // I/Q > ch_i/ch_q

                double vt0 = v.eid_view_t0, vt1 = v.eid_view_t1;

                // Y축 범위: 수동 스케일 사용 (Ctrl+휠로 조절)
                float a_min = v.eid_y_min[imode];
                float a_max = v.eid_y_max[imode];
                float a_rng = a_max - a_min;
                if(a_rng < 1e-6f) a_rng = 1e-6f;
                double vis_samp = vt1 - vt0;
                if(vis_samp < 1.0) vis_samp = 1.0;
                int pixels = (int)ea_w;
                if(pixels < 1) pixels = 1;
                double spp = vis_samp / pixels;

                // Y축 그리드
                {
                    int n_divs = std::max(2, std::min(10, (int)(ea_h / 40.f)));
                    for(int i = 0; i <= n_divs; i++){
                        float frac = (float)i / n_divs;
                        float yy = ea_y0 + frac * ea_h;
                        float amp_val = a_max - frac * a_rng;
                        char lbl[32];
                        if(imode == 0) snprintf(lbl, sizeof(lbl), "%.3f", amp_val);
                        else if(imode == 2) snprintf(lbl, sizeof(lbl), "%.0f\xc2\xb0", amp_val*(180.f/(float)M_PI));
                        else if(imode == 3){
                            float fabs_val = fabsf(amp_val);
                            if(fabs_val >= 1e6f) snprintf(lbl, sizeof(lbl), "%.3fMHz", amp_val/1e6f);
                            else snprintf(lbl, sizeof(lbl), "%.1fkHz", amp_val/1e3f);
                        }
                        else snprintf(lbl, sizeof(lbl), "%.3f", amp_val);
                        ImVec2 tsz = ImGui::CalcTextSize(lbl);
                        fg->AddText(ImVec2(ea_x0 - tsz.x - 4, yy - tsz.y * 0.5f), IM_COL32(130,130,160,255), lbl);
                    }
                }

                // X축 그리드 (시간)
                {
                    uint32_t sr = v.eid_sample_rate; if(sr == 0) sr = 1;
                    double t0s = vt0 / sr, t1s = vt1 / sr, dts = t1s - t0s;
                    const char* unit = "s"; double ud = 1.0;
                    if(dts < 0.001){ unit = "us"; ud = 1e-6; }
                    else if(dts < 1.0){ unit = "ms"; ud = 1e-3; }
                    double ru = dts / ud;
                    double rs = ru / std::max(2.0, (double)(pixels / 120));
                    double mg = pow(10.0, floor(log10(rs)));
                    double nm = rs / mg;
                    double ns = (nm<=1.0)?1.0*mg : (nm<=2.0)?2.0*mg : (nm<=5.0)?5.0*mg : 10.0*mg;
                    double su = ceil((t0s/ud)/ns)*ns;
                    for(double tu = su; tu*ud <= t1s + ns*0.5; tu += ns){
                        double ts = tu * ud;
                        float xx = ea_x0 + (float)((ts*sr - vt0) / vis_samp) * ea_w;
                        if(xx < ea_x0 || xx > ea_x1) continue;
                        char lbl[32]; snprintf(lbl, sizeof(lbl), "%.4g%s", tu, unit);
                        ImVec2 tsz = ImGui::CalcTextSize(lbl);
                        fg->AddText(ImVec2(xx - tsz.x*0.5f, ea_y1+4), IM_COL32(130,130,160,255), lbl);
                    }
                }

                // Phase detrend slope (rad/sample)
                float detrend_slope = 0.0f;
                if(imode == 2 && v.eid_phase_detrend_hz != 0.0f && v.eid_sample_rate > 0)
                    detrend_slope = 2.0f * (float)M_PI * v.eid_phase_detrend_hz / (float)v.eid_sample_rate;
                auto wrap_pi = [](float x) -> float {
                    x = fmodf(x + (float)M_PI, 2.0f * (float)M_PI);
                    if(x < 0.0f) x += 2.0f * (float)M_PI;
                    return x - (float)M_PI;
                };

                // 파형 렌더링
                fg->PushClipRect(ImVec2(ea_x0, ea_y0), ImVec2(ea_x1, ea_y1), true);
                {
                    struct ECh { const std::vector<float>* d; ImU32 c; };
                    ECh chs[2]; int nch = 0;
                    if(imode == 0){ chs[0]={&v.eid_envelope, IM_COL32(80,255,140,255)}; nch=1; }
                    else if(imode == 1){ chs[0]={&v.eid_ch_i, IM_COL32(80,255,140,255)};
                                         chs[1]={&v.eid_ch_q, IM_COL32(80,140,255,255)}; nch=2; }
                    else if(imode == 2){ chs[0]={&v.eid_phase, IM_COL32(255,200,80,255)}; nch=1; }
                    else { chs[0]={&v.eid_inst_freq, IM_COL32(255,120,200,255)}; nch=1; }

                    // per-pixel (lo,hi) 컬럼 캐시 — 뷰/모드/데이터 그대로면 가시 샘플 재스캔 생략
                    // (브릿지/Y 매핑은 캐시 밖 — Y줌이 캐시를 무효화하지 않게)
                    static thread_local std::vector<float> td_lo, td_hi;
                    static thread_local double td_vt0=-1.0, td_vt1=-1.0;
                    static thread_local int td_px=-1, td_imode=-1;
                    static thread_local float td_slope=0.f;
                    static thread_local uint64_t td_gen=(uint64_t)-1;
                    static thread_local int64_t td_total=-1;
                    static thread_local std::string td_path;
                    bool td_ok = td_vt0==vt0 && td_vt1==vt1 && td_px==pixels
                              && td_imode==imode && td_slope==detrend_slope
                              && td_gen==v.eid_edit_gen && td_total==v.eid_total_samples
                              && td_path==v.sa_temp_path
                              && (int)td_lo.size()==nch*pixels;
                    if(!td_ok && spp>1.0){
                        td_lo.resize((size_t)nch*pixels);
                        td_hi.resize((size_t)nch*pixels);
                    }

                    for(int ci = 0; ci < nch; ci++){
                        const auto& dat = *chs[ci].d;
                        ImU32 col = chs[ci].c;
                        int64_t total = (int64_t)dat.size();
                        if(total < 1) continue;
                        if(spp <= 1.0){
                            static thread_local std::vector<ImVec2> pts;
                            pts.clear();    // 채널 루프 내부 — 채널(I/Q)마다 비움
                            int64_t s0 = std::max((int64_t)0, (int64_t)vt0);
                            int64_t s1 = std::min(total, (int64_t)ceil(vt1)+1);
                            pts.reserve(s1-s0);
                            for(int64_t s = s0; s < s1; s++){
                                float val = dat[s];
                                if(detrend_slope != 0.0f)
                                    val = wrap_pi(val - detrend_slope * (float)s);
                                float xx = ea_x0 + (float)((s-vt0)/vis_samp)*ea_w;
                                float yy = ea_y0 + (1.0f-(val-a_min)/a_rng)*ea_h;
                                pts.push_back(ImVec2(xx,yy));
                            }
                            if(pts.size()>=2)
                                fg->AddPolyline(pts.data(),(int)pts.size(),col,ImDrawFlags_None,1.5f);
                        } else {
                            ImU32 bc=(col&0x00FFFFFF)|0xC8000000;
                            float* clo=td_lo.data()+(size_t)ci*pixels;
                            float* chi=td_hi.data()+(size_t)ci*pixels;
                            if(!td_ok){
                                for(int px = 0; px < pixels; px++){
                                    int64_t s0=(int64_t)(vt0+px*spp), s1=(int64_t)(vt0+(px+1)*spp);
                                    s0=std::max((int64_t)0,std::min(s0,total-1));
                                    s1=std::max(s0+1,std::min(s1,total));
                                    float iv=dat[s0];
                                    if(detrend_slope!=0.0f) iv=wrap_pi(iv-detrend_slope*(float)s0);
                                    float lo=iv, hi=iv;
                                    for(int64_t s=s0+1;s<s1;s++){
                                        float v2=dat[s];
                                        if(detrend_slope!=0.0f) v2=wrap_pi(v2-detrend_slope*(float)s);
                                        if(v2<lo)lo=v2; if(v2>hi)hi=v2;
                                    }
                                    clo[px]=lo; chi[px]=hi;
                                }
                                if(ci==nch-1){
                                    td_vt0=vt0; td_vt1=vt1; td_px=pixels;
                                    td_imode=imode; td_slope=detrend_slope;
                                    td_gen=v.eid_edit_gen; td_total=v.eid_total_samples;
                                    td_path=v.sa_temp_path;
                                }
                            }
                            float prev_lo=FLT_MAX, prev_hi=-FLT_MAX;
                            for(int px = 0; px < pixels; px++){
                                float lo=clo[px], hi=chi[px];
                                // 이전 픽셀과 gap이 생기면 브릿지 (원본 lo/hi 기준)
                                float draw_lo=lo, draw_hi=hi;
                                if(prev_lo!=FLT_MAX){
                                    if(prev_hi<lo) draw_lo=prev_hi;
                                    else if(prev_lo>hi) draw_hi=prev_lo;
                                }
                                prev_lo=lo; prev_hi=hi;
                                float xx=ea_x0+px;
                                float yl=ea_y0+(1.0f-(draw_hi-a_min)/a_rng)*ea_h;
                                float yh=ea_y0+(1.0f-(draw_lo-a_min)/a_rng)*ea_h;
                                if(yl>yh) std::swap(yl,yh);
                                if(yh-yl<1.0f) yh=yl+1.0f;
                                fg->AddLine(ImVec2(xx,yl),ImVec2(xx,yh),bc);
                            }
                        }
                    }

                    // 노이즈 레벨 라인 (Amp 모드만)
                    if(imode == 0 && v.eid_noise_level > a_min && v.eid_noise_level < a_max){
                        float ny = ea_y0 + (1.0f - (v.eid_noise_level - a_min) / a_rng) * ea_h;
                        for(float nx = ea_x0; nx < ea_x1; nx += 8.f)
                            fg->AddLine(ImVec2(nx,ny), ImVec2(std::min(nx+4.f,ea_x1),ny), IM_COL32(255,60,60,150));
                        char nl[24]; snprintf(nl, sizeof(nl), "Noise %.4f", v.eid_noise_level);
                        fg->AddText(ImVec2(ea_x1-ImGui::CalcTextSize(nl).x-4, ny-14), IM_COL32(255,60,60,180), nl);
                    }

                    // 태그 영역
                    for(auto& tag : v.eid_tags){
                        float tx0 = ea_x0 + (float)((tag.s0-vt0)/vis_samp)*ea_w;
                        float tx1 = ea_x0 + (float)((tag.s1-vt0)/vis_samp)*ea_w;
                        tx0=std::max(tx0,ea_x0); tx1=std::min(tx1,ea_x1);
                        if(tx1<=tx0) continue;
                        ImU32 fill_alpha = tag.selected ? 0x50000000 : 0x28000000;
                        fg->AddRectFilled(ImVec2(tx0,ea_y0),ImVec2(tx1,ea_y1),(tag.color&0x00FFFFFF)|fill_alpha);
                        fg->AddLine(ImVec2(tx0,ea_y0),ImVec2(tx0,ea_y1),tag.color,tag.selected?2.5f:1.5f);
                        fg->AddLine(ImVec2(tx1,ea_y0),ImVec2(tx1,ea_y1),tag.color,tag.selected?2.5f:1.5f);
                        { ImVec2 lsz=ImGui::CalcTextSize(tag.label);
                          float cx=tx0+(tx1-tx0-lsz.x)*0.5f; cx=std::max(cx,tx0+2.f);
                          fg->AddText(ImVec2(cx,ea_y0+2),tag.color,tag.label); }
                    }
                }

                // 비트 구분 격자 (baud mode)
                if(v.eid_baud_mode && v.eid_baud_s0>=0){
                    float bx0=ea_x0+(float)((v.eid_baud_s0-vt0)/vis_samp)*ea_w;
                    // s1 설정 시 격자 + 밴드 채우기 + s1 선
                    if(v.eid_baud_s1>=0){
                        double interval=v.eid_baud_s1-v.eid_baud_s0;
                        if(interval>0){
                            float bx1=ea_x0+(float)((v.eid_baud_s1-vt0)/vis_samp)*ea_w;
                            // 두 메인 선 사이 채우기 (드래그 가능 영역 표시)
                            float rx0=std::max(bx0,ea_x0), rx1=std::min(bx1,ea_x1);
                            if(rx1>rx0)
                                fg->AddRectFilled(ImVec2(rx0,ea_y0),ImVec2(rx1,ea_y1),IM_COL32(255,255,0,28));
                            // 격자 — 화면 안 구간만, 선 간격이 3 px 미만이면 생략 (줌아웃 시 수십만 줄 방지)
                            if(interval/vis_samp*ea_w >= 3.0){
                                for(double k=std::ceil((vt0-v.eid_baud_s0)/interval); ; k+=1.0){
                                    double s=v.eid_baud_s0+k*interval;
                                    if(s>vt1) break;
                                    if(k==0.0) continue;
                                    float xx=ea_x0+(float)((s-vt0)/vis_samp)*ea_w;
                                    if(xx>=ea_x0&&xx<=ea_x1)
                                        fg->AddLine(ImVec2(xx,ea_y0),ImVec2(xx,ea_y1),IM_COL32(255,255,0,80),1.f);
                                }
                            }
                            if(bx1>=ea_x0&&bx1<=ea_x1)
                                fg->AddLine(ImVec2(bx1,ea_y0),ImVec2(bx1,ea_y1),IM_COL32(255,255,0,255),2.f);
                        }
                    }
                    // s0 선 (s1보다 위에 그려 항상 보이게)
                    if(bx0>=ea_x0&&bx0<=ea_x1)
                        fg->AddLine(ImVec2(bx0,ea_y0),ImVec2(bx0,ea_y1),IM_COL32(255,255,0,255),2.f);
                }

                // 비트 판단선 렌더링 (baud mode + baseline 설정 시)
                if(v.eid_baud_mode && v.eid_baseline_active){
                    float a_rng_ = v.eid_y_max[imode] - v.eid_y_min[imode];
                    if(a_rng_ > 1e-9f){
                        float by = ea_y0 + (1.f - (v.eid_baseline_val - v.eid_y_min[imode]) / a_rng_) * ea_h;
                        if(by >= ea_y0 && by <= ea_y1){
                            fg->AddLine(ImVec2(ea_x0, by), ImVec2(ea_x1, by), IM_COL32(255,80,80,220), 1.5f);
                            fg->AddText(ImVec2(ea_x0+4, by-14), IM_COL32(255,80,80,220), "Baseline");
                        }
                    }
                }

                fg->PopClipRect();

                // 마우스 인터랙션
                ImVec2 mp = io.MousePos;
                bool mouse_in = (mp.x >= ea_x0 && mp.x < ea_x1 && mp.y >= ea_y0 && mp.y < ea_y1);

                // eid_view > sa_view 역동기화 헬퍼
                auto sync_eid_to_sa = [&](){
                    double et = (double)v.eid_total_samples;
                    if(et > 0){
                        v.sa_view_y0 = (float)(v.eid_view_t0 / et);
                        v.sa_view_y1 = (float)(v.eid_view_t1 / et);
                        v.sa_view_y0 = std::max(0.f, std::min(1.f, v.sa_view_y0));
                        v.sa_view_y1 = std::max(0.f, std::min(1.f, v.sa_view_y1));
                    }
                };

                // 스크롤 줌 (마우스 위치 고정) / Ctrl+휠 = Y축 줌
                if(mouse_in && io.MouseWheel != 0.f){
                    if(io.KeyCtrl){
                        // Y축 줌: 마우스 Y값 기준
                        float a_rng_ = v.eid_y_max[imode] - v.eid_y_min[imode];
                        if(a_rng_ < 1e-9f) a_rng_ = 1e-9f;
                        float mouse_val = v.eid_y_max[imode] - ((mp.y - ea_y0) / ea_h) * a_rng_;
                        float frac_y = (mouse_val - v.eid_y_min[imode]) / a_rng_;
                        float zf = (io.MouseWheel > 0) ? 0.8f : 1.25f;
                        float new_rng = a_rng_ * zf;
                        if(new_rng < 1e-9f) new_rng = 1e-9f;
                        v.eid_y_min[imode] = mouse_val - frac_y * new_rng;
                        v.eid_y_max[imode] = mouse_val + (1.f - frac_y) * new_rng;
                    } else {
                        v.eid_view_stack.push_back({vt0,vt1});
                        double zf = (io.MouseWheel > 0) ? 0.8 : 1.25;
                        double frac = (double)(mp.x-ea_x0)/ea_w;
                        double mt = vt0 + frac * vis_samp;
                        double new_vis = vis_samp * zf;
                        v.eid_view_t0 = mt - frac * new_vis;
                        v.eid_view_t1 = mt + (1.0 - frac) * new_vis;
                        if(v.eid_view_t0<0){ v.eid_view_t1-=v.eid_view_t0; v.eid_view_t0=0; }
                        if(v.eid_view_t1>(double)v.eid_total_samples){
                            v.eid_view_t0-=(v.eid_view_t1-(double)v.eid_total_samples);
                            v.eid_view_t1=(double)v.eid_total_samples;
                        }
                        v.eid_view_t0=std::max(0.0,v.eid_view_t0);
                        v.eid_view_t1=std::min((double)v.eid_total_samples,v.eid_view_t1);
                        if(v.eid_view_t1-v.eid_view_t0<32.0){
                            double mid=(v.eid_view_t0+v.eid_view_t1)*0.5;
                            v.eid_view_t0=mid-16; v.eid_view_t1=mid+16;
                        }
                        sync_eid_to_sa();
                    }
                }

                // (태그 토글은 좌클릭 드래그 release에서 처리 — 드래그<5px일 때)

                // Ctrl+좌클릭 드래그: Y축 영역 선택 (추후 기능 확장용)
                static bool eid_ctrl_drag = false;
                static float eid_ctrl_sy0 = 0, eid_ctrl_sy1 = 0;
                if(mouse_in && io.KeyCtrl && ImGui::IsMouseClicked(ImGuiMouseButton_Left)){
                    eid_ctrl_drag=true; eid_ctrl_sy0=mp.y; eid_ctrl_sy1=mp.y;
                }
                if(eid_ctrl_drag){
                    if(ImGui::IsMouseDown(ImGuiMouseButton_Left)){
                        eid_ctrl_sy1=mp.y;
                        float sy0=std::max(ea_y0,std::min(eid_ctrl_sy0,eid_ctrl_sy1));
                        float sy1=std::min(ea_y1,std::max(eid_ctrl_sy0,eid_ctrl_sy1));
                        if(sy1-sy0>1.f){
                            fg->AddRectFilled(ImVec2(ea_x0,sy0),ImVec2(ea_x1,sy1),IM_COL32(100,200,255,40));
                            fg->AddRect(ImVec2(ea_x0,sy0),ImVec2(ea_x1,sy1),IM_COL32(100,200,255,160),0.f,0,1.f);
                            float val_top=a_max-((sy0-ea_y0)/ea_h)*a_rng;
                            float val_bot=a_max-((sy1-ea_y0)/ea_h)*a_rng;
                            char yi[96];
                            if(imode==0){ // Amp: 두 지점의 실제 dB 차
                                float db_top = (val_top > 0.f) ? 20.f*log10f(val_top) : -120.f;
                                float db_bot = (val_bot > 0.f) ? 20.f*log10f(val_bot) : -120.f;
                                float db_rng = fabsf(db_top - db_bot);
                                snprintf(yi,sizeof(yi),"Amp: %.2f dB",db_rng);
                            } else if(imode==1){ // I/Q: amplitude range
                                float rng=fabsf(val_top-val_bot);
                                snprintf(yi,sizeof(yi),"I/Q: %.4f ~ %.4f  |  \xce\x94: %.4f",val_bot,val_top,rng);
                            } else if(imode==2){ // Phase: delta degrees only
                                float deg_top=val_top*(180.f/(float)M_PI);
                                float deg_bot=val_bot*(180.f/(float)M_PI);
                                float deg_rng=fabsf(deg_top-deg_bot);
                                snprintf(yi,sizeof(yi),"Phase: %.1f\xc2\xb0",deg_rng);
                            } else { // Freq: BW + Resolution
                                float bw_hz=fabsf(val_top-val_bot);
                                float res_m=(bw_hz>0)?299792458.0f/(2.0f*bw_hz):0;
                                if(bw_hz>=1e6f) snprintf(yi,sizeof(yi),"BW: %.2f MHz | Res: %.1fm",bw_hz/1e6f,res_m);
                                else if(bw_hz>=1e3f) snprintf(yi,sizeof(yi),"BW: %.1f kHz | Res: %.1fm",bw_hz/1e3f,res_m);
                                else snprintf(yi,sizeof(yi),"BW: %.1f Hz | Res: %.1fm",bw_hz,res_m);
                            }
                            ImVec2 tsz=ImGui::CalcTextSize(yi);
                            float tx2=ea_x0+(ea_w-tsz.x)*0.5f;
                            float ty2=sy0+(sy1-sy0-tsz.y)*0.5f;
                            fg->AddRectFilled(ImVec2(tx2-2,ty2-1),ImVec2(tx2+tsz.x+2,ty2+tsz.y+1),IM_COL32(0,0,0,180),3.f);
                            fg->AddText(ImVec2(tx2,ty2),IM_COL32(100,200,255,255),yi);
                        }
                    } else {
                        eid_ctrl_drag=false;
                        // 추후 기능 확장용 - 현재는 시각적 선택만
                    }
                }

                // 좌클릭 드래그 줌 (baud 모드가 아닐 때만)
                if(mouse_in && !io.KeyCtrl && !v.eid_baud_mode && ImGui::IsMouseClicked(ImGuiMouseButton_Left)){
                    v.eid_sel_active=true; v.eid_sel_x0=mp.x; v.eid_sel_x1=mp.x;
                }
                if(v.eid_sel_active){
                    if(ImGui::IsMouseDown(ImGuiMouseButton_Left)){
                        v.eid_sel_x1=mp.x;
                        float sx0=std::max(ea_x0,std::min(v.eid_sel_x0,v.eid_sel_x1));
                        float sx1=std::min(ea_x1,std::max(v.eid_sel_x0,v.eid_sel_x1));
                        if(sx1-sx0>1.f){
                            fg->AddRectFilled(ImVec2(sx0,ea_y0),ImVec2(sx1,ea_y1),IM_COL32(200,200,220,50));
                            fg->AddRect(ImVec2(sx0,ea_y0),ImVec2(sx1,ea_y1),IM_COL32(200,200,220,160),0.f,0,1.f);
                            double ss0=vt0+((sx0-ea_x0)/ea_w)*vis_samp;
                            double ss1=vt0+((sx1-ea_x0)/ea_w)*vis_samp;
                            int64_t ns=(int64_t)ss1-(int64_t)ss0;
                            uint32_t sr=v.eid_sample_rate>0?v.eid_sample_rate:1;
                            char si[64]; snprintf(si,sizeof(si),"Sel: %lld samp | %.3fms",(long long)ns,(double)ns/sr*1000);
                            ImVec2 tsz2=ImGui::CalcTextSize(si);
                            float tx=sx0+(sx1-sx0-tsz2.x)*0.5f; tx=std::max(tx,sx0+2.f);
                            fg->AddRectFilled(ImVec2(tx-2,ea_y0+2),ImVec2(tx+tsz2.x+2,ea_y0+tsz2.y+4),IM_COL32(0,0,0,180),3.f);
                            fg->AddText(ImVec2(tx,ea_y0+3),IM_COL32(200,220,255,255),si);
                        }
                    } else {
                        v.eid_sel_active=false;
                        float sx0=std::min(v.eid_sel_x0,v.eid_sel_x1);
                        float sx1=std::max(v.eid_sel_x0,v.eid_sel_x1);
                        if(sx1-sx0>5.f){
                            v.eid_view_stack.push_back({vt0,vt1});
                            v.eid_view_t0=std::max(0.0,vt0+((sx0-ea_x0)/ea_w)*vis_samp);
                            v.eid_view_t1=std::min((double)v.eid_total_samples,vt0+((sx1-ea_x0)/ea_w)*vis_samp);
                            if(v.eid_view_t1-v.eid_view_t0<32.0){
                                double mid=(v.eid_view_t0+v.eid_view_t1)*0.5;
                                v.eid_view_t0=mid-16; v.eid_view_t1=mid+16;
                            }
                            sync_eid_to_sa();
                        } else {
                            // 드래그<5px = 클릭 → 태그 선택 토글
                            double click_s=vt0+((mp.x-ea_x0)/ea_w)*vis_samp;
                            for(auto& tag : v.eid_tags)
                                if(click_s>=tag.s0&&click_s<=tag.s1){ tag.selected=!tag.selected; break; }
                        }
                    }
                }

                // 우클릭: 드래그>임시 선택 영역, 클릭>컨텍스트 메뉴
                if(mouse_in && ImGui::IsMouseClicked(ImGuiMouseButton_Right) && !eid_tag_ctx.open){
                    v.eid_tag_dragging=true; v.eid_tag_drag_x0=mp.x; v.eid_tag_drag_x1=mp.x;
                }
                if(v.eid_tag_dragging && ImGui::IsMouseDown(ImGuiMouseButton_Right)){
                    v.eid_tag_drag_x1=mp.x;
                    float sx0=std::max(ea_x0,std::min(v.eid_tag_drag_x0,v.eid_tag_drag_x1));
                    float sx1=std::min(ea_x1,std::max(v.eid_tag_drag_x0,v.eid_tag_drag_x1));
                    if(sx1-sx0>1.f){
                        fg->AddRectFilled(ImVec2(sx0,ea_y0),ImVec2(sx1,ea_y1),IM_COL32(200,200,220,40));
                        fg->AddRect(ImVec2(sx0,ea_y0),ImVec2(sx1,ea_y1),IM_COL32(200,200,220,160),0.f,0,1.f);
                    }
                }
                if(v.eid_tag_dragging && ImGui::IsMouseReleased(ImGuiMouseButton_Right)){
                    v.eid_tag_dragging=false;
                    float dx=fabsf(v.eid_tag_drag_x1-v.eid_tag_drag_x0);
                    if(dx>5.f){
                        // 임시 선택 영역으로 저장
                        float sx0=std::max(ea_x0,std::min(v.eid_tag_drag_x0,v.eid_tag_drag_x1));
                        float sx1=std::min(ea_x1,std::max(v.eid_tag_drag_x0,v.eid_tag_drag_x1));
                        v.eid_pending_s0=std::max(0.0,vt0+((sx0-ea_x0)/ea_w)*vis_samp);
                        v.eid_pending_s1=std::min((double)v.eid_total_samples,vt0+((sx1-ea_x0)/ea_w)*vis_samp);
                        v.eid_pending_active=true;
                    } else {
                        // 짧은 클릭: 임시 영역 내부 → 컨텍스트 메뉴, 태그 → 태그 메뉴, 밖 → undo
                        double click_s=vt0+((mp.x-ea_x0)/ea_w)*vis_samp;
                        bool in_pending = v.eid_pending_active &&
                                          click_s>=v.eid_pending_s0 && click_s<=v.eid_pending_s1;
                        if(in_pending){
                            eid_tag_ctx.open=true; eid_tag_ctx.x=mp.x; eid_tag_ctx.y=mp.y;
                            eid_tag_ctx.tag_idx=-1; eid_tag_ctx.renaming=false;
                            eid_tag_ctx.is_pending=true;
                        } else {
                            int hit_tag=-1;
                            for(int ti=0;ti<(int)v.eid_tags.size();ti++)
                                if(click_s>=v.eid_tags[ti].s0&&click_s<=v.eid_tags[ti].s1){ hit_tag=ti; break; }
                            if(hit_tag>=0){
                                eid_tag_ctx.open=true; eid_tag_ctx.x=mp.x; eid_tag_ctx.y=mp.y;
                                eid_tag_ctx.tag_idx=hit_tag; eid_tag_ctx.renaming=false;
                                eid_tag_ctx.is_pending=false;
                                strncpy(eid_tag_ctx.rename_buf,v.eid_tags[hit_tag].label,31);
                            } else {
                                // 단순 클릭 빈 영역: 아무 동작 없음 (Ctrl+Z로 undo)
                                v.eid_pending_active=false;
                            }
                        }
                    }
                }
                // 임시 선택 영역 렌더링 (드래그 중 아닐 때도 유지)
                if(v.eid_pending_active && !v.eid_tag_dragging){
                    float px0=ea_x0+((float)((v.eid_pending_s0-vt0)/vis_samp))*ea_w;
                    float px1=ea_x0+((float)((v.eid_pending_s1-vt0)/vis_samp))*ea_w;
                    px0=std::max(ea_x0,std::min(ea_x1,px0));
                    px1=std::max(ea_x0,std::min(ea_x1,px1));
                    if(px1>px0+1.f){
                        fg->AddRectFilled(ImVec2(px0,ea_y0),ImVec2(px1,ea_y1),IM_COL32(200,200,220,30));
                        fg->AddRect(ImVec2(px0,ea_y0),ImVec2(px1,ea_y1),IM_COL32(200,200,220,140),0.f,0,1.f);
                    }
                }

                // Home 키
                if(mouse_in && ImGui::IsKeyPressed(ImGuiKey_Home,false)){
                    v.eid_view_stack.clear(); v.eid_view_t0=0; v.eid_view_t1=(double)v.eid_total_samples;
                    sync_eid_to_sa();
                }

                // Delete 키 / 더블클릭: 임시 영역 또는 태그 삭제
                auto eid_delete_at = [&](double ms){
                    if(v.eid_pending_active && ms>=v.eid_pending_s0 && ms<=v.eid_pending_s1){
                        v.eid_push_undo(false);  // 태그/영역만 — IQ 미변경 (light)
                        v.eid_pending_active=false;
                    } else {
                        for(auto it=v.eid_tags.begin();it!=v.eid_tags.end();++it){
                            if(ms>=it->s0&&ms<=it->s1){ v.eid_push_undo(false); v.eid_tags.erase(it); break; }
                        }
                    }
                };
                if(mouse_in && ImGui::IsKeyPressed(ImGuiKey_Delete,false)){
                    eid_delete_at(vt0+((mp.x-ea_x0)/ea_w)*vis_samp);
                }
                // 좌우 방향키: 현재 화면 폭만큼 팬
                if(mouse_in && !io.WantTextInput){
                    double span = vt1 - vt0;
                    double total = (double)v.eid_total_samples;
                    if(ImGui::IsKeyPressed(ImGuiKey_LeftArrow, false)){
                        double t0 = vt0 - span;
                        if(t0 < 0) t0 = 0;
                        v.eid_view_t0 = t0;
                        v.eid_view_t1 = t0 + span;
                        sync_eid_to_sa();
                    }
                    if(ImGui::IsKeyPressed(ImGuiKey_RightArrow, false)){
                        double t1 = vt1 + span;
                        if(t1 > total) t1 = total;
                        v.eid_view_t0 = t1 - span;
                        v.eid_view_t1 = t1;
                        sync_eid_to_sa();
                    }
                }
                if(mouse_in && ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left)){
                    eid_delete_at(vt0+((mp.x-ea_x0)/ea_w)*vis_samp);
                    v.eid_sel_active=false; // 더블클릭 시 줌 드래그 시작 방지
                }

                // 비트 구분 모드: 좌클릭 인터랙션 (팝업 열린 동안 차단)
                if(v.eid_baud_mode && mouse_in && !io.KeyCtrl
                   && !ImGui::IsPopupOpen("##baud_ctx")){
                    const float SNAP_PX=6.f;
                    double mouse_s=vt0+((mp.x-ea_x0)/ea_w)*vis_samp;
                    uint32_t baud_sr=v.eid_sample_rate>0?v.eid_sample_rate:1;

                    if(ImGui::IsMouseClicked(ImGuiMouseButton_Left)
                       && v.eid_baud_drag<0 && !v.eid_baud_drag_band){
                        // 1순위: 메인 선 근처 → 선 드래그
                        for(int li=0;li<2;li++){
                            double ls=(li==0)?v.eid_baud_s0:v.eid_baud_s1;
                            if(ls<0) continue;
                            float lx=ea_x0+(float)((ls-vt0)/vis_samp)*ea_w;
                            if(fabsf(mp.x-lx)<SNAP_PX){ v.eid_baud_drag=li; break; }
                        }
                        // 2순위: 밴드 안쪽 → 밴드 전체 드래그
                        if(v.eid_baud_drag<0 && v.eid_baud_s0>=0 && v.eid_baud_s1>=0){
                            float bx0b=ea_x0+(float)((v.eid_baud_s0-vt0)/vis_samp)*ea_w;
                            float bx1b=ea_x0+(float)((v.eid_baud_s1-vt0)/vis_samp)*ea_w;
                            if(mp.x>bx0b+SNAP_PX && mp.x<bx1b-SNAP_PX){
                                v.eid_baud_drag_band=true;
                                v.eid_baud_band_drag_offset=mouse_s-v.eid_baud_s0;
                            }
                        }
                        // 3순위: 새 점 설정
                        if(v.eid_baud_drag<0 && !v.eid_baud_drag_band){
                            if(v.eid_baud_click==0){
                                v.eid_baud_s0=mouse_s; v.eid_baud_s1=-1; v.eid_baud_click=1;
                            } else {
                                v.eid_baud_s1=mouse_s; v.eid_baud_click=2;
                                if(v.eid_baud_s1<v.eid_baud_s0) std::swap(v.eid_baud_s0,v.eid_baud_s1);
                            }
                        }
                    }
                    // 선 개별 드래그
                    if(v.eid_baud_drag>=0 && ImGui::IsMouseDown(ImGuiMouseButton_Left)){
                        if(v.eid_baud_drag==0) v.eid_baud_s0=mouse_s;
                        else v.eid_baud_s1=mouse_s;
                        if(v.eid_baud_s0>v.eid_baud_s1) std::swap(v.eid_baud_s0,v.eid_baud_s1);
                    }
                    if(v.eid_baud_drag>=0 && ImGui::IsMouseReleased(ImGuiMouseButton_Left)){
                        v.eid_baud_drag=-1;
                    }
                    // 밴드 전체 드래그 (100-baud 스냅)
                    if(v.eid_baud_drag_band && ImGui::IsMouseDown(ImGuiMouseButton_Left)){
                        double interval=v.eid_baud_s1-v.eid_baud_s0;
                        if(interval>0){
                            // 현재 baud를 100 단위로 스냅
                            double baud=(double)baud_sr/interval;
                            double snapped_baud=round(baud/100.0)*100.0;
                            if(snapped_baud<100.0) snapped_baud=100.0;
                            double snapped_interval=(double)baud_sr/snapped_baud;
                            double new_s0=mouse_s-v.eid_baud_band_drag_offset;
                            v.eid_baud_s0=new_s0;
                            v.eid_baud_s1=new_s0+snapped_interval;
                        }
                    }
                    if(v.eid_baud_drag_band && ImGui::IsMouseReleased(ImGuiMouseButton_Left)){
                        v.eid_baud_drag_band=false;
                    }
                    // 우클릭 컨텍스트 메뉴: Make Baseline
                    if(mouse_in && ImGui::IsMouseClicked(ImGuiMouseButton_Right)
                       && !v.eid_baud_drag_band && v.eid_baud_drag<0){
                        ImGui::OpenPopup("##baud_ctx");
                        // 클릭 시점의 Y값과 모드를 저장
                        float a_rng_ = a_max - a_min;
                        v.eid_baseline_val = a_max - ((mp.y - ea_y0) / ea_h) * a_rng_;
                        v.eid_baseline_imode = imode;
                    }
                }
                ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(16, 8));
                if(ImGui::BeginPopup("##baud_ctx")){
                    if(ImGui::MenuItem("Make Baseline")){
                        v.eid_push_undo(false);  // baseline 만 — IQ 미변경 (light)
                        v.eid_baseline_active = true;
                    }
                    ImGui::EndPopup();
                }
                ImGui::PopStyleVar();

                // 커서 오버레이
                if(mouse_in){
                    fg->AddLine(ImVec2(mp.x,ea_y0),ImVec2(mp.x,ea_y1),IM_COL32(255,255,255,60));
                    fg->AddLine(ImVec2(ea_x0,mp.y),ImVec2(ea_x1,mp.y),IM_COL32(255,255,255,60));
                    double ms=vt0+((mp.x-ea_x0)/ea_w)*vis_samp;
                    float mv=a_max-((mp.y-ea_y0)/ea_h)*a_rng;
                    uint32_t sr=v.eid_sample_rate>0?v.eid_sample_rate:1;
                    double msec=ms/sr;
                    char i1[48],i2[48];
                    if(msec<0.001) snprintf(i1,sizeof(i1),"Time : %.3f us",msec*1e6);
                    else if(msec<1.0) snprintf(i1,sizeof(i1),"Time : %.4f ms",msec*1e3);
                    else snprintf(i1,sizeof(i1),"Time : %.6f s",msec);
                    if(imode==0) snprintf(i2,sizeof(i2),"Amp  : %.5f",mv);
                    else if(imode==1) snprintf(i2,sizeof(i2),"Val  : %.5f",mv);
                    else if(imode==2){
                        if(detrend_slope!=0.0f){
                            int64_t si=(int64_t)ms;
                            if(si>=0&&si<(int64_t)v.eid_phase.size())
                                mv=wrap_pi(v.eid_phase[si]-detrend_slope*(float)si);
                        }
                        float deg_mv = mv * (180.f / (float)M_PI);
                        snprintf(i2,sizeof(i2),"Phase: %.2f\xc2\xb0",deg_mv);
                    } else {
                        float fabs_mv = fabsf(mv);
                        if(fabs_mv >= 1e6f) snprintf(i2,sizeof(i2),"Freq : %.3f MHz",mv/1e6f);
                        else snprintf(i2,sizeof(i2),"Freq : %.3f kHz",mv/1e3f);
                    }
                    float fw=std::max(ImGui::CalcTextSize(i1).x,ImGui::CalcTextSize(i2).x);
                    float fh=ImGui::GetFontSize()*2.6f;
                    float ox=ea_x1-fw-14.f, oy=ea_y0+8.f;
                    fg->AddRectFilled(ImVec2(ox-4,oy-2),ImVec2(ox+fw+4,oy+fh),IM_COL32(0,0,0,180),4.f);
                    float lh=ImGui::GetFontSize()+2.f;
                    fg->AddText(ImVec2(ox,oy),IM_COL32(255,180,220,255),i1);
                    fg->AddText(ImVec2(ox,oy+lh),IM_COL32(255,180,220,255),i2);
                }

                } // end if(ea_w > 10 && ea_h > 10)

            // ── Bit Viewer (mode 7) ──────────────────────────────────────
            } else if(eid_mode == 7 && v.eid_data_ready.load()){
                const float LM=10.f, RM=10.f, TM=24.f, BM=10.f;
                float ea_x0=ov_x0+LM, ea_y0=ca_y0+TM;
                float ea_x1=ov_x1-RM, ea_y1=ca_y1-BM;
                float ea_w=ea_x1-ea_x0, ea_h=ea_y1-ea_y0;

                if(!v.eid_baud_mode || v.eid_baud_s0<0 || v.eid_baud_s1<0 || !v.eid_baseline_active){
                    {
                        char hdr[256]; snprintf(hdr,sizeof(hdr),"[Bits]");
                        fg->AddText(ImVec2(ea_x0, ca_y0+4), IM_COL32(160,160,180,220), hdr);
                        if(!v.sa_temp_path.empty()){
                            const char* fn=v.sa_temp_path.c_str();
                            const char* sep2=strrchr(fn,'/'); if(sep2) fn=sep2+1;
                            ImVec2 fsz=ImGui::CalcTextSize(fn);
                            fg->AddText(ImVec2(ea_x1-fsz.x, ca_y0+4), IM_COL32(160,160,180,220), fn);
                        }
                    }
                    fg->AddRectFilled(ImVec2(ea_x0,ea_y0),ImVec2(ea_x1,ea_y1),IM_COL32(8,8,12,255));
                    fg->AddRect(ImVec2(ea_x0,ea_y0),ImVec2(ea_x1,ea_y1),IM_COL32(60,60,80,255));
                    // 가운데 AUTO 버튼 하나. 예전엔 여기에 "baud 선을 B 로 찍고
                    // baseline 을 우클릭으로 만들라"는 사용법 안내가 박혀 있었는데,
                    // 그건 UI 설명문 금지 규칙에 걸리는 문장이었다. 이제 그 작업을
                    // 자동으로 하므로 문장 자체가 필요 없다.
                    {
                        const char* ab = "AUTO";
                        ImVec2 asz = ImGui::CalcTextSize(ab);
                        float bx0 = ea_x0+(ea_w-asz.x)*0.5f - 10.f;
                        float by0 = ea_y0+(ea_h-asz.y)*0.5f - 5.f;
                        float bx1 = bx0 + asz.x + 20.f, by1 = by0 + asz.y + 10.f;
                        bool ahov = io.MousePos.x>=bx0 && io.MousePos.x<=bx1 &&
                                    io.MousePos.y>=by0 && io.MousePos.y<=by1;
                        fg->AddRect(ImVec2(bx0,by0),ImVec2(bx1,by1),
                                    ahov?IM_COL32(255,255,255,255):IM_COL32(140,180,220,255));
                        fg->AddText(ImVec2(bx0+10.f,by0+5.f),
                                    ahov?IM_COL32(255,255,255,255):IM_COL32(140,180,220,255), ab);
                        if(ahov && ImGui::IsMouseClicked(ImGuiMouseButton_Left))
                            v.eid_auto_baud();
                    }
                } else {
                    // ── 비트 추출 ──
                    uint32_t sr=v.eid_sample_rate>0?v.eid_sample_rate:1;
                    double interval=v.eid_baud_s1-v.eid_baud_s0;
                    if(interval>0){
                        const std::vector<float>* src_data = nullptr;
                        switch(v.eid_baseline_imode){
                            case 0: src_data = v.eid_envelope.empty()   ? nullptr : &v.eid_envelope;  break;
                            case 1: src_data = v.eid_ch_i.empty()       ? nullptr : &v.eid_ch_i;      break;
                            case 2: src_data = v.eid_phase.empty()      ? nullptr : &v.eid_phase;     break;
                            case 3: src_data = v.eid_inst_freq.empty()  ? nullptr : &v.eid_inst_freq; break;
                            default: src_data = nullptr; break;
                        }

                        if(src_data && !src_data->empty()){
                            int64_t total=(int64_t)src_data->size();
                            float baseline=v.eid_baseline_val;

                            // 비트 추출 캐시 — 키 그대로면 전체 재추출 생략
                            static thread_local std::vector<uint8_t> bits_cache;
                            static thread_local double bits_c_s0=-1.0, bits_c_iv=-1.0;
                            static thread_local float bits_c_base=0.f;
                            static thread_local int bits_c_imode=-1;
                            static thread_local int64_t bits_c_total=-1;
                            static thread_local uint64_t bits_c_gen=(uint64_t)-1;
                            bool bits_ok = bits_c_s0==v.eid_baud_s0 && bits_c_iv==interval
                                        && bits_c_base==baseline
                                        && bits_c_imode==v.eid_baseline_imode
                                        && bits_c_total==total
                                        && bits_c_gen==v.eid_edit_gen;
                            if(!bits_ok){
                                bits_cache.clear();
                                const size_t BITS_MAX = (size_t)1 << 24;   // 서브샘플 interval 시 GB 단위 할당 방지
                                bits_cache.reserve(std::min(BITS_MAX, (size_t)((double)total/interval)+2));
                                double first_edge = std::fmod(v.eid_baud_s0, interval);
                                for(double edge = first_edge; edge + interval <= (double)total
                                                              && bits_cache.size() < BITS_MAX; edge += interval){
                                    double mid = edge + interval * 0.5;
                                    int64_t si = (int64_t)mid;
                                    if(si < 0 || si >= total) continue;
                                    bits_cache.push_back((*src_data)[si] > baseline ? 1 : 0);
                                }
                                bits_c_s0=v.eid_baud_s0; bits_c_iv=interval;
                                bits_c_base=baseline; bits_c_imode=v.eid_baseline_imode;
                                bits_c_total=total; bits_c_gen=v.eid_edit_gen;
                            }
                            const std::vector<uint8_t>& bits = bits_cache;

                            double baud_rate=(double)sr/interval;
                            double sig_len_s = (baud_rate > 0) ? (double)bits.size() / baud_rate : 0;
                            int n_bits=(int)bits.size();
                            int BPR = v.eid_bits_per_row;
                            int bit_off = std::max(0, std::min(v.eid_bits_offset, n_bits-1));

                            // ── 프레임 구조 자동 추출 ──
                            // 비트열이 실제로 다시 뽑힌 프레임에서만 돌린다.
                            // eid_edit_gen(IQ 편집 세대)로 게이트하면 안 된다 —
                            // 운용자가 baud 선이나 baseline 을 옮기면 비트열은
                            // 바뀌는데 그 값은 그대로라 결과가 낡은 채 남는다.
                            // bits_ok 는 캐시 적중 여부라 정확히 그 조건이다.
                            if(!bits_ok || !v.eid_frm_valid){
                                frame_analyze::Result fr = frame_analyze::analyze(bits);
                                v.eid_frm_pre_len   = fr.preamble_len;
                                v.eid_frm_period    = fr.period;
                                v.eid_frm_sync_len  = fr.sync_len;
                                v.eid_frm_sync_bits = fr.sync_bits;
                                v.eid_frm_payload   = fr.payload_len;
                                v.eid_frm_frames    = fr.frames;
                                v.eid_frm_valid     = true;
                            }

                            // ── 헤더 바 (다른 탭과 동일 위치) ──
                            {
                                char sig_len_str[32];
                                if(sig_len_s >= 1.0) snprintf(sig_len_str,sizeof(sig_len_str),"%.1f s",sig_len_s);
                                else snprintf(sig_len_str,sizeof(sig_len_str),"%.1f ms",sig_len_s*1000.0);
                                // 프레임 값은 검출된 것만 붙인다. 미검출을 "-" 로 채우면
                                // 줄만 길어지고 읽을 게 없다.
                                char frm[160]; frm[0]=0; size_t fo=0;
                                if(v.eid_frm_pre_len > 0)
                                    fo += snprintf(frm+fo,sizeof(frm)-fo," | Pre: %db",v.eid_frm_pre_len);
                                if(v.eid_frm_sync_len > 0)
                                    fo += snprintf(frm+fo,sizeof(frm)-fo," | Sync: %d'h%llX",
                                        v.eid_frm_sync_len,(unsigned long long)v.eid_frm_sync_bits);
                                if(v.eid_frm_period > 0)
                                    fo += snprintf(frm+fo,sizeof(frm)-fo," | Frame: %db x%d",
                                        v.eid_frm_period, v.eid_frm_frames);
                                if(v.eid_frm_payload > 0)
                                    snprintf(frm+fo,sizeof(frm)-fo," | Payload: %db",v.eid_frm_payload);
                                char hdr[520];
                                snprintf(hdr,sizeof(hdr),
                                    "Baud: %.0f | Bits: %d | Bytes: %d | %s%s",
                                    baud_rate, n_bits, n_bits/8, sig_len_str, frm);
                                fg->AddText(ImVec2(ea_x0, ca_y0+4), IM_COL32(160,160,180,220), hdr);
                                if(!v.sa_temp_path.empty()){
                                    const char* fn=v.sa_temp_path.c_str();
                                    const char* sep2=strrchr(fn,'/'); if(sep2) fn=sep2+1;
                                    ImVec2 fsz=ImGui::CalcTextSize(fn);
                                    fg->AddText(ImVec2(ea_x1-fsz.x, ca_y0+4), IM_COL32(160,160,180,220), fn);
                                }
                            }

                            // ── 컨트롤 바 (TM 영역 활용) ──
                            float font_h = ImGui::GetFontSize();
                            // 컨트롤을 헤더 바 아래 공간에 배치 (ea_y0 바로 위)
                            float ctrl_bar_y = ea_y0 - 1.f;

                            // 컨트롤 바 배경
                            fg->AddRectFilled(ImVec2(ea_x0, ctrl_bar_y), ImVec2(ea_x1, ctrl_bar_y+font_h+6.f),
                                              IM_COL32(18,18,28,255));
                            float cby = ctrl_bar_y + 3.f;
                            float cbx = ea_x0 + 8.f;

                            // [Bits/Row: N] - 클릭으로 순환
                            {
                                char rlbl[32]; snprintf(rlbl,sizeof(rlbl),"Bits/Row: %d", BPR);
                                ImVec2 rsz = ImGui::CalcTextSize(rlbl);
                                bool rhov = io.MousePos.x>=cbx && io.MousePos.x<=cbx+rsz.x &&
                                            io.MousePos.y>=cby && io.MousePos.y<=cby+font_h;
                                fg->AddText(ImVec2(cbx,cby), rhov?IM_COL32(255,255,255,255):IM_COL32(140,180,220,255), rlbl);
                                if(rhov && ImGui::IsMouseClicked(ImGuiMouseButton_Left)){
                                    static const int bpr_opts[]={8,16,32,64,128,256,512};
                                    int ci=0; for(int i=0;i<7;i++) if(bpr_opts[i]==BPR) ci=i;
                                    v.eid_bits_per_row = bpr_opts[(ci+1)%7];
                                    v.eid_bits_scroll = 0;
                                }
                                if(rhov && ImGui::IsMouseClicked(ImGuiMouseButton_Right)){
                                    static const int bpr_opts[]={8,16,32,64,128,256,512};
                                    int ci=0; for(int i=0;i<7;i++) if(bpr_opts[i]==BPR) ci=i;
                                    v.eid_bits_per_row = bpr_opts[(ci+6)%7];
                                    v.eid_bits_scroll = 0;
                                }
                                cbx += rsz.x + 16.f;
                            }
                            // [Offset: +/-] 수동 비트 오프셋
                            {
                                char olbl[32]; snprintf(olbl,sizeof(olbl),"Offset: %d", v.eid_bits_offset);
                                ImVec2 osz = ImGui::CalcTextSize(olbl);
                                fg->AddText(ImVec2(cbx,cby), IM_COL32(140,180,220,255), olbl);
                                cbx += osz.x + 4.f;
                                // [-] 버튼
                                {
                                    const char* ml = "-";
                                    ImVec2 ms = ImGui::CalcTextSize(ml);
                                    bool mh = io.MousePos.x>=cbx && io.MousePos.x<=cbx+ms.x+4 &&
                                              io.MousePos.y>=cby && io.MousePos.y<=cby+font_h;
                                    fg->AddText(ImVec2(cbx,cby), mh?IM_COL32(255,100,100,255):IM_COL32(180,180,200,255), ml);
                                    if(mh && ImGui::IsMouseClicked(ImGuiMouseButton_Left) && v.eid_bits_offset>0)
                                        v.eid_bits_offset--;
                                    cbx += ms.x + 4.f;
                                }
                                // [+] 버튼
                                {
                                    const char* pl = "+";
                                    ImVec2 ps = ImGui::CalcTextSize(pl);
                                    bool ph = io.MousePos.x>=cbx && io.MousePos.x<=cbx+ps.x+4 &&
                                              io.MousePos.y>=cby && io.MousePos.y<=cby+font_h;
                                    fg->AddText(ImVec2(cbx,cby), ph?IM_COL32(100,255,100,255):IM_COL32(180,180,200,255), pl);
                                    if(ph && ImGui::IsMouseClicked(ImGuiMouseButton_Left))
                                        v.eid_bits_offset++;
                                    cbx += ps.x + 16.f;
                                }
                            }
                            // [Copy] 버튼
                            static float copy_flash = 0.f;
                            {
                                const char* clbl = copy_flash>0 ? "Copied!" : "Copy";
                                ImVec2 csz = ImGui::CalcTextSize(clbl);
                                bool chov = io.MousePos.x>=cbx && io.MousePos.x<=cbx+csz.x &&
                                            io.MousePos.y>=cby && io.MousePos.y<=cby+font_h;
                                ImU32 ccol = copy_flash>0 ? IM_COL32(80,255,140,255) :
                                             (chov ? IM_COL32(255,255,255,255) : IM_COL32(140,180,220,255));
                                fg->AddText(ImVec2(cbx,cby), ccol, clbl);
                                if(chov && ImGui::IsMouseClicked(ImGuiMouseButton_Left)){
                                    // 비트열을 문자열로 변환 후 클립보드 복사
                                    std::string bstr; bstr.reserve(n_bits+n_bits/8);
                                    for(int i=bit_off;i<n_bits;i++){
                                        bstr += (bits[i]?'1':'0');
                                        if((i-bit_off+1)%8==0 && i+1<n_bits) bstr += ' ';
                                    }
                                    ImGui::SetClipboardText(bstr.c_str());
                                    copy_flash = 1.5f;
                                }
                                if(copy_flash > 0) copy_flash -= io.DeltaTime;
                            }

                            float data_y0 = ctrl_bar_y + font_h + 7.f;

                            // 배경
                            fg->AddRectFilled(ImVec2(ea_x0,data_y0),ImVec2(ea_x1,ea_y1),IM_COL32(8,8,12,255));
                            fg->AddRect(ImVec2(ea_x0,data_y0),ImVec2(ea_x1,ea_y1),IM_COL32(60,60,80,255));

                            // 마우스 호버 영역
                            bool mouse_in_bits = io.MousePos.x>=ea_x0 && io.MousePos.x<=ea_x1 &&
                                                 io.MousePos.y>=data_y0 && io.MousePos.y<=ea_y1;

                            // 비트 오프셋 적용
                            int disp_bits = n_bits - bit_off;
                            if(disp_bits < 0) disp_bits = 0;
                            int total_rows = (disp_bits + BPR - 1) / BPR;

                            if(v.eid_bits_view == 0 || v.eid_bits_view == 1){
                                // ══════ 텍스트 뷰 (BIN 또는 HEX) ══════
                                ImFont* bfnt = g_bits_font ? g_bits_font : ImGui::GetFont();
                                float bfh = bfnt->LegacySize;
                                float line_h = bfh + 4.f;
                                float cx=ea_x0+8.f;
                                float b_ch_w = bfnt->CalcTextSizeA(bfh,FLT_MAX,-1.f,"0").x;

                                int GROUPS = BPR / 8;
                                if(GROUPS < 1) GROUPS = 1;
                                float content_w=ea_w-16.f;
                                float zoom = v.eid_bits_zoom;
                                float bit_cw, hex_byte_w, grp_gap;
                                if(v.eid_bits_view == 0){
                                    // BIN: 고정 간격 * 줌
                                    bit_cw = b_ch_w * zoom;
                                    grp_gap = b_ch_w * 0.5f * zoom;
                                    hex_byte_w = 0;
                                } else {
                                    // HEX: 고정 간격 * 줌
                                    grp_gap = 0;
                                    hex_byte_w = b_ch_w * 3.0f * zoom;
                                    bit_cw = 0;
                                }
                                // 전체 행 폭 계산 (스크롤 범위용)
                                float total_row_w = (v.eid_bits_view == 0)
                                    ? BPR * bit_cw + (GROUPS-1) * grp_gap
                                    : GROUPS * hex_byte_w;

                                // 헤더: BIN / HEX / BITMAP 뷰 토글 버튼
                                float cy = data_y0 + 2.f;
                                {
                                    // BIN / HEX / BITMAP (우측 정렬)
                                    const char* fmt_btns[] = {"BIN","HEX","BITMAP"};
                                    float rx = ea_x1 - 8.f;
                                    for(int fi2=2;fi2>=0;fi2--){
                                        ImVec2 fsz2 = bfnt->CalcTextSizeA(bfh, FLT_MAX, -1.f, fmt_btns[fi2]);
                                        float bx2 = rx - fsz2.x;
                                        bool fsel = (v.eid_bits_view == fi2);
                                        bool fhov = io.MousePos.x>=bx2 && io.MousePos.x<=bx2+fsz2.x &&
                                                    io.MousePos.y>=cy && io.MousePos.y<=cy+bfh;
                                        ImU32 fcol = fsel ? IM_COL32(80,255,140,255) :
                                                     fhov ? IM_COL32(255,255,255,255) : IM_COL32(140,180,220,255);
                                        fg->AddText(bfnt,bfh,ImVec2(bx2,cy),fcol,fmt_btns[fi2]);
                                        if(fhov && ImGui::IsMouseClicked(ImGuiMouseButton_Left)){
                                            v.eid_bits_view = fi2;
                                        }
                                        rx = bx2 - 20.f;
                                    }
                                }
                                cy+=line_h;
                                fg->AddLine(ImVec2(ea_x0+4,cy-1),ImVec2(ea_x1-4,cy-1),IM_COL32(50,50,70,255));

                                {
                                    // ══════ Binary+Hex 뷰 ══════
                                    int vis_rows = (int)((ea_y1 - cy) / line_h);
                                    if(vis_rows < 1) vis_rows = 1;
                                    int max_scroll = std::max(0, total_rows - vis_rows);

                                    // 스크롤바
                                    if(total_rows > vis_rows){
                                        float sb_x = ea_x1 + 2.f;
                                        float sb_h = ea_y1 - cy;
                                        float thumb_h = std::max(20.f, sb_h * (float)vis_rows / (float)total_rows);
                                        float thumb_y = cy + (sb_h - thumb_h) * (float)v.eid_bits_scroll / (float)max_scroll;
                                        fg->AddRectFilled(ImVec2(sb_x,cy),ImVec2(sb_x+4,ea_y1),IM_COL32(30,30,45,255));
                                        fg->AddRectFilled(ImVec2(sb_x,thumb_y),ImVec2(sb_x+4,thumb_y+thumb_h),
                                                          IM_COL32(80,80,120,255),2.f);
                                    }

                                    // Ctrl+휠: 줌 / 일반 휠: 수직 스크롤
                                    if(mouse_in_bits && io.MouseWheel != 0){
                                        if(io.KeyCtrl){
                                            float zf = (io.MouseWheel > 0) ? 1.15f : 0.87f;
                                            v.eid_bits_zoom = std::max(0.2f, std::min(5.0f, v.eid_bits_zoom * zf));
                                        } else {
                                            v.eid_bits_scroll -= (int)(io.MouseWheel * 3);
                                        }
                                    }
                                    v.eid_bits_scroll = std::max(0, std::min(v.eid_bits_scroll, max_scroll));

                                    // 수평 스크롤 범위
                                    float max_hscroll = std::max(0.f, total_row_w - content_w);
                                    v.eid_bits_hscroll = std::max(0.f, std::min(v.eid_bits_hscroll, max_hscroll));
                                    float draw_ox = cx - v.eid_bits_hscroll;

                                    // 데이터 렌더링
                                    fg->PushClipRect(ImVec2(ea_x0,cy),ImVec2(ea_x1,ea_y1),true);
                                    for(int row=v.eid_bits_scroll; row<total_rows && cy<ea_y1-line_h; row++){
                                        int bi = bit_off + row * BPR;
                                        // 수평 컬링: 뷰포트 밖 그룹은 AddText 자체를 생략
                                        // (클립렉트는 렌더만 자르고 드로우콜 비용은 그대로였다)
                                        if(v.eid_bits_view == 0){
                                            float grp_w=8*bit_cw+grp_gap;
                                            float bx2=draw_ox;
                                            for(int gi=0;gi<BPR&&bi+gi<n_bits;gi+=8){
                                                if(bx2 > ea_x1) break;
                                                if(bx2 + 8*bit_cw >= ea_x0){
                                                    for(int k=0;k<8&&bi+gi+k<n_bits;k++){
                                                        char c[2]={bits[bi+gi+k]?'1':'0',0};
                                                        ImU32 bc=bits[bi+gi+k]?IM_COL32(100,220,255,255):IM_COL32(90,90,110,255);
                                                        fg->AddText(bfnt,bfh,ImVec2(bx2+k*bit_cw,cy),bc,c);
                                                    }
                                                }
                                                bx2+=grp_w;
                                            }
                                        } else {
                                            float hx=draw_ox;
                                            for(int gi=0;gi<BPR&&bi+gi<n_bits;gi+=8){
                                                if(hx > ea_x1) break;
                                                if(hx + hex_byte_w >= ea_x0){
                                                    uint8_t byte_val=0;
                                                    int valid=0;
                                                    for(int k=0;k<8&&bi+gi+k<n_bits;k++){
                                                        byte_val=(byte_val<<1)|bits[bi+gi+k];
                                                        valid++;
                                                    }
                                                    if(valid==8){
                                                        char hstr[4]; snprintf(hstr,sizeof(hstr),"%02X",byte_val);
                                                        fg->AddText(bfnt,bfh,ImVec2(hx,cy),IM_COL32(120,200,255,255),hstr);
                                                    }
                                                }
                                                hx+=hex_byte_w;
                                            }
                                        }
                                        cy+=line_h;
                                    }
                                    fg->PopClipRect();

                                    // 수평 스크롤바 (하단)
                                    if(max_hscroll > 0){
                                        float hsb_y = ea_y1 + 2.f;
                                        float hsb_w = ea_x1 - ea_x0;
                                        float hthumb_w = std::max(20.f, hsb_w * content_w / total_row_w);
                                        float hthumb_x = ea_x0 + (hsb_w - hthumb_w) * v.eid_bits_hscroll / max_hscroll;
                                        fg->AddRectFilled(ImVec2(ea_x0,hsb_y),ImVec2(ea_x1,hsb_y+4),IM_COL32(30,30,45,255));
                                        fg->AddRectFilled(ImVec2(hthumb_x,hsb_y),ImVec2(hthumb_x+hthumb_w,hsb_y+4),
                                                          IM_COL32(80,80,120,255),2.f);
                                        // 수평 스크롤바 드래그
                                        static bool hsb_drag = false;
                                        static float hsb_drag_start = 0;
                                        if(io.MousePos.y >= hsb_y-4 && io.MousePos.y <= hsb_y+8 &&
                                           io.MousePos.x >= ea_x0 && io.MousePos.x <= ea_x1){
                                            if(ImGui::IsMouseClicked(0)){
                                                hsb_drag = true;
                                                hsb_drag_start = io.MousePos.x;
                                            }
                                        }
                                        if(hsb_drag){
                                            if(ImGui::IsMouseDown(0)){
                                                float dx = io.MousePos.x - hsb_drag_start;
                                                hsb_drag_start = io.MousePos.x;
                                                v.eid_bits_hscroll += dx * (max_hscroll / (hsb_w - hthumb_w + 1.f));
                                                v.eid_bits_hscroll = std::max(0.f, std::min(v.eid_bits_hscroll, max_hscroll));
                                            } else hsb_drag = false;
                                        }
                                    }

                                    // hover 비트번호 (BIN/HEX 공통)
                                    if(mouse_in_bits){
                                        // cy_start는 데이터 시작 Y (헤더+구분선 아래)
                                        // 헤더줄 = data_y0+2 ~ data_y0+2+line_h, 구분선, 데이터시작
                                        float data_start_y = data_y0 + 2.f + line_h + 1.f; // 헤더+구분선 다음
                                        if(io.MousePos.y >= data_start_y){
                                            int hr = v.eid_bits_scroll + (int)((io.MousePos.y - data_start_y) / line_h);
                                            float mx_rel = io.MousePos.x - cx + v.eid_bits_hscroll;
                                            int hc = -1;
                                            if(v.eid_bits_view == 0){
                                                // BIN: 비트 단위
                                                for(int gi=0;gi<GROUPS;gi++){
                                                    float gx0 = gi*(8*bit_cw+grp_gap);
                                                    float gx1 = gx0 + 8*bit_cw;
                                                    if(mx_rel >= gx0 && mx_rel < gx1){
                                                        hc = gi*8 + (int)((mx_rel-gx0)/bit_cw);
                                                        break;
                                                    }
                                                }
                                            } else {
                                                // HEX: 바이트 단위 → 바이트*8
                                                int byte_idx = (int)(mx_rel / hex_byte_w);
                                                if(byte_idx >= 0 && byte_idx < GROUPS) hc = byte_idx * 8;
                                            }
                                            if(hc >= 0 && hr >= 0 && hr < total_rows){
                                                int hbi = bit_off + hr * BPR + hc;
                                                if(hbi >= 0 && hbi < n_bits){
                                                    char tip[32]; snprintf(tip,sizeof(tip),"%d",hbi+1);
                                                    ImVec2 tsz=ImGui::CalcTextSize(tip);
                                                    float tx=io.MousePos.x+12.f, ty=io.MousePos.y-tsz.y-4.f;
                                                    fg->AddRectFilled(ImVec2(tx-3,ty-2),ImVec2(tx+tsz.x+3,ty+tsz.y+2),
                                                                      IM_COL32(0,0,0,200),3.f);
                                                    fg->AddText(ImVec2(tx,ty),IM_COL32(255,255,255,255),tip);
                                                }
                                            }
                                        }
                                    }
                                }

                            } else if(v.eid_bits_view == 2){
                                // ══════ BITMAP 뷰 ══════
                                // 헤더 버튼 (BIN/HEX/BITMAP 전환용)
                                {
                                    ImFont* bfnt = g_bits_font ? g_bits_font : ImGui::GetFont();
                                    float bfh2 = bfnt->LegacySize;
                                    float cy_hdr = data_y0 + 2.f;
                                    // BIN/HEX/BITMAP (우측)
                                    const char* fmt_btns[] = {"BIN","HEX","BITMAP"};
                                    float rx2 = ea_x1 - 8.f;
                                    for(int fi2=2;fi2>=0;fi2--){
                                        ImVec2 fsz2 = bfnt->CalcTextSizeA(bfh2, FLT_MAX, -1.f, fmt_btns[fi2]);
                                        float bx2 = rx2 - fsz2.x;
                                        bool fsel = (v.eid_bits_view == fi2);
                                        bool fhov = io.MousePos.x>=bx2 && io.MousePos.x<=bx2+fsz2.x &&
                                                    io.MousePos.y>=cy_hdr && io.MousePos.y<=cy_hdr+bfh2;
                                        ImU32 fcol = fsel ? IM_COL32(80,255,140,255) :
                                                     fhov ? IM_COL32(255,255,255,255) : IM_COL32(140,180,220,255);
                                        fg->AddText(bfnt,bfh2,ImVec2(bx2,cy_hdr),fcol,fmt_btns[fi2]);
                                        if(fhov && ImGui::IsMouseClicked(ImGuiMouseButton_Left)){
                                            v.eid_bits_view = fi2;
                                        }
                                        rx2 = bx2 - 20.f;
                                    }
                                }

                                float avail_w = ea_w - 8.f;
                                float cell_w = avail_w / (float)BPR;
                                if(cell_w < 1.f) cell_w = 1.f;
                                float cell_h = cell_w; // 정사각형
                                if(cell_h > 12.f) cell_h = 12.f;
                                if(cell_h < 2.f) cell_h = 2.f;
                                float line_h_v = cell_h + 1.f;

                                ImFont* bfnt_bm = g_bits_font ? g_bits_font : ImGui::GetFont();
                                float cy = data_y0 + bfnt_bm->LegacySize + 8.f; // 헤더 아래

                                // 스크롤 처리
                                int vis_rows = (int)((ea_y1 - cy) / line_h_v);
                                if(vis_rows < 1) vis_rows = 1;
                                int max_scroll = std::max(0, total_rows - vis_rows);
                                if(mouse_in_bits && io.MouseWheel != 0){
                                    v.eid_bits_scroll -= (int)(io.MouseWheel * 5);
                                }
                                v.eid_bits_scroll = std::max(0, std::min(v.eid_bits_scroll, max_scroll));

                                // 스크롤바
                                if(total_rows > vis_rows){
                                    float sb_x = ea_x1 + 2.f;
                                    float sb_h = ea_y1 - cy;
                                    float thumb_h = std::max(20.f, sb_h * (float)vis_rows / (float)total_rows);
                                    float thumb_y = cy + (sb_h - thumb_h) * (float)v.eid_bits_scroll / (float)max_scroll;
                                    fg->AddRectFilled(ImVec2(sb_x,cy),ImVec2(sb_x+4,ea_y1),IM_COL32(30,30,45,255));
                                    fg->AddRectFilled(ImVec2(sb_x,thumb_y),ImVec2(sb_x+4,thumb_y+thumb_h),
                                                      IM_COL32(80,80,120,255),2.f);
                                }

                                // 비트맵 렌더링
                                float cx = ea_x0 + 4.f;
                                fg->PushClipRect(ImVec2(ea_x0,cy),ImVec2(ea_x1,ea_y1),true);
                                for(int row=v.eid_bits_scroll; row<total_rows && cy<ea_y1; row++){
                                    int bi = bit_off + row * BPR;
                                    // 0 비트는 배경(거의 검은색)에 맡기고 1 비트만, 화면 밖 셀은 생략
                                    for(int k=0; k<BPR && bi+k<n_bits; k++){
                                        float x0 = cx + k * cell_w;
                                        if(x0 >= ea_x1) break;
                                        if(!bits[bi+k]) continue;
                                        float x1 = x0 + cell_w - 0.5f;
                                        fg->AddRectFilled(ImVec2(x0,cy),ImVec2(x1,cy+cell_h),IM_COL32(220,240,255,255));
                                    }
                                    cy += line_h_v;
                                }
                                fg->PopClipRect();

                                // 마우스 호버 비트번호
                                float bm_start_y = data_y0 + bfnt_bm->LegacySize + 8.f;
                                if(mouse_in_bits && io.MousePos.y >= bm_start_y){
                                    int hover_row = v.eid_bits_scroll + (int)((io.MousePos.y - bm_start_y) / line_h_v);
                                    int hover_col = (int)((io.MousePos.x - ea_x0 - 4.f) / cell_w);
                                    if(hover_col>=0 && hover_col<BPR && hover_row>=0 && hover_row<total_rows){
                                        int hover_bi = bit_off + hover_row * BPR + hover_col;
                                        if(hover_bi >= 0 && hover_bi < n_bits){
                                            char tip[32]; snprintf(tip,sizeof(tip),"%d",hover_bi+1);
                                            ImVec2 tsz = ImGui::CalcTextSize(tip);
                                            float tx = io.MousePos.x + 12.f;
                                            float ty = io.MousePos.y - tsz.y - 4.f;
                                            fg->AddRectFilled(ImVec2(tx-3,ty-2),ImVec2(tx+tsz.x+3,ty+tsz.y+2),
                                                              IM_COL32(0,0,0,200),3.f);
                                            fg->AddText(ImVec2(tx,ty),IM_COL32(255,255,255,255),tip);
                                        }
                                    }
                                }
                            }

                            // Home/End 키
                            if(mouse_in_bits){
                                if(ImGui::IsKeyPressed(ImGuiKey_Home,false)) v.eid_bits_scroll=0;
                                if(ImGui::IsKeyPressed(ImGuiKey_End,false)) v.eid_bits_scroll=999999;
                                // 방향키: Up/Down = Bits/Row +-1, Left/Right = Offset +-1
                                if(ImGui::IsKeyPressed(ImGuiKey_UpArrow,true)){
                                    v.eid_bits_per_row = v.eid_bits_per_row + 1;
                                    v.eid_bits_scroll = 0;
                                }
                                if(ImGui::IsKeyPressed(ImGuiKey_DownArrow,true)){
                                    v.eid_bits_per_row = std::max(1, v.eid_bits_per_row - 1);
                                    v.eid_bits_scroll = 0;
                                }
                                if(ImGui::IsKeyPressed(ImGuiKey_RightArrow,true)){
                                    v.eid_bits_offset = std::max(0, v.eid_bits_offset - 1);
                                }
                                if(ImGui::IsKeyPressed(ImGuiKey_LeftArrow,true)){
                                    v.eid_bits_offset++;
                                }
                            }
                        }
                    }
                }

            }
            // ── 태그 컨텍스트 메뉴 ────────────────────────────────────
            bool ctx_valid = eid_tag_ctx.open &&
                (eid_tag_ctx.is_pending ? v.eid_pending_active
                                        : (eid_tag_ctx.tag_idx>=0 && eid_tag_ctx.tag_idx<(int)v.eid_tags.size()));
            if(ctx_valid){
                ImGui::SetNextWindowPos(ImVec2(eid_tag_ctx.x,eid_tag_ctx.y));
                ImGui::SetNextWindowSize(ImVec2(180.f,0.f));
                ImGui::SetNextWindowBgAlpha(0.95f);
                ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding,6.f);
                ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding,ImVec2(6.f,6.f));
                ImGui::PushStyleColor(ImGuiCol_WindowBg,ImVec4(0.10f,0.12f,0.18f,1.f));
                ImGui::Begin("##eid_tag_ctx",nullptr,
                    ImGuiWindowFlags_NoTitleBar|ImGuiWindowFlags_NoResize|
                    ImGuiWindowFlags_NoMove|ImGuiWindowFlags_NoScrollbar|
                    ImGuiWindowFlags_AlwaysAutoResize|ImGuiWindowFlags_NoDecoration);

                // 현재 메뉴 대상의 샘플 범위
                double ctx_s0 = eid_tag_ctx.is_pending ? v.eid_pending_s0 : v.eid_tags[eid_tag_ctx.tag_idx].s0;
                double ctx_s1 = eid_tag_ctx.is_pending ? v.eid_pending_s1 : v.eid_tags[eid_tag_ctx.tag_idx].s1;

                if(eid_tag_ctx.renaming){
                    // Rename 입력창 (창 너비에 맞춤)
                    if(!eid_tag_ctx.rename_focused){
                        ImGui::SetKeyboardFocusHere();
                        eid_tag_ctx.rename_focused=true;
                    }
                    ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x);
                    if(ImGui::InputText("##tag_rename",eid_tag_ctx.rename_buf,32,
                                        ImGuiInputTextFlags_EnterReturnsTrue)){
                        strncpy(v.eid_tags[eid_tag_ctx.tag_idx].label,eid_tag_ctx.rename_buf,31);
                        eid_tag_ctx.renaming=false; eid_tag_ctx.open=false;
                    }
                    if(ImGui::IsKeyPressed(ImGuiKey_Escape)){
                        eid_tag_ctx.renaming=false; eid_tag_ctx.open=false;
                    }
                } else if(eid_tag_ctx.is_pending){
                    // ── 임시 선택 영역 메뉴 ──
                    if(ImGui::Selectable("  Make Tag")){
                        v.eid_push_undo(false);  // 태그만 — IQ 미변경 (light)
                        static const ImU32 tc[]={IM_COL32(255,180,60,200),IM_COL32(100,200,255,200),
                            IM_COL32(255,100,255,200),IM_COL32(100,255,180,200),
                            IM_COL32(255,255,100,200),IM_COL32(180,140,255,200)};
                        FFTViewer::EidTag tag;
                        tag.s0=ctx_s0; tag.s1=ctx_s1;
                        tag.color=tc[v.eid_tags.size()%6];
                        snprintf(tag.label,sizeof(tag.label),"Tag %d",(int)v.eid_tags.size()+1);
                        v.eid_tags.push_back(tag);
                        v.eid_auto_analyze_tag(v.eid_tags.back());
                        v.eid_pending_active=false;
                        eid_tag_ctx.open=false;
                    }
                    if(ImGui::Selectable("  Remove Tag")){
                        v.eid_pending_active=false;
                        eid_tag_ctx.open=false;
                    }
                    ImGui::Separator();
                    if(ImGui::Selectable("  Select Samples")){
                        v.eid_push_undo();
                        eid_tag_ctx.open=false;
                        v.eid_pending_active=false;
                        v.eid_select_samples(ctx_s0,ctx_s1);
                    }
                    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0f,0.35f,0.35f,1.0f));
                    if(ImGui::Selectable("  Remove Samples")){
                        ImGui::PopStyleColor();
                        v.eid_push_undo();
                        eid_tag_ctx.open=false;
                        v.eid_pending_active=false;
                        v.eid_remove_samples(ctx_s0,ctx_s1);
                    } else { ImGui::PopStyleColor(); }
                } else {
                    // ── 확정 태그 메뉴 ──
                    if(ImGui::Selectable("  Rename Tag")){
                        v.eid_push_undo(false);  // 태그만 — IQ 미변경 (light)
                        eid_tag_ctx.renaming=true; eid_tag_ctx.rename_focused=false;
                    }
                    if(ImGui::Selectable("  Remove Tag")){
                        v.eid_push_undo(false);  // 태그만 — IQ 미변경 (light)
                        v.eid_tags.erase(v.eid_tags.begin()+eid_tag_ctx.tag_idx);
                        eid_tag_ctx.open=false;
                    }
                    ImGui::Separator();
                    if(ImGui::Selectable("  Select Samples")){
                        v.eid_push_undo();
                        eid_tag_ctx.open=false;
                        v.eid_select_samples(ctx_s0,ctx_s1);
                    }
                    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0f,0.35f,0.35f,1.0f));
                    if(ImGui::Selectable("  Remove Samples")){
                        ImGui::PopStyleColor();
                        v.eid_push_undo();
                        eid_tag_ctx.open=false;
                        v.eid_remove_samples(ctx_s0,ctx_s1);
                    } else { ImGui::PopStyleColor(); }
                }

                // 메뉴 바깥 클릭 시 닫기
                if(!eid_tag_ctx.renaming &&
                   !ImGui::IsWindowHovered(ImGuiHoveredFlags_AllowWhenBlockedByActiveItem) &&
                   (ImGui::IsMouseClicked(ImGuiMouseButton_Left)||ImGui::IsMouseClicked(ImGuiMouseButton_Right))){
                    eid_tag_ctx.open=false;
                }
                ImGui::End();
                ImGui::PopStyleColor();
                ImGui::PopStyleVar(2);
            }

            // ── Spectrogram 빈 영역 우클릭 Save File 메뉴 ─────────────────
            if(eid_save_ctx.open){
                ImGui::SetNextWindowPos(ImVec2(eid_save_ctx.x, eid_save_ctx.y));
                ImGui::SetNextWindowSize(ImVec2(180.f, 0.f));
                ImGui::SetNextWindowBgAlpha(0.95f);
                ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 6.f);
                ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(6.f,6.f));
                ImGui::PushStyleColor(ImGuiCol_WindowBg, ImVec4(0.10f,0.12f,0.18f,1.f));
                ImGui::Begin("##eid_save_ctx", nullptr,
                    ImGuiWindowFlags_NoTitleBar|ImGuiWindowFlags_NoResize|
                    ImGuiWindowFlags_NoMove|ImGuiWindowFlags_NoScrollbar|
                    ImGuiWindowFlags_AlwaysAutoResize|ImGuiWindowFlags_NoDecoration);

                // Save File: 중앙정렬 텍스트 셀렉터블
                const char* lbl = "Save File";
                float avail_w = ImGui::GetContentRegionAvail().x;
                ImVec2 ts = ImGui::CalcTextSize(lbl);
                float row_h = ts.y + ImGui::GetStyle().FramePadding.y * 2.f;
                ImVec2 cp = ImGui::GetCursorScreenPos();
                bool clicked = ImGui::Selectable("##eid_save_sel", false, 0, ImVec2(avail_w, row_h));
                ImGui::GetWindowDrawList()->AddText(
                    ImVec2(cp.x + (avail_w - ts.x) * 0.5f,
                           cp.y + (row_h  - ts.y) * 0.5f),
                    ImGui::GetColorU32(ImGuiCol_Text), lbl);

                if(clicked){
                    // InfoModal을 EID Save File 플로우로 열기
                    std::string default_path = v.eid_default_filtered_path();
                    if(!default_path.empty()){
                        info_modal.open = true;
                        info_modal.save_and_write = true;
                        info_modal.src_filepath = v.sa_temp_path;
                        info_modal.filepath = default_path;
                        info_modal.info_path = default_path + ".info";
                        info_modal.exists = false;
                        info_modal.utc_off_override = v.utc_offset_hours();
                        // pre-fill: 원본 .info 있으면 그 내용으로, 없으면 autofill
                        std::string src_info = v.sa_temp_path + ".info";
                        if(access(src_info.c_str(), F_OK) == 0){
                            std::string dst_ip = info_modal.info_path;
                            info_modal.info_path = src_info;
                            memset(info_modal.fields, 0, sizeof(info_modal.fields));
                            info_modal.load();
                            info_modal.info_path = dst_ip;
                        } else {
                            const char* bn = strrchr(default_path.c_str(), '/');
                            bn = bn ? bn+1 : default_path.c_str();
                            info_modal.autofill(std::string(bn));
                        }
                        info_modal.init_ext();
                        // 저장 콜백: InfoModal Add > new_path에 WAV 생성
                        info_modal.save_file_fn = [&v](const std::string& out_path) -> std::string {
                            return v.eid_save_filtered_to(out_path);
                        };
                    }
                    eid_save_ctx.open=false;
                }

                // 메뉴 바깥 클릭 시 닫기
                if(!ImGui::IsWindowHovered(ImGuiHoveredFlags_AllowWhenBlockedByActiveItem) &&
                   (ImGui::IsMouseClicked(ImGuiMouseButton_Left)||ImGui::IsMouseClicked(ImGuiMouseButton_Right))){
                    eid_save_ctx.open=false;
                }
                ImGui::End();
                ImGui::PopStyleColor();
                ImGui::PopStyleVar(2);
            }

            ImGui::End();
            ImGui::PopStyleColor();
            ImGui::PopStyleVar();
        } // end Signal Analysis overlay

        // ╔══════════════════════════════════════════════════════════════════╗
        // ║  DIGITAL DECODE 오버레이 (Q키 토글)                              ║
        // ╚══════════════════════════════════════════════════════════════════╝
        // ╔══════════════════════════════════════════════════════════════════╗
        // ║  LOG 오버레이 (L키 토글)                                        ║
        // ╚══════════════════════════════════════════════════════════════════╝
        if(v.log_panel_open){
            ImGui::SetNextWindowPos(ImVec2(0,0));
            ImGui::SetNextWindowSize(ImVec2(disp_w, disp_h - TOPBAR_H));
            if(top_ov() == 2) ImGui::SetNextWindowFocus();
            ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0,0));
            ImGui::PushStyleColor(ImGuiCol_WindowBg, ImVec4(0.03f,0.03f,0.05f,0.97f));
            ImGui::Begin("##log_overlay", nullptr,
                ImGuiWindowFlags_NoTitleBar|ImGuiWindowFlags_NoResize|
                ImGuiWindowFlags_NoMove|ImGuiWindowFlags_NoScrollbar);

            ImDrawList* lfg = ImGui::GetWindowDrawList();
            const float LB_H = 22.f;
            const float ov_h = disp_h - TOPBAR_H;  // 하단바 제외한 오버레이 높이
            float lb_y0 = 0, lb_y1 = LB_H;

            // 서브바 배경
            lfg->AddRectFilled(ImVec2(0, lb_y0), ImVec2(disp_w, lb_y1), IM_COL32(25,25,35,255));
            lfg->AddLine(ImVec2(0,lb_y1-1), ImVec2(disp_w,lb_y1-1), IM_COL32(50,50,65,255));

            // 타이틀
            float lbl_ty = lb_y0 + 3.f;
            lfg->AddText(ImVec2(8, lbl_ty), IM_COL32(200,200,220,255), "LOG");

            // 3칸 영역 계산
            float col_w = disp_w / 2.0f;
            float ca_y0 = lb_y1;
            static const char* col_names[] = {"HOST", "SERVER"};
            static const ImU32 col_colors[] = {
                IM_COL32(80,255,160,255),  // HOST: 녹색
                IM_COL32(255,200,80,255),  // SERVER: 주황
            };

            // 네트워크 속도 계산 (1초 간격)
            static double net_last_time = 0;
            static uint64_t net_last_tx = 0, net_last_rx = 0;
            static float net_tx_speed = 0, net_rx_speed = 0;
            double now_t = ImGui::GetTime();
            if(now_t - net_last_time >= 1.0){
                uint64_t cur_tx = 0, cur_rx = 0;
                if(v.net_cli){
                    auto st = v.net_cli->collect_stats();
                    cur_tx += st.tx_bytes; cur_rx += st.rx_bytes;
                }
                double dt = now_t - net_last_time;
                if(dt > 0 && net_last_time > 0){
                    net_tx_speed = (float)((cur_tx - net_last_tx) / dt);
                    net_rx_speed = (float)((cur_rx - net_last_rx) / dt);
                }
                net_last_tx = cur_tx; net_last_rx = cur_rx;
                net_last_time = now_t;
            }

            for(int c = 0; c < 2; c++){
                float cx0 = c * col_w;
                float cx1 = cx0 + col_w;

                // 칸 구분선
                if(c > 0)
                    lfg->AddLine(ImVec2(cx0, ca_y0), ImVec2(cx0, ov_h), IM_COL32(50,50,65,255));

                // 칸 헤더
                lfg->AddRectFilled(ImVec2(cx0, ca_y0), ImVec2(cx1, ca_y0+20), IM_COL32(20,20,30,255));
                ImVec2 nsz = ImGui::CalcTextSize(col_names[c]);
                lfg->AddText(ImVec2(cx0 + (col_w-nsz.x)/2, ca_y0+2), col_colors[c], col_names[c]);

                // 네트워크 속도 (하단)
                float bot_y = ov_h - 20.f;
                lfg->AddRectFilled(ImVec2(cx0, bot_y), ImVec2(cx1, ov_h), IM_COL32(15,15,22,255));
                lfg->AddLine(ImVec2(cx0, bot_y), ImVec2(cx1, bot_y), IM_COL32(50,50,65,255));
                auto fmt_speed = [](float bps) -> std::string {
                    char b[32];
                    if(bps >= 1e6f) snprintf(b,sizeof(b),"%.1f MB/s", bps/1e6f);
                    else if(bps >= 1e3f) snprintf(b,sizeof(b),"%.1f KB/s", bps/1e3f);
                    else snprintf(b,sizeof(b),"%.0f B/s", bps);
                    return b;
                };
                if(c == 0){ // HOST
                    if(v.net_cli){
                        auto s = fmt_speed(net_rx_speed);
                        char line[64]; snprintf(line,sizeof(line),"RX %s  TX %s", s.c_str(), fmt_speed(net_tx_speed).c_str());
                        lfg->AddText(ImVec2(cx0+6, bot_y+3), IM_COL32(120,120,140,255), line);
                    }
                }

                // 로그 내용 (스크롤 가능 자식 창)
                float log_y0 = ca_y0 + 22;
                float log_h = bot_y - log_y0;
                char child_id[16]; snprintf(child_id,sizeof(child_id),"##log_c%d",c);
                ImGui::SetCursorScreenPos(ImVec2(cx0, log_y0));
                ImGui::BeginChild(child_id, ImVec2(col_w, log_h), false);
                {
                    std::lock_guard<std::mutex> lk(v.log_mtx);
                    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.7f,0.7f,0.75f,1.f));
                    // 보이는 행만 제출 (클리퍼) — lock 범위는 그대로
                    ImGuiListClipper clip;
                    clip.Begin((int)v.log_buf[c].size());
                    while(clip.Step()){
                        for(int li=clip.DisplayStart; li<clip.DisplayEnd; li++){
                            auto& e = v.log_buf[c][li];
                            ImGui::Selectable(e.msg, false, ImGuiSelectableFlags_AllowDoubleClick);
                            // 우클릭으로 복사
                            if(ImGui::IsItemHovered() && ImGui::IsMouseClicked(1)){
                                ImGui::SetClipboardText(e.msg);
                            }
                        }
                    }
                    ImGui::PopStyleColor();
                }
                if(v.log_scroll[c]){
                    ImGui::SetScrollHereY(1.f);
                    v.log_scroll[c] = false;
                }
                ImGui::EndChild();
            }

            ImGui::End();
            ImGui::PopStyleColor();
            ImGui::PopStyleVar();
        } // end LOG overlay

        // ── Long Waterfall viewer (host's own files + JOIN downloaded files) ─
        LongWaterfallView::draw_modal(v, cli);

        // ── Signal Library overlay ────────────────────────────────────────
        SigLibView::draw_overlay(v, cli);

        // ── Mission modal + toast ─────────────────────────────────────────
        MissionView::draw_modal(v, cli);
        MissionView::draw_toast();

        // ── ACARS 오버레이 (하단바 ACARS 버튼으로 토글) ──────────────────────
        static bool s_demod_prev=false;
        if(v.demod_panel_open) demod_draw_panel(v, !s_demod_prev);
        else v.ais_fullscreen=false;   // 패널 닫히면 AIS 전체화면 미러도 해제 (상단바 복귀)
        s_demod_prev = v.demod_panel_open;

        // ── DF 설정 오버레이 (하단바 DF 로 토글) ─────────────────────────
        { static bool s_df_prev = false;
          if(v.df_panel_open) df_draw_panel(v, !s_df_prev);
          s_df_prev = v.df_panel_open; }

        ImGui::Render();
        int dw2,dh2; glfwGetFramebufferSize(win,&dw2,&dh2);
        glViewport(0,0,dw2,dh2);
        glClearColor(0.1f,0.1f,0.1f,1); glClear(GL_COLOR_BUFFER_BIT);
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
        glfwSwapBuffers(win);
    }

    } // end if(!join_failed) - 접속 실패 시 운용화면 스킵

    // 재연결 스레드 완료 대기 (central_cli 참조하는 detached 스레드 보호)
    // join_room connect(후보당 3 s) + 룸 확인 2 s + AUTH 대기 10 s 를 넘겨 기다린다.
    for(int w=0; w<400 && reconn_busy.load(); w++)
        std::this_thread::sleep_for(std::chrono::milliseconds(50));

    // 활성 미션 있으면 안전 종료 (HIST/IQ finalize + Central push + sync).
    // worker stop 전에 호출해야 HIST rotate가 처리됨.
    if(v.mission_state == Mission::State::ACTIVE){
        v.mission_end();
        std::this_thread::sleep_for(std::chrono::milliseconds(600));
    }

    v.is_running = false;
    if(v.tm_iq_file_ready){
        v.tm_iq_on.store(false);
        v.tm_iq_close();
    }
    v.mix_stop.store(true); if(v.mix_thr.joinable()) v.mix_thr.join();
    Mission::stop_utc0_worker();
    LongWaterfall::stop_worker();
    LongWaterfallView::close_modal();
    v.net_bcast_stop.store(true);
    v.net_bcast_cv.notify_all();
    if(v.net_bcast_thr.joinable()) v.net_bcast_thr.join();
    central_cli.stop_mux_adapter();
    central_cli.stop_polling();
    if(v.net_cli){
        v.net_cli->disconnect();
        // Save DB 업로드 스레드가 net_cli/v 를 쓰는 중이면 끝날 때까지 (끊긴 뒤엔 send 실패로 곧 끝난다)
        for(int w=0; w<100 && db_save_busy.load(); w++)
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        // region IQ write 스레드: disconnect 가 on_disconnected 로 종료 신호를 보냈다 — v 를 쓰므로 끝날 때까지
        for(int w=0; w<200 && iq_writer_busy.load(); w++)
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        // 재연결 스레드가 아직 net_cli 를 쓰고 있으면 delete 하지 않는다 (곧 프로세스 종료)
        if(reconn_busy.load()) bewe_log_push(0,"[JOIN] reconnect still running at exit - net_cli not freed\n");
        else delete v.net_cli;
        v.net_cli=nullptr;
    }
    if(v.waterfall_texture) glDeleteTextures(1,&v.waterfall_texture);
    v.sa_cleanup();
    v.eid_cleanup();      // eid_thread join 보장

    g_log_viewer = nullptr; // detached thread에서의 use-after-free 방지
    }

    ImGui_ImplOpenGL3_Shutdown(); ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext(); glfwTerminate();
    bewe_log_push(2,"Closed\n");
    fflush(stdout); fflush(stderr);
    // 모든 명시적 cleanup 완료 후 즉시 종료 — 일부 환경에서 main return 뒤
    // 정적 destructor / atexit handler (ALSA, X11, driver 등) 에서 hang 하는
    // 케이스 방지. Ctrl+C 두 번 눌러야 끝나는 증상의 hard-fix.
    _exit(0);
}