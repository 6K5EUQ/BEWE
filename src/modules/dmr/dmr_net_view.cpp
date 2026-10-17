// ── DMR 모듈 GUI: 통화 네트워크 그래프 (무전기 src - TG dst, force-directed) ──
// 노드 크기 = 총 통화시간, 엣지 굵기 = 통화 수. 드래그(노드) / 휠 줌 / 빈 곳 드래그 이동,
// 노드 클릭 = 연결 강조, 빈 곳 더블클릭 = 화면 맞춤 복귀.
#include "dmr_module.hpp"
#include <imgui.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>
#include <unordered_map>
#include <algorithm>

namespace dmr_mod {

namespace {
const ImVec4 C_TG  (0.43f,0.75f,1.00f,1.f);
const ImVec4 C_PRIV(0.85f,0.75f,0.95f,1.f);
const ImVec4 C_ENC (0.95f,0.55f,0.30f,1.f);
constexpr float SIM_W=1100.f, SIM_H=700.f;   // 시뮬레이션 기준 면적 (반발 거리 k 산출)

struct Node {
    uint32_t id=0; bool tg=false, priv=false, enc=false;
    int64_t talk=0; int calls=0;
    float x=0, y=0, dx=0, dy=0, r=6, lw=40;
    ImVec4 col;
};
struct Edge { int a=0, b=0, calls=0; };

ImVec4 radio_col(uint32_t src){   // dmr_view src_col 과 같은 해시 (채도만 진하게)
    float h=(float)((src*2654435761u)>>8)/16777216.f, r,g,b;
    ImGui::ColorConvertHSVtoRGB(h,0.55f,0.95f,r,g,b);
    return ImVec4(r,g,b,1.f);
}
uint64_t nkey(bool tg, uint32_t id){ return ((uint64_t)tg<<32)|id; }
ImU32 u32(const ImVec4& c, float a){ return ImGui::GetColorU32(ImVec4(c.x,c.y,c.z,c.w*a)); }

struct Graph {
    std::vector<Node> n; std::vector<Edge> e;
    uint64_t gen=~0ull;
    float temp=0;
    // 뷰: world -> 회전(ang) -> scale -> +off
    bool  autofit=true; float ang=0, scale=1; ImVec2 off{0,0};
    int   drag=-1, pick=-1; bool pan=false;
};
Graph G;

void rebuild(const std::vector<NetCall>& calls){
    std::unordered_map<uint64_t,ImVec2> old;
    for(auto& o : G.n) old[nkey(o.tg,o.id)]=ImVec2(o.x,o.y);
    uint32_t pick_id = G.pick>=0 ? G.n[G.pick].id : 0; bool pick_tg = G.pick>=0 && G.n[G.pick].tg;
    std::vector<Node> n; std::vector<Edge> e;
    std::unordered_map<uint64_t,int> ni, ei;
    auto get=[&](bool tg, uint32_t id)->int{
        uint64_t k=nkey(tg,id); auto it=ni.find(k); if(it!=ni.end()) return it->second;
        Node x; x.id=id; x.tg=tg; ni[k]=(int)n.size(); n.push_back(x); return (int)n.size()-1;
    };
    for(const NetCall& c : calls){
        int a=get(false,c.src), b=get(true,c.tg);
        n[b].priv |= c.priv;
        for(int i : {a,b}){ n[i].talk+=c.talk_ms; n[i].calls++; n[i].enc|=c.enc; }
        uint64_t k=((uint64_t)a<<32)|(uint32_t)b;
        auto it=ei.find(k);
        if(it==ei.end()){ ei[k]=(int)e.size(); e.push_back({a,b,1}); } else e[it->second].calls++;
    }
    int64_t maxt=1; for(auto& x : n) maxt=std::max(maxt,x.talk);
    bool fresh=false;
    for(auto& x : n){
        float s=sqrtf((float)x.talk/(float)maxt);
        x.r  = x.tg ? 10.f+16.f*s : 5.f+11.f*s;
        char b[16]; snprintf(b,sizeof(b),"%u",x.id); x.lw=ImGui::CalcTextSize(b).x+8.f;
        x.col = x.tg ? (x.priv?C_PRIV:C_TG) : radio_col(x.id);
        auto it=old.find(nkey(x.tg,x.id));
        if(it!=old.end()){ x.x=it->second.x; x.y=it->second.y; }
        else { fresh=true;
               // 새 노드: 이미 자리잡은 이웃 근처, 없으면 무작위
               uint32_t h=x.id*2654435761u+(x.tg?7u:0u);
               x.x=(float)((h>>4)%800)-400.f; x.y=(float)((h>>16)%500)-250.f; }
    }
    for(auto& ed : e){   // 새 노드를 기존 이웃 옆에
        for(int s=0;s<2;s++){
            Node& me=n[s?ed.b:ed.a]; const Node& ot=n[s?ed.a:ed.b];
            if(old.count(nkey(me.tg,me.id)) || !old.count(nkey(ot.tg,ot.id))) continue;
            uint32_t h=me.id*2246822519u; float a=(float)(h%628)/100.f;
            me.x=ot.x+cosf(a)*60.f; me.y=ot.y+sinf(a)*60.f;
        }
    }
    G.pick=-1;
    for(int i=0;i<(int)n.size();i++) if(n[i].id==pick_id && n[i].tg==pick_tg && pick_id) G.pick=i;
    G.drag=-1;
    G.temp = old.empty() ? SIM_W/8.f : (fresh ? std::max(G.temp, 40.f) : G.temp);
    G.n.swap(n); G.e.swap(e);
}

// Fruchterman-Reingold + 반경 충돌 + 중심 인력
void step(){
    int N=(int)G.n.size(); if(N==0) return;
    float k=sqrtf(SIM_W*SIM_H/(float)N)*0.9f;
    for(auto& x : G.n){ x.dx=0; x.dy=0; }
    for(int i=0;i<N;i++) for(int j=i+1;j<N;j++){
        Node &a=G.n[i], &b=G.n[j];
        float dx=a.x-b.x, dy=a.y-b.y, d=std::max(sqrtf(dx*dx+dy*dy),0.01f);
        float f=k*k/d;
        float mn=a.r+b.r+(a.lw+b.lw)*0.5f;
        if(d<mn) f+=(mn-d)*2.f;
        a.dx+=dx/d*f; a.dy+=dy/d*f; b.dx-=dx/d*f; b.dy-=dy/d*f;
    }
    for(auto& ed : G.e){
        Node &a=G.n[ed.a], &b=G.n[ed.b];
        float dx=a.x-b.x, dy=a.y-b.y, d=std::max(sqrtf(dx*dx+dy*dy),0.01f);
        float f=d*d/k;
        a.dx-=dx/d*f; a.dy-=dy/d*f; b.dx+=dx/d*f; b.dy+=dy/d*f;
    }
    for(int i=0;i<N;i++){
        Node& x=G.n[i];
        if(i==G.drag) continue;
        x.dx-=x.x*0.01f; x.dy-=x.y*0.01f;
        float d=std::max(sqrtf(x.dx*x.dx+x.dy*x.dy),0.01f), s=std::min(d,G.temp);
        x.x+=x.dx/d*s; x.y+=x.dy/d*s;
    }
    G.temp*=0.985f;
}

// 화면 맞춤: 주축을 가로로 돌리고 영역에 꽉 차게
void fit(float w, float h){
    int N=(int)G.n.size(); if(N==0) return;
    float cx=0, cy=0; for(auto& x : G.n){ cx+=x.x; cy+=x.y; } cx/=N; cy/=N;
    float sxx=0, syy=0, sxy=0;
    for(auto& x : G.n){ float dx=x.x-cx, dy=x.y-cy; sxx+=dx*dx; syy+=dy*dy; sxy+=dx*dy; }
    G.ang = N>1 ? -0.5f*atan2f(2*sxy, sxx-syy) : 0.f;
    float ca=cosf(G.ang), sa=sinf(G.ang);
    float mx=1e9f, Mx=-1e9f, my=1e9f, My=-1e9f;
    for(auto& x : G.n){
        float rx=x.x*ca-x.y*sa, ry=x.x*sa+x.y*ca;
        mx=std::min(mx,rx-x.r-x.lw); Mx=std::max(Mx,rx+x.r+x.lw);
        my=std::min(my,ry-x.r-12);   My=std::max(My,ry+x.r+12);
    }
    const float PAD=24.f;
    G.scale=std::min((w-2*PAD)/std::max(Mx-mx,1.f), (h-2*PAD)/std::max(My-my,1.f));
    if(G.scale>1.6f) G.scale=1.6f;
    G.off=ImVec2(w*0.5f-(mx+Mx)*0.5f*G.scale, h*0.5f-(my+My)*0.5f*G.scale);
}
ImVec2 to_scr(float x, float y, ImVec2 o){
    float ca=cosf(G.ang), sa=sinf(G.ang);
    return ImVec2(o.x+G.off.x+(x*ca-y*sa)*G.scale, o.y+G.off.y+(x*sa+y*ca)*G.scale);
}
void to_world(ImVec2 p, ImVec2 o, float& x, float& y){
    float rx=(p.x-o.x-G.off.x)/G.scale, ry=(p.y-o.y-G.off.y)/G.scale;
    float ca=cosf(G.ang), sa=sinf(G.ang);
    x=rx*ca+ry*sa; y=-rx*sa+ry*ca;
}

float ov(const ImVec4& a, const ImVec4& b){
    float w=std::min(a.z,b.z)-std::max(a.x,b.x), h=std::min(a.w,b.w)-std::max(a.y,b.y);
    return (w>0&&h>0) ? w*h : 0.f;
}
int seg_hits(ImVec2 p, ImVec2 q, const ImVec4& b){
    int c=0;
    for(int s=0;s<=12;s++){ float t=s/12.f, x=p.x+(q.x-p.x)*t, y=p.y+(q.y-p.y)*t;
        if(x>=b.x && x<=b.z && y>=b.y && y<=b.w) c++; }
    return c;
}
} // anonymous

void draw_net(const std::vector<NetCall>& calls, uint64_t gen, float w, float h){
    if(w<50||h<50) return;
    if(gen!=G.gen){ rebuild(calls); G.gen=gen; }
    for(int it=0; it<8 && G.temp>0.5f; it++) step();
    if(G.autofit) fit(w,h);

    ImVec2 o=ImGui::GetCursorScreenPos();
    ImGui::InvisibleButton("##dmr_net", ImVec2(w,h), ImGuiButtonFlags_MouseButtonLeft);
    bool hov=ImGui::IsItemHovered(), act=ImGui::IsItemActive();
    ImDrawList* dl=ImGui::GetWindowDrawList();
    dl->PushClipRect(o, ImVec2(o.x+w,o.y+h), true);
    dl->AddRectFilled(o, ImVec2(o.x+w,o.y+h), IM_COL32(13,14,17,255));

    int N=(int)G.n.size();
    float rs = std::clamp(G.scale, 0.6f, 1.6f);   // 노드 반경 화면 배율
    std::vector<ImVec2> P(N); for(int i=0;i<N;i++) P[i]=to_scr(G.n[i].x,G.n[i].y,o);

    // ── 입력 ──
    ImGuiIO& io=ImGui::GetIO();
    int hit=-1;
    if(hov) for(int i=N-1;i>=0;i--){
        float dx=io.MousePos.x-P[i].x, dy=io.MousePos.y-P[i].y, r=G.n[i].r*rs+3;
        if(dx*dx+dy*dy<=r*r){ hit=i; break; }
    }
    if(ImGui::IsItemClicked(ImGuiMouseButton_Left)){
        if(hit>=0){ G.drag=hit; G.pick = G.pick==hit ? -1 : hit; }
        else { G.pan=true; G.pick=-1; }
    }
    if(hov && hit<0 && ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left)) G.autofit=true;
    if(act && G.drag>=0){
        float x,y; to_world(io.MousePos,o,x,y);
        G.n[G.drag].x=x; G.n[G.drag].y=y; G.temp=std::max(G.temp,8.f);
    }
    if(act && G.pan && (io.MouseDelta.x!=0||io.MouseDelta.y!=0)){
        G.off.x+=io.MouseDelta.x; G.off.y+=io.MouseDelta.y; G.autofit=false;
    }
    if(!act){ G.drag=-1; G.pan=false; }
    if(hov && io.MouseWheel!=0){
        float z=io.MouseWheel>0 ? 1.15f : 1.f/1.15f;
        float ns=std::clamp(G.scale*z, 0.05f, 8.f); z=ns/G.scale;
        ImVec2 m(io.MousePos.x-o.x, io.MousePos.y-o.y);
        G.off.x=m.x-(m.x-G.off.x)*z; G.off.y=m.y-(m.y-G.off.y)*z;
        G.scale=ns; G.autofit=false;
        for(int i=0;i<N;i++) P[i]=to_scr(G.n[i].x,G.n[i].y,o);
        rs=std::clamp(G.scale, 0.6f, 1.6f);
    }

    // 강조: 선택 노드 + 이웃만 진하게
    std::vector<char> lit(N, G.pick<0);
    if(G.pick>=0){ lit[G.pick]=1; for(auto& ed : G.e) if(ed.a==G.pick||ed.b==G.pick){ lit[ed.a]=1; lit[ed.b]=1; } }

    // ── 엣지 (통화 적은 것부터 → 굵은 선이 위) ──
    int maxc=1; for(auto& ed : G.e) maxc=std::max(maxc,ed.calls);
    std::vector<int> eo(G.e.size()); for(size_t i=0;i<eo.size();i++) eo[i]=(int)i;
    std::sort(eo.begin(),eo.end(),[](int a,int b){ return G.e[a].calls<G.e[b].calls; });
    for(int i : eo){
        const Edge& ed=G.e[i];
        float q=powf((float)ed.calls/maxc, 0.6f);
        bool on = G.pick<0 || ed.a==G.pick || ed.b==G.pick;
        float al=(70.f+170.f*q)/255.f * (on?1.f:0.15f);
        dl->AddLine(P[ed.a], P[ed.b], u32(G.n[ed.a].col, al), 1.f+4.f*q);
    }
    // ── 노드: 은은한 빛 + 어두운 원 + 테두리 + 중심점 ──
    for(int i=0;i<N;i++){
        const Node& x=G.n[i]; float r=x.r*rs, f=lit[i]?1.f:0.25f;
        for(int g=3;g>=1;g--) dl->AddCircleFilled(P[i], r+g*2.f, u32(x.col, 0.07f*f));
        ImVec4 dk(x.col.x*0.35f, x.col.y*0.35f, x.col.z*0.35f, 1.f);
        dl->AddCircleFilled(P[i], r, u32(dk, f));
        dl->AddCircle(P[i], r, u32(x.enc?C_ENC:x.col, f), 0, 2.f);
        dl->AddCircleFilled(P[i], r*0.45f, u32(x.col, f));
    }
    // ── 라벨: 12방향 후보 중 노드·라벨·선과 가장 덜 겹치는 자리 ──
    std::vector<ImVec4> nb(N), boxes; boxes.reserve(N);
    for(int i=0;i<N;i++){ float r=G.n[i].r*rs+2; nb[i]=ImVec4(P[i].x-r,P[i].y-r,P[i].x+r,P[i].y+r); }
    std::vector<int> ord(N); for(int i=0;i<N;i++) ord[i]=i;
    std::sort(ord.begin(),ord.end(),[](int a,int b){ return G.n[a].r>G.n[b].r; });
    float th=ImGui::GetTextLineHeight();
    for(int i : ord){
        const Node& x=G.n[i]; float r=x.r*rs;
        char t[16]; snprintf(t,sizeof(t),"%u",x.id);
        ImVec2 ts=ImGui::CalcTextSize(t);
        ImVec4 best; float bs=1e30f;
        for(int a=0;a<360;a+=30){
            float rad=a*3.14159265f/180.f, d=r+6;
            float cx=P[i].x+cosf(rad)*(d+ts.x*0.5f), cy=P[i].y+sinf(rad)*(d+th*0.5f);
            ImVec4 b(cx-ts.x*0.5f-4, cy-th*0.5f-2, cx+ts.x*0.5f+4, cy+th*0.5f+2);
            float s=0;
            for(auto& o2 : boxes) s+=ov(b,o2)*3;
            for(int j=0;j<N;j++) if(j!=i) s+=ov(b,nb[j])*3;
            for(auto& ed : G.e) s+=seg_hits(P[ed.a],P[ed.b],b)*6;
            if(b.x<o.x||b.z>o.x+w||b.y<o.y||b.w>o.y+h) s+=1e6f;
            s+=fabsf(sinf(rad))*4;
            if(s<bs){ bs=s; best=b; }
        }
        boxes.push_back(best);
        float f=lit[i]?1.f:0.3f;
        dl->AddRectFilled(ImVec2(best.x,best.y), ImVec2(best.z,best.w), IM_COL32(20,22,28,(int)(215*f)), 4.f);
        dl->AddRect(ImVec2(best.x,best.y), ImVec2(best.z,best.w), u32(x.col, 0.35f*f), 4.f);
        ImVec4 tc = x.tg ? ImVec4(0.92f,0.93f,0.95f,1.f) : ImVec4(0.80f,0.81f,0.84f,1.f);
        dl->AddText(ImVec2(best.x+4,best.y+2), u32(tc,f), t);
    }
    dl->PopClipRect();
}

} // namespace dmr_mod
