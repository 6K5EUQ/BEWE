// ── ELRS HOST 워커: 광대역 IQ ring 탭 → 1초 창 → 레이트 자동감지 → 80채널 필터뱅크
//    (FFTW overlap-save, 멀티스레드) → 버스트 디처프 → CR_LI → CRC → SYNC UID4,5 +
//    블라인드 UID2,3 → MAVLink 텔레메트리 + RC(조종) 언팩. 1초마다 링크별 요약 emit.
//    락된 링크는 de-hop(예측 홉만 복조)으로 가볍게 추적. demod_worker/오디오와 완전 분리.
// 6종 레이트 전부 지원(500/333/250/150/100/50Hz). 암호 없음 — 수신 전용(송신 없음).
#include "fft_viewer.hpp"
#include "elrs_module.hpp"
#include "elrs_dsp.hpp"
#include "module_api.hpp"
#include <fftw3.h>
#include <cmath>
#include <algorithm>
#include <chrono>
#include <thread>
#include <vector>
#include <complex>
#include <unordered_map>
#include <map>
#include <mutex>
#include <atomic>
#include <cstring>

namespace elrs_mod {
using elrs_dsp::cd;

static int64_t now_ms(){
    return (int64_t)std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
}

static constexpr double BW = 812500.0;
static constexpr int    OSAMP = 4;
static constexpr double FS_BB = BW*OSAMP;        // 3.25 MHz baseband (전 레이트 공통)
static constexpr int    OTA_VER = 4;

// 레이트별 복조 파라미터
struct RateCfg { int idx, sf, cr_den, ota, npre, npay, N, NSYM; double iv_ms; };
static RateCfg make_cfg(int i){
    const ElrsRate& R = ELRS_RATES[i];
    RateCfg c; c.idx=i; c.sf=R.sf; c.cr_den=R.cr_den; c.ota=R.ota; c.npre=R.npre; c.iv_ms=R.iv_ms;
    int nnib=R.ota*2; c.npay = 2 + (R.cr_den*nnib + R.sf - 1)/R.sf;
    c.N=1<<R.sf; c.NSYM=c.N*OSAMP; return c;
}

struct Pkt { int ch; double t; std::vector<int> sym; };   // sym.size()=npay

// ── 채널라이저(overlap-save FFT 필터뱅크) 1채널 추출 ─────────────────────────
static void channelize(const fftwf_complex* spec, long nblk, long L, long M, long H, long Hm,
                       double off, double sr, long ny, long nbb, double r,
                       const float* mask, fftwf_plan pi, fftwf_complex* tb,
                       fftwf_complex* y, cd* bb){
    long k0=lround(off*L/sr);
    for(long j=0;j<nblk;j++){
        const fftwf_complex* sp=spec+j*L;
        for(long m=0;m<M;m++){ long mm=m<M/2?m:m-M, kk=((k0+mm)%L+L)%L;
            tb[m][0]=sp[kk][0]*mask[m]; tb[m][1]=sp[kk][1]*mask[m]; }
        fftwf_execute_dft(pi,tb,tb);
        double ph=-2*M_PI*(double)k0*(double)(j*H-L/4)/L; float cr=cos(ph), ci=sin(ph);
        for(long n=0;n<Hm;n++){ float a=tb[M/4+n][0],b=tb[M/4+n][1];
            y[j*Hm+n][0]=a*cr-b*ci; y[j*Hm+n][1]=a*ci+b*cr; }
    }
    for(long j=0;j<nbb;j++){ double sp=j*r/FS_BB; long i0=(long)sp; double fr=sp-i0;
        if(i0+1>=ny) bb[j]=cd(0,0);
        else bb[j]=cd(y[i0][0]*(1-fr)+y[i0+1][0]*fr, y[i0][1]*(1-fr)+y[i0+1][1]*fr); }
}

// 한 채널 baseband 심볼 블록 에너지 (디텍터 grid 와 동일)
static void block_energy(const cd* bb, long nbb, int NSYM, double* pw){
    long nb=nbb/NSYM;
    for(long b=0;b<nb;b++){ double e=0; for(int k=0;k<NSYM;k++) e+=std::norm(bb[b*NSYM+k]); pw[b]=e; }
}

// ── 1채널 baseband 버스트 디처프 (SF 가변, win 누출게이트) ───────────────────
static void demod_channel(const cd* bb, long nbb, int ch, double t0,
                          const elrs_dsp::Chirp& chp, const RateCfg& R,
                          const double* win, const double* pw_pre, std::vector<Pkt>& out){
    const int NSYM=chp.NSYM, N=chp.N, NPAY=R.npay, NPRE=R.npre;
    const int    SFD_K0=4, SFD_K1=26;              // SFD/다운처프 심볼 탐색 범위 [4,26)
    const double SNR_MIN=6.0;                      // 심볼 dechirp SNR 게이트
    const double CFO_MAX=12.5e3, CFO_STEP=2.5e3;   // CFO 스윕 ±12.5kHz, 2.5kHz 간격
    const double PAYLOAD_OFF=2.25;                 // SFD 끝→payload 시작 심볼 오프셋
    const double LEAK_GATE=0.5;                    // 채널간 최대 에너지 대비 블록 누출 게이트
    const double THR_MULT=3.0;                     // 노이즈플로어(10%ile) 대비 버스트 임계
    long nsym_blk=nbb/NSYM;
    if(nsym_blk<NPRE+NPAY+10) return;
    // 블록 에너지는 passA 가 이미 계산(pw_pre) — 재계산 않고 그대로 쓴다. tmp=임계용 복사본.
    const double* pw=pw_pre;
    static thread_local std::vector<double> tmp; if((long)tmp.size()<nsym_blk) tmp.resize(nsym_blk);
    double pmax=0; for(long b=0;b<nsym_blk;b++){ double e=pw[b]; tmp[b]=e; if(e>pmax)pmax=e; }
    std::nth_element(tmp.begin(),tmp.begin()+nsym_blk/10,tmp.begin()+nsym_blk);
    double thr=tmp[nsym_blk/10]*THR_MULT; if(thr<pmax*1e-6) thr=pmax*1e-6;
    const long WLEN=NSYM*(NPRE+NPAY+24);
    static thread_local std::vector<cd> dw; if((long)dw.size()<WLEN) dw.resize(WLEN);
    auto derot=[&](const cd* src,long n,double df){ cd ph(1,0), w=std::exp(cd(0,-2*M_PI*df/FS_BB));
        for(long j=0;j<n;j++){ dw[j]=src[j]*ph; ph*=w; if((j&1023)==1023) ph/=std::abs(ph); } };
    auto pre_q=[&](long st,int& bin)->double{ double q=0; int b0=-1;
        for(int k=0;k<8;k++){ double sn; int bk=chp.dechirp(&dw[st+k*NSYM],chp.up.data(),&sn);
            if(k==0)b0=bk; else if(bk!=b0) return 0; q+=sn; } bin=b0; return q; };
    long maxblk=nsym_blk-(NPRE+NPAY+10);
    for(long b=0;b<maxblk; ){
        if(pw[b]<thr){ b++; continue; }
        if(win && pw[b]<win[b]*LEAK_GATE){ b++; continue; }
        long base=b*NSYM-2*NSYM; if(base<0) base=0;
        long wlen=WLEN; if(base+wlen>nbb) wlen=nbb-base;
        { int bk[4],cnt=0; double sn;
          for(int k=0;k<4;k++){ bk[k]=chp.dechirp(&bb[b*NSYM+k*NSYM],chp.up.data(),&sn); if(sn<SNR_MIN) bk[k]=-1-k; }
          for(int k=0;k<4;k++){ int cc=0; for(int m=0;m<4;m++) cc+=bk[m]==bk[k]; if(cc>cnt) cnt=cc; }
          if(cnt<3){ b++; continue; } }
        long st0=b*NSYM-base; double bestq=0,bestdf=0; long found=-1; int bup=0;
        derot(bb+base,wlen,0);
        { double seedbest=0; long seedst=st0;
          for(long st=st0; st<st0+NSYM && st+NSYM<wlen; st++){ double sn; chp.dechirp(&dw[st],chp.up.data(),&sn);
              if(sn>seedbest){ seedbest=sn; seedst=st; } }
          int b0=0; double q=pre_q(seedst,b0);
          if(q>0){ bestq=q; found=seedst; bup=b0; }
          else for(long st=st0; st<st0+NSYM && st+NSYM*8<wlen; st++){ int bq=0; double qq=pre_q(st,bq);
              if(qq>bestq){ bestq=qq; found=st; bup=bq; } } }
        if(found<0){ b++; continue; }
        { long st1=found;
          for(double df=-CFO_MAX; df<=CFO_MAX; df+=CFO_STEP){ derot(bb+base,wlen,df);
            for(long st=st1-2; st<=st1+2 && st+NSYM*8<wlen; st++){ if(st<0) continue; int b0=0; double q=pre_q(st,b0);
                if(q>bestq){ bestq=q; bestdf=df; found=st; bup=b0; } } } }
        derot(bb+base,wlen,bestdf);
        int bdn=-1; double sbest=0;
        for(int k=SFD_K0;k<SFD_K1;k++){ long p0=found+(long)k*NSYM; if(p0+2*NSYM>wlen) break;
            double s1,s2; int d1=chp.dechirp(&dw[p0],chp.dn.data(),&s1), d2=chp.dechirp(&dw[p0+NSYM],chp.dn.data(),&s2);
            if(d1==d2 && std::min(s1,s2)>sbest){ sbest=std::min(s1,s2); bdn=d1; } }
        if(bdn<0||sbest<SNR_MIN){ b++; continue; }
        double d=(double)(((bup-bdn)%N+N)%N), tau=0; long grid=0; int kd=-1; sbest=0;
        for(int cI=0;cI<2;cI++){ double tc=d/2-cI*N/2.0; long gc=found-lround(tc*OSAMP); while(gc<0) gc+=NSYM;
            for(int k=SFD_K0;k<SFD_K1;k++){ long p0=gc+(long)k*NSYM; if(p0+2*NSYM>wlen) break;
                double s1,s2; chp.dechirp(&dw[p0],chp.dn.data(),&s1); chp.dechirp(&dw[p0+NSYM],chp.dn.data(),&s2);
                if(std::min(s1,s2)>sbest){ sbest=std::min(s1,s2); kd=k; grid=gc; tau=tc; } } }
        double nu=fmod(bup-tau+1.5*N,N)-N/2.0, nfr=nu-floor(nu);
        if(nfr!=0){ bestdf+=nfr*BW/N; nu-=nfr; derot(bb+base,wlen,bestdf); }
        static thread_local std::vector<int> hist; if((int)hist.size()<N) hist.resize(N);
        std::fill(hist.begin(), hist.begin()+N, 0);
        for(int k=0;k<kd-4;k++){ double sn; int bk=chp.dechirp(&dw[grid+k*NSYM],chp.up.data(),&sn); if(sn>SNR_MIN) hist[bk]++; }
        int prebin=0; for(int k=1;k<N;k++) if(hist[k]>hist[prebin]) prebin=k;
        long ds=grid+(long)((kd+PAYLOAD_OFF)*NSYM);
        if(kd<0||ds+NSYM*NPAY>wlen){ b++; continue; }
        Pkt p; p.ch=ch; p.t=t0+(double)(base+grid)/FS_BB; p.sym.resize(NPAY);
        for(int s=0;s<NPAY;s++){ int bn=chp.dechirp(&dw[ds+s*NSYM],chp.up.data(),nullptr);
            p.sym[s]=((bn-prebin)%N+N)%N; }
        out.push_back(std::move(p));
        b=(base+ds+(long)(NPAY*NSYM))/NSYM+1;
    }
}

// 같은 버스트가 여러 채널에 뜬 중복 제거 (200µs 내, CFO·prebin 우월 유지)
static void dedup(std::vector<Pkt>& v){
    std::sort(v.begin(),v.end(),[](const Pkt&a,const Pkt&b){ return a.t<b.t; });
    std::vector<char> drop(v.size(),0);
    for(size_t i=0;i<v.size();i++) for(size_t j=i+1;j<v.size() && v[j].t-v[i].t<200e-6;j++){
        if(drop[i]||drop[j]) continue; drop[j]=1; }   // 뒤엣것 버림 (시각 동일 버스트)
    std::vector<Pkt> keep;
    for(size_t i=0;i<v.size();i++) if(!drop[i]) keep.push_back(std::move(v[i]));
    v.swap(keep);
}

// ── 블라인드 FHSS 트래커 (blind_fhss 포팅) ──────────────────────────────────
struct BlindTracker {
    struct Link { int u2,u3,u4,u5; double q; int seq_off; int seq[elrs_dsp::SEQ_LEN]; };
    std::mutex mx;                                        // sync_votes/links/hops/busy 보호
    std::map<std::pair<int,int>,int> sync_votes;
    std::map<std::pair<int,int>,Link> links;
    std::vector<std::pair<double,int>> hops;              // 롤링 (ms,ch) — 블라인드 복구 입력
    std::atomic<bool> busy{false};                        // 비동기 복구 진행 중
    ~BlindTracker(){ while(busy.load()) std::this_thread::sleep_for(std::chrono::milliseconds(5)); }

    // (u4,u5) 고정, 2^16 (u2,u3) brute → 최적 시드 + 시퀀스 오프셋(seq_off). 멤버 비접근(스레드 안전).
    static double recover(const std::vector<std::pair<double,int>>& pk,int u4,int u5,double hop_s,
                          int& ru2,int& ru3,int& rseqoff){
        int npk=(int)pk.size(); if(!npk) return 0;
        int bestsc=-1, bestseed=0, bestoff=0, pos[80][3], pc[80], seq[elrs_dsp::SEQ_LEN];
        static thread_local int hist[elrs_dsp::SEQ_LEN];
        for(int seed16=0; seed16<65536; seed16++){
            int u2=seed16>>8, u3=seed16&0xFF;
            elrs_dsp::build_sequence(elrs_dsp::uid_to_seed(u2,u3,u4,u5),seq);
            for(int c=0;c<80;c++) pc[c]=0;
            for(int i=0;i<elrs_dsp::SEQ_LEN;i++){ int c=seq[i]; if(c>=0&&c<80&&pc[c]<3) pos[c][pc[c]++]=i; }
            memset(hist,0,sizeof(hist)); int m=0, mdd=0;
            for(auto& p : pk){ int ch=p.second; if(ch<0||ch>=80) continue;
                long k=(long)floor(p.first/1000.0/hop_s);
                for(int q=0;q<pc[ch];q++){ long dd=(((long)pos[ch][q]-k)%elrs_dsp::SEQ_LEN+elrs_dsp::SEQ_LEN)%elrs_dsp::SEQ_LEN;
                    if(++hist[dd]>m){ m=hist[dd]; mdd=(int)dd; } } }
            if(m>bestsc){ bestsc=m; bestseed=seed16; bestoff=mdd; }
        }
        ru2=bestseed>>8; ru3=bestseed&0xFF; rseqoff=bestoff; return npk?(double)bestsc/npk:0.0;
    }
    void add_sync(int u4,int u5){ std::lock_guard<std::mutex> lk(mx); sync_votes[{u4,u5}]++; }
    // 이 창의 crc-ok 홉을 롤링 버퍼에 누적 + 최근 KEEP_MS 밖 prune (작은 창 여러 개로 150개 모으기).
    void add_hops(const std::vector<std::pair<double,int>>& pk){
        if(pk.empty()) return;
        std::lock_guard<std::mutex> lk(mx);
        double newest=0; for(auto& h:hops) if(h.first>newest) newest=h.first;
        for(auto& p:pk){ hops.push_back(p); if(p.first>newest) newest=p.first; }
        const double KEEP_MS=3000.0;
        hops.erase(std::remove_if(hops.begin(),hops.end(),
            [&](const std::pair<double,int>& h){ return newest-h.first>KEEP_MS; }), hops.end());
    }
    std::vector<Link> snapshot(){ std::lock_guard<std::mutex> lk(mx); std::vector<Link> v;
        for(auto& kv:links) v.push_back(kv.second); return v; }
    // 아직 락 안 된 SYNC 후보가 있고 홉이 충분하면 백그라운드 스레드로 2^16 복구 (워커 비차단).
    void maybe_recover(double hop_s){
        if(busy.load()) return;
        std::vector<std::pair<int,int>> todo; std::vector<std::pair<double,int>> pk;
        { std::lock_guard<std::mutex> lk(mx);
          if((int)hops.size()<150) return;
          for(auto& sv:sync_votes) if(!links.count(sv.first)) todo.push_back(sv.first);
          if(todo.empty()) return; pk=hops; }
        busy.store(true);
        std::thread([this,todo,pk,hop_s](){
            for(auto& key:todo){ int u2,u3,off; double q=recover(pk,key.first,key.second,hop_s,u2,u3,off);
                if(q>=0.70){ Link L; L.u2=u2;L.u3=u3;L.u4=key.first;L.u5=key.second;L.q=q;L.seq_off=off;
                    elrs_dsp::build_sequence(elrs_dsp::uid_to_seed(u2,u3,key.first,key.second),L.seq);
                    std::lock_guard<std::mutex> lk(mx); links[key]=L; } }
            busy.store(false);
        }).detach();
    }
};
// 스냅샷 링크 L 이 시각 t 에 채널 ch 를 쓰는가 (FHSS 예측) — 패킷 귀속·de-hop 예측 공용.
static bool link_uses_channel(const BlindTracker::Link& L, double t, double hop_s, int ch){
    long hop=(long)floor(t/hop_s);
    int c=L.seq[(((hop+L.seq_off)%elrs_dsp::SEQ_LEN)+elrs_dsp::SEQ_LEN)%elrs_dsp::SEQ_LEN];
    return c==ch;
}

// ── MAVLink2 재조립 (텔레메트리) + RC 언팩 (조종) ────────────────────────────
struct MavReasm {
    std::vector<uint8_t> buf; size_t pos=0; ElrsRecord* rec=nullptr;
    void feed(const uint8_t* p, int plen){
        for(int i=1;i<plen-2;i++) buf.push_back(p[i]);
        int n=(int)buf.size();
        while((int)pos+2<=n){
            if(buf[pos]!=0xFD){ pos++; continue; }
            int ln=buf[pos+1]; int end=(int)pos+12+ln; if(end>n) break;
            int base=(int)pos+10; int msgid=buf[pos+7]|(buf[pos+8]<<8)|(buf[pos+9]<<16);
            auto i32=[&](int o){ int32_t x; memcpy(&x,&buf[o],4); return x; };
            auto f32=[&](int o){ float x; memcpy(&x,&buf[o],4); return x; };
            auto i16=[&](int o){ int16_t x; memcpy(&x,&buf[o],2); return x; };
            auto u16=[&](int o){ uint16_t x; memcpy(&x,&buf[o],2); return x; };
            if(msgid==24 && base+16<=n){ double la=i32(base+8)/1e7,lo=i32(base+12)/1e7;
                if(la>=-90&&la<=90&&lo>=-180&&lo<=180){ rec->has_pos=1; rec->lat=la; rec->lon=lo; } }
            else if(msgid==33 && base+20<=n){ double la=i32(base+4)/1e7,lo=i32(base+8)/1e7; float al=i32(base+12)/1000.f;
                if(la>=-90&&la<=90&&lo>=-180&&lo<=180){ rec->has_pos=1; rec->lat=la; rec->lon=lo; rec->alt=al; } }
            else if(msgid==30 && base+16<=n){ float ro=f32(base+4),pi=f32(base+8),ya=f32(base+12);
                if(fabsf(ro)<=3.2f&&fabsf(pi)<=3.2f&&fabsf(ya)<=3.2f){ rec->has_att=1; rec->roll=ro; rec->pitch=pi; rec->yaw=ya; } }
            else if(msgid==1 && base+16<=n){ float vo=u16(base+14)/1000.f,cu=i16(base+16)/100.f;
                if(vo>=0&&vo<=60&&cu>=-300&&cu<=300){ rec->has_bat=1; rec->volt=vo; rec->cur=cu; } }
            pos=end;
        }
        // 소비한 앞부분 제거 — 버퍼 무한 증가 방지. 미완 프레임(pos 이후)만 남긴다.
        if(pos){ buf.erase(buf.begin(), buf.begin()+pos); pos=0; }
        if(buf.size()>512){ buf.erase(buf.begin(), buf.end()-256); }   // 프레임 시작 못 찾는 쓰레기 상한
    }
};
// RC 언팩 (best-effort, 표시용): ELRS HybridSwitch 상행 — payload[1..5] 에 4×10bit 아날로그(AETR).
// 정확한 레이아웃은 펌웨어 모드별로 갈려 근사다. arm 은 AUX1 상위 스위치 추정.
static void rc_unpack(const uint8_t* p, int plen, ElrsRecord& rec){
    if(plen<6) return;
    rec.rc[0]=(uint16_t)((p[1]<<2) | (p[2]>>6));
    rec.rc[1]=(uint16_t)(((p[2]&0x3F)<<4) | (p[3]>>4));
    rec.rc[2]=(uint16_t)(((p[3]&0x0F)<<6) | (p[4]>>2));
    rec.rc[3]=(uint16_t)(((p[4]&0x03)<<8) | p[5]);
    rec.rc_arm = (plen>6) ? ((p[6]>>6)&1) : 0;    // AUX1 상위 bit 추정
    rec.has_rc=1;
}

// 레이트 자동감지: 광대역 창 포락선 10µs 블록 → 버스트 주기 중앙값 → 최근접 레이트 인덱스.
static int detect_rate(const cd* win, long K, double sr, const RateCfg cfg[6]){
    long blk=std::max(1L,(long)(sr*1e-5)), nb=K/blk;
    if(nb<8) return 1;
    std::vector<double> pe(nb);
    for(long i=0;i<nb;i++){ double e=0; for(long k=0;k<blk;k++) e+=std::norm(win[i*blk+k]); pe[i]=e; }
    std::vector<double> sp=pe; std::sort(sp.begin(),sp.end());
    double p10=sp[nb/10], p90=sp[nb*9/10], thr=sqrt((p10>0?p10:1e-12)*(p90>0?p90:1e-12));
    std::vector<long> edges; for(long i=1;i<nb;i++) if(pe[i-1]<=thr && pe[i]>thr) edges.push_back(i);
    if(edges.size()<6) return 1;
    std::vector<double> d; for(size_t i=1;i<edges.size();i++){ double ms=(edges[i]-edges[i-1])*blk/sr*1e3; if(ms>1.0) d.push_back(ms); }
    if(d.size()<4) return 1;
    std::sort(d.begin(),d.end()); double med=d[d.size()/2];
    std::vector<double> near; for(double x:d) if(fabs(x-med)<0.5*med) near.push_back(x);
    double per = near.empty()?med:near[near.size()/2];
    int best=1; double bd=1e9; for(int i=0;i<6;i++){ double e=fabs(per-cfg[i].iv_ms); if(e<bd){ bd=e; best=i; } }
    return best;
}

void worker(FFTViewer& v, int ch_idx){
    Channel& ch = v.channels[ch_idx];
    uint32_t msr = v.header.sample_rate;
    const float inv_scale=1.0f/v.hw.iq_scale;
    double cf = (double)v.live_cf_hz.load(std::memory_order_acquire);
    double sr=(double)msr;
    if(sr < BW){ bewe_log_push(0,"ELRS[%d] SR %u < %.0f — abort\n",ch_idx,msr,BW);
        if(!worker_stop_req(ch_idx)) worker_natural_exit(v, ch_idx); return; }

    // 6종 레이트 chirp + CR_LI 미리 생성
    RateCfg cfg[6]; elrs_dsp::Chirp chp[6]; elrs_dsp::CrLi crli[6];
    for(int i=0;i<6;i++){ cfg[i]=make_cfg(i); chp[i].init(cfg[i].sf,OSAMP); crli[i].build(cfg[i].sf,cfg[i].cr_den,cfg[i].ota); }
    elrs_dsp::Crc16 crc; crc.init(0x3D65);

    // 채널라이저 파라미터 (레이트 무관 — sr 만)
    long L=1; while(L<sr*0.002) L<<=1; if(L<1024) L=1024;
    long M=1; while(M<L && sr*M/L<2.4e6) M<<=1;
    double r=sr*M/L; long H=L/2, Hm=M/2; double half=sr/2-BW/2;
    std::vector<int> chs; std::vector<double> offs;
    auto build_ch=[&](){ chs.clear(); offs.clear();
        for(int c=0;c<elrs_dsp::FC_N;c++){ double off=elrs_dsp::channel_hz(c)-cf;
            if(fabs(off)>half) continue; chs.push_back(c); offs.push_back(off); } };
    build_ch();
    if(chs.empty()){ bewe_log_push(0,"ELRS[%d] no channel in band (cf=%.3f MHz SR=%u)\n",ch_idx,cf/1e6,msr);
        if(!worker_stop_req(ch_idx)) worker_natural_exit(v, ch_idx); return; }
    const double CH_PASS=600e3, CH_STOP=750e3;
    std::vector<float> mask(M);
    for(long m=0;m<M;m++){ long mm=m<M/2?m:m-M; double f=fabs(mm*sr/L);
        double val=f<=CH_PASS?1.0:f>=CH_STOP?0.0:0.5*(1+cos(M_PI*(f-CH_PASS)/(CH_STOP-CH_PASS))); mask[m]=(float)(val/L); }

    double SEG_S=0.25;   // 0.25s 창 (40MSPS 메모리 억제). 블라인드 락은 롤링 홉버퍼로 창 넘어 누적.
    long C=((long)(SEG_S*sr)/H+1)*H, P=H, Q=((long)(0.005*sr)/H+1)*H;
    long K=P+C+Q, nblk=K/H, ny=nblk*Hm, nbb=(long)(ny*FS_BB/r);

    // 포워드 FFT plan + per-thread scratch (역FFT 버퍼 + 포워드 입력)
    int NT=(int)std::thread::hardware_concurrency(); if(NT<1)NT=1; if(NT>8)NT=8;
    fftwf_complex* xin=fftwf_alloc_complex(L);
    fftwf_complex* spec=fftwf_alloc_complex((size_t)L*nblk);
    fftwf_plan pf=fftwf_plan_dft_1d(L,xin,spec,FFTW_FORWARD,FFTW_ESTIMATE);
    fftwf_complex* tb0=fftwf_alloc_complex(M);
    fftwf_plan pi=fftwf_plan_dft_1d(M,tb0,tb0,FFTW_BACKWARD,FFTW_ESTIMATE);
    fftwf_free(tb0);
    std::vector<fftwf_complex*> tbs(NT), ys(NT), xins(NT); std::vector<std::vector<cd>> bbs(NT);
    for(int t=0;t<NT;t++){ tbs[t]=fftwf_alloc_complex(M); ys[t]=fftwf_alloc_complex(ny);
        xins[t]=fftwf_alloc_complex(L); bbs[t].assign(nbb,cd(0,0)); }
    // pass A 채널 baseband 풀 — passB 가 재채널라이즈 없이 재사용 (채널라이징 절반). 메모리 상한 POOL개.
    const int POOL=std::min<int>(24, elrs_dsp::FC_N);
    std::vector<std::vector<cd>> pool(POOL); for(auto& p:pool) p.assign(nbb,cd(0,0));

    BlindTracker tracker;
    std::unordered_map<int,MavReasm> mav;

    bewe_log_push(0,"ELRS[%d] start: cf=%.3f MHz SR=%u L=%ld M=%ld r=%.0f %zu ch NT=%d (6 rates)\n",
        ch_idx, cf/1e6, msr, L, M, r, chs.size(), NT);

    const long WIN=K+H;                 // FFT 가 win[j*H+k], j<nblk,k<L → 최대 (nblk-1)*H+L-1 = K+H-1
    std::vector<cd> win(WIN); size_t fill=0;
    const size_t MAX_LAG=ring_max_lag(msr, v.hw.burst_samples);
    std::atomic<size_t>& my_rp=worker_rp(ch_idx); my_rp.store(v.ring_wp.load());
    uint64_t sample_ctr=0;
    bool hold_prev=false;
    int wincnt=0;                       // 워커 지역 (static 금지 — 채널마다 워커가 공유되면 레이스)

    while(!worker_stop_req(ch_idx) && !v.sdr_stream_error.load() && ch.filter_active){
        bool hold=ch.dem_paused.load(std::memory_order_relaxed);
        if(hold!=hold_prev){ bewe_mod_host_ch_hold(ch_idx,hold); if(hold){ fill=0; } hold_prev=hold; }
        if(hold){ my_rp.store(v.ring_wp.load(std::memory_order_acquire),std::memory_order_release);
            std::this_thread::sleep_for(std::chrono::milliseconds(50)); continue; }
        { uint64_t cur=v.live_cf_hz.load(std::memory_order_acquire);
          if((double)cur!=cf){ cf=(double)cur; fill=0; build_ch(); } }
        size_t wp=v.ring_wp.load(std::memory_order_acquire), rp=my_rp.load(std::memory_order_relaxed);
        size_t lag=(wp-rp)&IQ_RING_MASK;
        if(lag>MAX_LAG){ size_t keep=ring_keep_after_lag(msr, v.hw.burst_samples);
            rp=(wp-keep)&IQ_RING_MASK; my_rp.store(rp,std::memory_order_release); fill=0; sample_ctr+=keep; lag=(wp-rp)&IQ_RING_MASK; }
        if(lag==0){ std::this_thread::sleep_for(std::chrono::milliseconds(5)); continue; }
        size_t avail=std::min<size_t>(lag,(size_t)WIN-fill);
        for(size_t s=0;s<avail;s++){ size_t pos=(rp+s)&IQ_RING_MASK;
            win[fill+s]=cd(v.ring[pos*2]*inv_scale, v.ring[pos*2+1]*inv_scale); }
        fill+=avail; my_rp.store((rp+avail)&IQ_RING_MASK,std::memory_order_release); sample_ctr+=avail;
        if(fill<(size_t)WIN) continue;
        wincnt++;

        double t0=(double)(sample_ctr-WIN+P)/sr;

        int rate=detect_rate(win.data(), K, sr, cfg);
        const RateCfg& R=cfg[rate]; const elrs_dsp::Chirp& CH=chp[rate]; const elrs_dsp::CrLi& CR=crli[rate];
        double hop_s = 4.0*(R.iv_ms/1000.0);   // 홉 dwell = 4 슬롯

        // 락된 링크 스냅샷 (창 1회; 이후 디코드는 락 없이 이 스냅샷만 참조 — 비동기 복구와 분리)
        std::vector<BlindTracker::Link> snap = tracker.snapshot();

        // ── 스캔 대상 채널 선택: 락 전/5창마다=전대역 탐색, 그 외=de-hop(예측 홉만, 경량) ──
        // 예측 채널 = seq[(hop + seq_off) % SEQ]. seq_off 는 블라인드 복구가 정렬해 Link 에 저장.
        std::vector<size_t> scanci;
        bool dehop = !snap.empty() && (wincnt%5!=0);
        if(dehop){
            std::vector<char> want(elrs_dsp::FC_N,0);
            for(const auto& L : snap)
                for(double t=t0; t<t0+SEG_S+hop_s; t+=hop_s){ long hop=(long)floor(t/hop_s);
                    int c=L.seq[(((hop+L.seq_off)%elrs_dsp::SEQ_LEN)+elrs_dsp::SEQ_LEN)%elrs_dsp::SEQ_LEN];
                    if(c>=0&&c<elrs_dsp::FC_N) want[c]=1; }
            for(size_t ci=0;ci<chs.size();ci++) if(want[chs[ci]]) scanci.push_back(ci);
        }
        if(scanci.empty()){ dehop=false; for(size_t ci=0;ci<chs.size();ci++) scanci.push_back(ci); }

        // ── 포워드 FFT (블록 단위 멀티스레드; per-thread xin, plan 은 distinct 배열에 thread-safe) ──
        { std::vector<std::thread> th; long per=(nblk+NT-1)/NT;
          auto fwd=[&](int t){ for(long j=t*per; j<std::min((long)nblk,(long)(t+1)*per); j++){
              fftwf_complex* xi=xins[t];
              for(long k=0;k<L;k++){ xi[k][0]=(float)win[j*H+k].real(); xi[k][1]=(float)win[j*H+k].imag(); }
              fftwf_execute_dft(pf,xi,spec+j*L); } };
          for(int t=0;t<NT;t++){ if((long)t*per>=nblk) break; th.emplace_back(fwd,t); }
          for(auto& x:th) x.join(); }
        // ── pass A: 채널별 블록 에너지 → 블록별 최대(win) [누출 게이트용]. baseband 는 POOL 에 보존 ──
        long nsym_blk=nbb/CH.NSYM; size_t NSC=scanci.size();
        std::vector<double> Emat(NSC*nsym_blk), winmax(nsym_blk,0);
        auto passA=[&](int t,size_t i0,size_t i1){ for(size_t i=i0;i<i1;i++){ size_t ci=scanci[i];
            cd* bb = (i<(size_t)POOL)? pool[i].data() : bbs[t].data();
            channelize(spec,nblk,L,M,H,Hm,offs[ci],sr,ny,nbb,r,mask.data(),pi,tbs[t],ys[t],bb);
            block_energy(bb,nbb,CH.NSYM,&Emat[i*nsym_blk]); } };
        { std::vector<std::thread> th; size_t per=(NSC+NT-1)/NT;
          for(int t=0;t<NT;t++){ size_t i0=t*per,i1=std::min(NSC,i0+per); if(i0>=i1) break; th.emplace_back(passA,t,i0,i1); }
          for(auto& x:th) x.join(); }
        for(long b=0;b<nsym_blk;b++){ double mx=0; for(size_t i=0;i<NSC;i++){ double e=Emat[i*nsym_blk+b]; if(e>mx)mx=e; } winmax[b]=mx; }
        // ── pass B: 디처프 → 패킷. POOL 에 있는 채널은 passA baseband 재사용(재채널라이즈 생략) ──
        std::vector<std::vector<Pkt>> perT(NT);
        auto passB=[&](int t,size_t i0,size_t i1){ for(size_t i=i0;i<i1;i++){ size_t ci=scanci[i];
            cd* bb;
            if(i<(size_t)POOL) bb=pool[i].data();
            else { bb=bbs[t].data(); channelize(spec,nblk,L,M,H,Hm,offs[ci],sr,ny,nbb,r,mask.data(),pi,tbs[t],ys[t],bb); }
            demod_channel(bb,nbb,chs[ci],t0,CH,R,winmax.data(),&Emat[i*nsym_blk],perT[t]); } };
        { std::vector<std::thread> th; size_t per=(NSC+NT-1)/NT;
          for(int t=0;t<NT;t++){ size_t i0=t*per,i1=std::min(NSC,i0+per); if(i0>=i1) break; th.emplace_back(passB,t,i0,i1); }
          for(auto& x:th) x.join(); }
        std::vector<Pkt> pkts; for(auto& pv:perT) for(auto& p:pv) pkts.push_back(std::move(p));
        dedup(pkts);

        // 창 overlap: 코어 C 만큼 전진 → 마지막 (WIN-C)=P+Q+H 샘플을 앞으로 당긴다 (연속성·t0 정합)
        size_t carry=(size_t)(WIN-C);
        if(fill>=carry){ std::memmove(win.data(), win.data()+(fill-carry), carry*sizeof(cd)); fill=carry; }
        else fill=0;

        // ── 링크별 집계 (UID4,5 키). SYNC 로 UID4,5, 블라인드로 UID2,3, DATA→MAVLink, RC→조종 ──
        auto aggregate_links=[&](){
        std::map<uint32_t,ElrsRecord> recs;   // (u4<<8|u5) → record
        std::vector<std::pair<double,int>> hopobs;
        std::map<uint32_t,std::map<int,int>> hopch;   // link → 고유 홉 채널
        std::vector<uint8_t> O(R.npay*R.sf); uint8_t payload[16];
        auto link_rec=[&](int u4,int u5)->ElrsRecord&{ uint32_t k=((uint32_t)u4<<8)|u5;
            auto it=recs.find(k); if(it!=recs.end()) return it->second;
            ElrsRecord m{}; m.ch=ch_idx; m.freq=(ch.s+ch.e)/2.0f; m.rate_idx=(uint8_t)rate; m.uid4=u4; m.uid5=u5;
            recs[k]=m; return recs[k]; };
        for(auto& p : pkts){
            for(int s=0;s<R.npay;s++){ int g=elrs_dsp::gray_decode((p.sym[s]+CH.N-1)%CH.N);
                for(int k=0;k<R.sf;k++) O[s*R.sf+k]=(g>>k)&1; }
            if(!CR.decode(O.data(),payload)) continue;
            int rx=payload[R.ota-2]|(payload[R.ota-1]<<8), typ=payload[0]&3;
            bool crc_ok=false; int u4=0,u5=0;
            if(typ==2){ int isync=((payload[5]<<8)|payload[6])^(OTA_VER<<8);
                if(crc.calc(payload,R.ota-2,(uint16_t)isync)==rx){ crc_ok=true; u4=payload[5]; u5=payload[6]; } }
            else {
                // 비-SYNC 는 UID 가 payload 에 없다 → 소속 드론을 FHSS 로 귀속한다 (여러 대 지원).
                // 1순위: 이 (홉,채널)을 예측하는 락 링크. 없으면 각 링크 UID 로 nonce brute 해 유일히트.
                auto try_uid=[&](int cu4,int cu5)->bool{ int INIT=((cu4<<8)|cu5)^(OTA_VER<<8),hits=0;
                    for(int n=0;n<256;n++) if(crc.calc(payload,R.ota-2,(uint16_t)(INIT^n))==rx) hits++; return hits==1; };
                for(const auto& L : snap) if(link_uses_channel(L,p.t,hop_s,p.ch) && try_uid(L.u4,L.u5)){ crc_ok=true; u4=L.u4; u5=L.u5; break; }
                if(!crc_ok) for(const auto& L : snap) if(try_uid(L.u4,L.u5)){ crc_ok=true; u4=L.u4; u5=L.u5; break; }
            }
            if(!u4 && !u5) continue;
            ElrsRecord& rc=link_rec(u4,u5); rc.crc_n++;
            if(crc_ok){ rc.crc_ok++; uint32_t lk=((uint32_t)u4<<8)|u5;
                hopobs.push_back({p.t*1000.0,p.ch}); hopch[lk][p.ch]=1;
                if(typ==2) tracker.add_sync(u4,u5);
                else if(typ==1){ MavReasm& mr=mav[lk]; mr.rec=&rc; mr.feed(payload,R.ota); }
                else if(typ==0){ rc.rc_cnt++; rc_unpack(payload,R.ota,rc); }
            }
        }
        tracker.add_hops(hopobs);            // 롤링 누적 (창 넘어 150개 모으기)
        tracker.maybe_recover(hop_s);        // 비동기 2^16 복구 (워커 비차단)
        // 링크별 레코드 마무리 + 락 정보 주입(스냅샷) + emit
        for(auto& kv : recs){ ElrsRecord& rc=kv.second;
            uint32_t lk=kv.first; rc.nhop=(uint16_t)hopch[lk].size(); rc.npkt=rc.crc_n;
            int u4=(lk>>8)&0xFF,u5=lk&0xFF;
            for(const auto& L : snap) if(L.u4==u4 && L.u5==u5){ rc.locked=1; rc.uid2=L.u2; rc.uid3=L.u3; rc.lock_q=(uint16_t)(L.q*1000); break; }
            host_emit(v, rc);
        }
        };   // aggregate_links
        aggregate_links();
    }
    fftwf_destroy_plan(pf); fftwf_destroy_plan(pi); fftwf_free(xin); fftwf_free(spec);
    for(int t=0;t<NT;t++){ fftwf_free(tbs[t]); fftwf_free(ys[t]); fftwf_free(xins[t]); }
    if(!worker_stop_req(ch_idx)) worker_natural_exit(v, ch_idx);
    bewe_log_push(0,"ELRS[%d] stop\n",ch_idx);
}

} // namespace elrs_mod
