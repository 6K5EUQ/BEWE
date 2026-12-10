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
#include "fftw_lock.hpp"
#include <cmath>
#include <algorithm>
#include <chrono>
#include <thread>
#include <vector>
#include <complex>
#include <unordered_map>
#include <map>
#include <set>
#include <array>
#include <mutex>
#include <atomic>
#include <condition_variable>
#include <deque>
#include <cstring>

namespace elrs_mod {
using elrs_dsp::cd;

static double steady_s(){
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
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

struct Pkt { int ch; double t; double df=0; std::vector<int> sym; };   // sym.size()=npay, df=CFO 스윕 결과(Hz)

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
                          const double* win, const double* pw_pre, std::vector<Pkt>& out,
                          const double* cfo_hint=nullptr){   // 추적: 링크·방향별 CFO 를 알면 그 ±1 스텝만 스윕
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
          const double d0=cfo_hint?*cfo_hint-CFO_STEP:-CFO_MAX, d1=cfo_hint?*cfo_hint+CFO_STEP:CFO_MAX;
          for(double df=d0; df<=d1+1e-6; df+=CFO_STEP){ derot(bb+base,wlen,df);
            for(long st=st1-2; st<=st1+2 && st+NSYM*8<wlen; st++){ if(st<0) continue; int b0=0; double q=pre_q(st,b0);
                if(q>bestq){ bestq=q; bestdf=df; found=st; bup=b0; } } } }
        derot(bb+base,wlen,bestdf);
        const double df_sweep=bestdf;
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
        Pkt p; p.ch=ch; p.t=t0+(double)(base+grid)/FS_BB; p.df=df_sweep; p.sym.resize(NPAY);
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
// 홉 번호는 시각이 아니라 nonce(송신기 슬롯 카운터, 8bit)로 매긴다. 워커는 창 처리 동안 ring 에
// 추월당해 창마다 시각 기준을 벽시계로 다시 잡으므로 시각엔 ms 급 오차가 있다 — 그 시각은 nonce 의
// 256 슬롯 랩을 푸는 데만 쓰고(±128 슬롯=±384ms 까지 허용), 홉 경계는 nonce%HOP_SLOTS 로 정확히 안다.
static constexpr int HOP_SLOTS = 4;                       // FHSShopInterval (2.4G 전 레이트)
static long fdiv(long a, long b){ return a>=0 ? a/b : -((-a+b-1)/b); }
struct BlindTracker {
    // c = 슬롯 오프셋: 절대 슬롯 S ≈ t/slot - c. seq_off 는 이 S 의 홉 번호(S/HOP_SLOTS) 기준.
    struct Link { int u2,u3,u4,u5; double q; int seq_off; double c; int seq[elrs_dsp::SEQ_LEN]; };
    struct Hop { double t; int ch; int n; uint32_t lk; };   // t=버스트 시각(s), n=nonce
    std::mutex mx;                                        // sync_votes/links/hops/busy 보호
    std::map<std::pair<int,int>,int> sync_votes;
    std::map<std::pair<int,int>,int> tlm_denom;           // SYNC newTlmRatio → 하행 슬롯 주기 (nonce%denom==0)
    std::map<std::pair<int,int>,Link> links;
    std::set<std::pair<int,int>> boot;                    // SYNC 없이 역산한 후보 — UID5 MSB 미정(u5 / u5^0x80)
    std::vector<Hop> hops;                                // 롤링 — 블라인드 복구 입력
    std::atomic<bool> busy{false};                        // 비동기 복구 진행 중
    ~BlindTracker(){ while(busy.load()) std::this_thread::sleep_for(std::chrono::milliseconds(5)); }

    static long abs_slot(double t, int n, double c, double slot){ return n + 256L*lround((t/slot-c-n)/256.0); }
    // (u4,u5) 고정, 2^16 (u2,u3) brute → 최적 시드 + 시퀀스 오프셋(seq_off). 멤버 비접근(스레드 안전).
    // flip: UID5 MSB 반대 극성으로 볼 때 nonce 도 0x80 뒤집힌다.
    static double recover(const std::vector<Hop>& pk,int u4,int u5,double slot,bool flip,
                          int& ru2,int& ru3,int& rseqoff,double& rc){
        int npk=(int)pk.size(); if(!npk) return 0;
        double sx=0, sy=0;   // c = (t/slot - n) 의 256 원형 평균
        for(auto& h : pk){ int n=h.n^(flip?0x80:0); double a=2*M_PI*(h.t/slot-n)/256.0; sx+=cos(a); sy+=sin(a); }
        double c=atan2(sy,sx)/(2*M_PI)*256.0;
        std::vector<long> kk(npk);
        for(int i=0;i<npk;i++) kk[i]=fdiv(abs_slot(pk[i].t,pk[i].n^(flip?0x80:0),c,slot),HOP_SLOTS);
        int bestsc=-1, bestseed=0, bestoff=0, pos[80][3], pc[80], seq[elrs_dsp::SEQ_LEN];
        static thread_local int hist[elrs_dsp::SEQ_LEN];
        for(int seed16=0; seed16<65536; seed16++){
            int u2=seed16>>8, u3=seed16&0xFF;
            elrs_dsp::build_sequence(elrs_dsp::uid_to_seed(u2,u3,u4,u5),seq);
            for(int c2=0;c2<80;c2++) pc[c2]=0;
            for(int i=0;i<elrs_dsp::SEQ_LEN;i++){ int ch=seq[i]; if(ch>=0&&ch<80&&pc[ch]<3) pos[ch][pc[ch]++]=i; }
            memset(hist,0,sizeof(hist)); int m=0, mdd=0;
            for(int i=0;i<npk;i++){ int ch=pk[i].ch; if(ch<0||ch>=80) continue; long k=kk[i];
                for(int q=0;q<pc[ch];q++){ long dd=(((long)pos[ch][q]-k)%elrs_dsp::SEQ_LEN+elrs_dsp::SEQ_LEN)%elrs_dsp::SEQ_LEN;
                    if(++hist[dd]>m){ m=hist[dd]; mdd=(int)dd; } } }
            if(m>bestsc){ bestsc=m; bestseed=seed16; bestoff=mdd; }
        }
        ru2=bestseed>>8; ru3=bestseed&0xFF; rseqoff=bestoff; rc=c; return (double)bestsc/npk;
    }
    void add_sync(int u4,int u5,int denom){ std::lock_guard<std::mutex> lk(mx);
        boot.erase({u4,u5}); auto alt=std::make_pair(u4,u5^0x80);
        if(boot.erase(alt)){ sync_votes.erase(alt); tlm_denom.erase(alt); }   // SYNC 가 MSB 를 확정
        sync_votes[{u4,u5}]++; tlm_denom[{u4,u5}]=denom; }
    void add_boot(int u4,int u5){ std::lock_guard<std::mutex> lk(mx);
        if(sync_votes.count({u4,u5})||sync_votes.count({u4,u5^0x80})) return;
        boot.insert({u4,u5}); sync_votes[{u4,u5}]=0; }
    // 하행 비율 미상(부트 후보)일 때 추정치 주입 — SYNC 값이 오면 그쪽이 덮는다.
    void set_denom_if_unknown(int u4,int u5,int d){ std::lock_guard<std::mutex> lk(mx);
        auto it=tlm_denom.find({u4,u5}); if(it==tlm_denom.end()||it->second==0) tlm_denom[{u4,u5}]=d; }
    // SYNC 로 UID4,5 를 본 링크 (락 전 포함) — 비-SYNC CRC 검증엔 UID4,5 만 있으면 된다.
    struct Cand { int u4,u5,denom; bool boot; };
    std::vector<Cand> candidates(){ std::lock_guard<std::mutex> lk(mx); std::vector<Cand> v;
        for(auto& kv:sync_votes){ auto it=tlm_denom.find(kv.first);
            v.push_back({kv.first.first,kv.first.second,it!=tlm_denom.end()?it->second:0,boot.count(kv.first)>0}); } return v; }
    // 이 창의 crc-ok 홉을 롤링 버퍼에 누적 + 최근 KEEP_S 밖 prune (작은 창 여러 개로 150개 모으기).
    // 창 처리 중 추월로 수신이 40% 안팎일 수 있어 넉넉히 6초 — nonce 정렬이라 길어도 안 틀어진다.
    void add_hops(const std::vector<Hop>& pk){
        if(pk.empty()) return;
        std::lock_guard<std::mutex> lk(mx);
        double newest=0; for(auto& h:hops) if(h.t>newest) newest=h.t;
        for(auto& p:pk){ hops.push_back(p); if(p.t>newest) newest=p.t; }
        const double KEEP_S=6.0;
        hops.erase(std::remove_if(hops.begin(),hops.end(),
            [&](const Hop& h){ return newest-h.t>KEEP_S; }), hops.end());
    }
    // 락 링크의 슬롯 오프셋을 패킷마다 조금씩 따라간다 (송신기·호스트 클럭 차 누적 보정).
    void track(int u4,int u5,double t,int n,double slot){
        std::lock_guard<std::mutex> lk(mx); auto it=links.find({u4,u5}); if(it==links.end()) return;
        Link& L=it->second; long S=abs_slot(t,n,L.c,slot); L.c+=0.05*((t/slot-S)-L.c);
    }
    // 시간축이 끊기면(CF 이동) 정렬이 무효 → 락 해제 후 재복구.
    void reset_time(){ std::lock_guard<std::mutex> lk(mx); links.clear(); hops.clear(); }
    std::vector<Link> snapshot(){ std::lock_guard<std::mutex> lk(mx); std::vector<Link> v;
        for(auto& kv:links) v.push_back(kv.second); return v; }
    // 아직 락 안 된 SYNC 후보가 있고 그 링크 홉이 충분하면 백그라운드 스레드로 2^16 복구 (워커 비차단).
    void maybe_recover(double slot){
        if(busy.load()) return;
        std::vector<std::pair<std::pair<int,int>,std::vector<Hop>>> todo;
        { std::lock_guard<std::mutex> lk(mx);
          for(auto& sv:sync_votes){ if(links.count(sv.first)) continue;
              uint32_t key=((uint32_t)sv.first.first<<8)|sv.first.second; std::vector<Hop> pk;
              for(auto& h:hops) if(h.lk==key) pk.push_back(h);
              if((int)pk.size()>=150) todo.push_back({sv.first,std::move(pk)}); }
          if(todo.empty()) return; }
        std::set<std::pair<int,int>> bt; { std::lock_guard<std::mutex> lk(mx); bt=boot; }
        busy.store(true);
        std::thread([this,todo,slot,bt](){
            for(auto& td:todo){ auto key=td.first; int u2=0,u3=0,off=0; double c=0;
                double q=recover(td.second,key.first,key.second,slot,false,u2,u3,off,c);
                if(bt.count(key)){ int a2=0,a3=0,aoff=0; double ac=0;   // MSB 모호 — 반대 극성도 시드로 판정
                    double qa=recover(td.second,key.first,key.second^0x80,slot,true,a2,a3,aoff,ac);
                    if(qa>q){ q=qa; u2=a2; u3=a3; off=aoff; c=ac; key.second^=0x80; } }
                if(q>=0.70){ Link L; L.u2=u2;L.u3=u3;L.u4=key.first;L.u5=key.second;L.q=q;L.seq_off=off;L.c=c;
                    elrs_dsp::build_sequence(elrs_dsp::uid_to_seed(u2,u3,key.first,key.second),L.seq);
                    std::lock_guard<std::mutex> lk(mx); links[key]=L;
                    if(bt.count(td.first)){ auto d=tlm_denom.count(td.first)?tlm_denom[td.first]:0;
                        boot.erase(td.first); sync_votes.erase(td.first); tlm_denom.erase(td.first);
                        sync_votes[key]; tlm_denom[key]=d; } } }
            busy.store(false);
        }).detach();
    }
};
// 링크 L 의 시각 t 홉 번호 (슬롯 오프셋 c 기준) / 그 홉의 채널
static long link_hop(const BlindTracker::Link& L, double t, double slot){ return fdiv(lround(t/slot-L.c),HOP_SLOTS); }
static int link_channel(const BlindTracker::Link& L, long hop){
    return L.seq[(((hop+L.seq_off)%elrs_dsp::SEQ_LEN)+elrs_dsp::SEQ_LEN)%elrs_dsp::SEQ_LEN]; }
// 스냅샷 링크 L 이 시각 t 에 채널 ch 를 쓰는가 (FHSS 예측) — 패킷 귀속·de-hop 예측 공용.
static bool link_uses_channel(const BlindTracker::Link& L, double t, double slot, int ch){
    return link_channel(L, link_hop(L,t,slot))==ch;
}
// 채널 c 의 baseband 오프셋 — 대역밖이면 ADC aliasing 접힘 적용(복소샘플링은 sr 주기라
// |off|>sr/2 는 ∓sr 접어 1st Nyquist 로 복구, FFT mod-L bin 이 그 위치를 집는다).
// |off|>=sr(2차 Nyquist 밖)은 접어도 충돌/불가 → false. (elrs_demod_r.c dehop_off 포팅)
static bool elrs_fold_off(int c, double cf, double sr, double half, double& off_out){
    double off=(double)elrs_dsp::channel_hz(c)-cf;
    if(fabs(off)>half){ if(fabs(off)>=sr) return false;
                        if(fabs(off)>sr/2) off += off>0?-sr:sr; }
    off_out=off; return true;
}

// ── 하행 텔레메트리: stubborn 재조립 → MAVLink2 (CRC 검증) → 콕핏 필드 ─────────
// 수신기는 FC 시리얼 MAVLink 를 패키지([0x10][len][raw…])로 묶어 조각(packageIndex 1,2,…,0=끝)으로
// 보낸다. 조각은 ACK 전까지 재전송되므로 StubbornReceiver 규칙(다음 번호만 수락)으로 중복을 버린다.
// 조각 하나라도 놓친 패키지는 통째 폐기 — 스트림 구멍은 MAVLink CRC 가 걸러낸다. OTA8 전용.
struct MavReasm {
    static constexpr int64_t TTL_MS=10000;           // 이보다 오래된 값은 레코드에 싣지 않는다
    static constexpr int64_t HOME_TTL_MS=60000;      // 홈은 정적·저빈도 전송 → 길게 유지
    int cur=1; std::vector<uint8_t> pkg, buf;
    double lat=0,lon=0; float alt=0, roll=0,pitch=0,yaw=0, volt=0,cur_a=0, gspd=0;
    double hlat=0,hlon=0; float halt=0;
    uint32_t custom_mode=0; uint8_t ap_type=0, armed=0;
    uint16_t cur_wp=0; double tlat=0,tlon=0; float talt=0; int16_t nbrg=0; uint16_t wpdist=0;
    std::map<uint16_t,std::pair<double,double>> mission;   // seq → (lat,lon), 전송 포착 시 누적
    int64_t pos_ms=0, gpi_ms=0, att_ms=0, bat_ms=0, hb_ms=0, vfr_ms=0, home_ms=0, mc_ms=0, tgt_ms=0, nav_ms=0, mi_ms=0;   // gpi=GLOBAL_POSITION_INT(융합 고도 우선)
    long frames_ok=0, frames_bad=0;

    void chunk(int idx, const uint8_t* d, int n, int64_t now){
        if(idx==31){ cur=1; pkg.clear(); return; }
        if(idx==0 && cur>1){ pkg.insert(pkg.end(),d,d+n);
            if(pkg.size()>=2 && pkg[0]==0x10 && (size_t)pkg[1]+2<=pkg.size()) stream(&pkg[2],pkg[1],now);
            cur=1; pkg.clear(); return; }
        if(idx==cur){ pkg.insert(pkg.end(),d,d+n); cur++; }
        else if(idx==1){ pkg.assign(d,d+n); cur=2; }
    }
    static uint16_t x25(const uint8_t* d, int n, uint16_t c){
        for(int i=0;i<n;i++){ uint8_t t=d[i]^(uint8_t)(c&0xFF); t^=(uint8_t)(t<<4);
            c=(uint16_t)((c>>8)^(t<<8)^(t<<3)^(t>>4)); } return c; }
    // 해석하는 메시지만: msgid → (crc_extra, 전체 payload 길이). v2 는 꼬리 0 을 잘라 보내므로 0 패딩.
    static bool spec(int id, uint8_t& ex, int& full){
        switch(id){ case 0: ex=50;  full=9;  return true;  case 1: ex=124; full=43; return true;
                    case 24: ex=24; full=52; return true;  case 30: ex=39; full=28; return true;
                    case 33: ex=104; full=28; return true; case 74: ex=20; full=20; return true;
                    case 242: ex=104; full=52; return true;   // HOME_POSITION
                    case 42: ex=28; full=18; return true;   // MISSION_CURRENT
                    case 62: ex=183; full=26; return true;  // NAV_CONTROLLER_OUTPUT
                    case 73: ex=38; full=38; return true;   // MISSION_ITEM_INT
                    case 87: ex=150; full=51; return true;  // POSITION_TARGET_GLOBAL_INT
                    default: return false; } }
    void stream(const uint8_t* d, int n, int64_t now){
        buf.insert(buf.end(),d,d+n);
        size_t pos=0;
        while(pos+12<=buf.size()){
            if(buf[pos]!=0xFD){ pos++; continue; }
            int ln=buf[pos+1], sig=(buf[pos+2]&1)?13:0; size_t end=pos+12+ln+sig;
            if(end>buf.size()) break;
            int id=buf[pos+7]|(buf[pos+8]<<8)|(buf[pos+9]<<16); uint8_t ex; int full;
            if(!spec(id,ex,full)){ pos=end; continue; }
            uint16_t c=x25(&buf[pos+1],9+ln,0xFFFF); c=x25(&ex,1,c);
            if(c!=(uint16_t)(buf[pos+10+ln]|(buf[pos+11+ln]<<8))){ frames_bad++; pos++; continue; }
            frames_ok++;
            uint8_t pl[64]={0}; memcpy(pl,&buf[pos+10],std::min(ln,full));
            auto i32=[&](int o){ int32_t x; memcpy(&x,pl+o,4); return x; };
            auto f32=[&](int o){ float x; memcpy(&x,pl+o,4); return x; };
            auto u16=[&](int o){ uint16_t x; memcpy(&x,pl+o,2); return x; };
            auto i16=[&](int o){ int16_t x; memcpy(&x,pl+o,2); return x; };
            if(id==24){ if(pl[28]>=2){ lat=i32(8)/1e7; lon=i32(12)/1e7; if(now-gpi_ms>=TTL_MS) alt=i32(16)/1000.f; pos_ms=now; } }
            else if(id==33){ if(i32(4)||i32(8)){ lat=i32(4)/1e7; lon=i32(8)/1e7; alt=i32(12)/1000.f; pos_ms=gpi_ms=now; } }
            else if(id==30){ roll=f32(4); pitch=f32(8); yaw=f32(12); att_ms=now; }
            else if(id==1){ if(u16(14)!=0xFFFF){ volt=u16(14)/1000.f; cur_a=i16(16)>=0?i16(16)/100.f:0.f; bat_ms=now; } }
            else if(id==0){ uint32_t cm; memcpy(&cm,pl,4); custom_mode=cm; ap_type=pl[5];
                            armed=(pl[6]&0x80)?1:0; hb_ms=now; }        // HEARTBEAT: custom_mode·autopilot·base_mode
            else if(id==74){ gspd=f32(4); vfr_ms=now; }                 // VFR_HUD: 대지속도(f32 offset 4)
            else if(id==242){ if(i32(0)||i32(4)){ hlat=i32(0)/1e7; hlon=i32(4)/1e7; halt=i32(8)/1000.f; home_ms=now; } }  // HOME_POSITION: 이륙점≈조종자
            else if(id==42){ cur_wp=u16(0); mc_ms=now; }                                  // MISSION_CURRENT: 현재 WP seq
            else if(id==62){ nbrg=i16(22); wpdist=u16(24); nav_ms=now; }                   // NAV_CONTROLLER_OUTPUT: 목표방위·거리
            else if(id==87){ if(i32(4)||i32(8)){ tlat=i32(4)/1e7; tlon=i32(8)/1e7; talt=f32(12); tgt_ms=now; } }  // POS_TARGET: 명령 목적지
            else if(id==73){ if(i32(16)||i32(20)){ uint16_t seq=u16(28);                   // MISSION_ITEM_INT: 경로점(전송 포착 시)
                                 if(mission.size()<64) mission[seq]={i32(16)/1e7,i32(20)/1e7}; mi_ms=now; } }
            pos=end;
        }
        buf.erase(buf.begin(),buf.begin()+pos);
        if(buf.size()>1024) buf.erase(buf.begin(),buf.end()-280);   // 최대 프레임(280B)만 남긴다
    }
    void fill(ElrsRecord& r, int64_t now) const {
        if(pos_ms && now-pos_ms<TTL_MS){ r.has_pos=1; r.lat=lat; r.lon=lon; r.alt=alt; }
        if(att_ms && now-att_ms<TTL_MS){ r.has_att=1; r.roll=roll; r.pitch=pitch; r.yaw=yaw; }
        if(bat_ms && now-bat_ms<TTL_MS){ r.has_bat=1; r.volt=volt; r.cur=cur_a; }
        if(hb_ms && now-hb_ms<TTL_MS){ r.has_hb=1; r.armed=armed; r.ap_type=ap_type; r.custom_mode=custom_mode; }
        if(vfr_ms && now-vfr_ms<TTL_MS){ r.has_vfr=1; r.gspd=gspd; }
        if(home_ms && now-home_ms<HOME_TTL_MS){ r.has_home=1; r.home_lat=hlat; r.home_lon=hlon; r.home_alt=halt; }
        if(mc_ms && now-mc_ms<TTL_MS){ r.has_mc=1; r.cur_wp=cur_wp; }
        if(tgt_ms && now-tgt_ms<TTL_MS){ r.has_tgt=1; r.tgt_lat=tlat; r.tgt_lon=tlon; r.tgt_alt=talt; }
        if(nav_ms && now-nav_ms<TTL_MS){ r.has_nav=1; r.nav_brg=nbrg; r.wp_dist=wpdist; }
        if(mi_ms && now-mi_ms<HOME_TTL_MS && !mission.empty()){ r.has_wp=1; int k=0;   // seq 오름차 → 앞 8개
            for(auto& kv:mission){ if(k>=8) break; r.wp_lat[k]=kv.second.first; r.wp_lon[k]=kv.second.second; k++; } r.wp_n=(uint8_t)k; }
    }
};
// ── CRSF 링크 모드 하행: stubborn 재조립 → CRSF 프레임(CRC8 0xD5) → 콕핏 필드 ──
// MAVLink 모드와 달리 DATA 페이로드가 CRSF 텔레메트리 프레임 스트림이다. 구조는 같고
// (조각 idx 1,2,…,0=끝) 파서만 다르다. 프레임 CRC8 로 오프레임을 거른다 → 자동판별 신뢰.
struct CrsfReasm {
    static constexpr int64_t TTL_MS=10000;
    int cur=1; std::vector<uint8_t> pkg, buf;
    double lat=0,lon=0; float alt=0, roll=0,pitch=0,yaw=0, volt=0,cur_a=0, gspd=0;
    int64_t pos_ms=0, att_ms=0, bat_ms=0, vfr_ms=0;
    long frames_ok=0;
    static uint8_t crc8(const uint8_t* d, int n){ uint8_t c=0;
        for(int i=0;i<n;i++){ c^=d[i]; for(int k=0;k<8;k++) c=(c&0x80)?((c<<1)^0xD5):(c<<1); } return c; }
    void chunk(int idx, const uint8_t* d, int n, int64_t now){
        if(idx==31){ cur=1; pkg.clear(); return; }
        if(idx==0 && cur>1){ pkg.insert(pkg.end(),d,d+n);
            if(pkg.size()>=2 && pkg[0]==0x10 && (size_t)pkg[1]+2<=pkg.size()) stream(&pkg[2],pkg[1],now);
            cur=1; pkg.clear(); return; }
        if(idx==cur){ pkg.insert(pkg.end(),d,d+n); cur++; }
        else if(idx==1){ pkg.assign(d,d+n); cur=2; }
    }
    void stream(const uint8_t* d, int n, int64_t now){
        buf.insert(buf.end(),d,d+n);
        size_t pos=0;
        while(pos+4<=buf.size()){
            uint8_t addr=buf[pos];
            if(addr!=0xC8 && addr!=0xEA && addr!=0xEE && addr!=0x00){ pos++; continue; }
            int ln=buf[pos+1]; if(ln<2 || ln>62){ pos++; continue; }
            size_t end=pos+2+ln; if(end>buf.size()) break;
            if(crc8(&buf[pos+2], ln-1)!=buf[end-1]){ pos++; continue; }
            int ft=buf[pos+2]; const uint8_t* pl=&buf[pos+3]; int pn=ln-2;
            auto be_i32=[&](int o){ return (int32_t)((pl[o]<<24)|(pl[o+1]<<16)|(pl[o+2]<<8)|pl[o+3]); };
            auto be_u16=[&](int o){ return (uint16_t)((pl[o]<<8)|pl[o+1]); };
            auto be_i16=[&](int o){ return (int16_t)((pl[o]<<8)|pl[o+1]); };
            frames_ok++;
            if(ft==0x02 && pn>=14){ lat=be_i32(0)/1e7; lon=be_i32(4)/1e7; gspd=be_u16(8)/36.f;
                                    alt=(float)be_u16(12)-1000.f; pos_ms=now; vfr_ms=now; }
            else if(ft==0x08 && pn>=8){ volt=be_u16(0)/100.f; cur_a=be_u16(2)/100.f; bat_ms=now; }
            else if(ft==0x1E && pn>=6){ pitch=be_i16(0)/1e4f; roll=be_i16(2)/1e4f; yaw=be_i16(4)/1e4f; att_ms=now; }
            pos=end;
        }
        buf.erase(buf.begin(),buf.begin()+pos);
        if(buf.size()>1024) buf.erase(buf.begin(),buf.end()-280);
    }
    void fill(ElrsRecord& r, int64_t now) const {
        if(pos_ms && now-pos_ms<TTL_MS){ r.has_pos=1; r.lat=lat; r.lon=lon; r.alt=alt; }
        if(att_ms && now-att_ms<TTL_MS){ r.has_att=1; r.roll=roll; r.pitch=pitch; r.yaw=yaw; }
        if(bat_ms && now-bat_ms<TTL_MS){ r.has_bat=1; r.volt=volt; r.cur=cur_a; }
        if(vfr_ms && now-vfr_ms<TTL_MS){ r.has_vfr=1; r.gspd=gspd; }
    }
};
// RC 언팩 (OTA8 상행): byte0[type2|ack1|pwr3|isHighAux1|isArmed1] + chLow 4×10bit(LSB-first).
// 16ch 모드에선 isHighAux=1 패킷의 chLow 가 CH9-12 라 CH1-4(AETR)는 isHighAux=0 에서만 읽는다.
static void rc_unpack(const uint8_t* p, ElrsRecord& rec){
    rec.rc_arm=(p[0]>>7)&1; rec.has_rc=1;
    if((p[0]>>6)&1) return;
    const uint8_t* c=p+1;
    rec.rc[0]=(uint16_t)(c[0]|((c[1]&0x03)<<8));
    rec.rc[1]=(uint16_t)((c[1]>>2)|((c[2]&0x0F)<<6));
    rec.rc[2]=(uint16_t)((c[2]>>4)|((c[3]&0x3F)<<4));
    rec.rc[3]=(uint16_t)((c[3]>>6)|(c[4]<<2));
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

// ── 락 추적 DDC ─────────────────────────────────────────────────────────────
// 락이 서면 링크의 홉 순서·슬롯 시각을 알므로 광대역 필터뱅크 대신 그 순간의 채널 1개만 스트리밍으로
// 내린다: NCO 믹싱 → CIC 4단 1/16(정수 모듈로 산술) → FIR 63탭(채널 선택) → FS_BB 선형 리샘플.
// 출력 j 의 시각 = t0 + j/FS_BB (CIC·FIR 군지연은 상수라 링크 슬롯 오프셋 c 에 흡수된다).
struct TrackDdc {
    static constexpr int R=16, NS=4, NTAP=63;
    double sr=0, step=0, t0=0; bool started=false;
    float h[NTAP];
    uint64_t ii[NS], iq[NS], ci[NS], cq[NS]; int dec=0;
    float fi[2*NTAP], fq[2*NTAP]; int fp=0;       // FIR 이력 (이중 링 — 연속 내적)
    float pr=1, pq=0, wr=1, wq=0; double fcur=0; bool mute=true; int rn=0;   // NCO 회전자 (std::complex 곱은 NaN 검사 경로라 느리다)
    cd yprev{0,0}; long ny=0; double ypos=0;      // 리샘플: ypos = 다음 출력의 y 인덱스
    std::vector<cd> bb; long jbase=0;             // FS_BB 출력, bb[0] 의 출력 인덱스
    void init(double sr_){
        sr=sr_; double ry=sr/R; step=ry/FS_BB;
        double fc=700e3/ry, sum=0;                // 통과 ±406k 신호, 인접 채널(1MHz) 억압
        for(int k=0;k<NTAP;k++){ double m=k-(NTAP-1)/2.0, x=2*fc*m;
            double sn = m==0 ? 1.0 : sin(M_PI*x)/(M_PI*x);
            double bw = 0.42-0.5*cos(2*M_PI*k/(NTAP-1))+0.08*cos(4*M_PI*k/(NTAP-1));
            h[k]=(float)(2*fc*sn*bw); sum+=h[k]; }
        for(float& x : h) x=(float)(x/sum);
        reset();
    }
    void reset(){
        memset(ii,0,sizeof ii); memset(iq,0,sizeof iq); memset(ci,0,sizeof ci); memset(cq,0,sizeof cq); dec=0;
        memset(fi,0,sizeof fi); memset(fq,0,sizeof fq); fp=0;
        pr=1; pq=0; rn=0; mute=true; fcur=0; yprev=cd(0,0); ny=0; ypos=0; bb.clear(); jbase=0; started=false;
    }
    void set_freq(double f, bool m){ mute=m; if(f!=fcur){ fcur=f; double a=-2*M_PI*f/sr; wr=(float)cos(a); wq=(float)sin(a); } }
    double t_end() const { return t0+(double)(jbase+(long)bb.size())/FS_BB; }
    void push(const int16_t* ring, size_t rp, size_t n, double t_first){
        if(!started){ t0=t_first; started=true; }
        const float g=1.0f/(65536.0f*8.0f);       // CIC 이득 R^NS=2^16, 정수화 ×8
        for(size_t s=0;s<n;s++){
            size_t pos=(rp+s)&IQ_RING_MASK;
            float xr=ring[pos*2], xq=ring[pos*2+1], mr=0, mq=0;
            if(!mute){ mr=xr*pr-xq*pq; mq=xr*pq+xq*pr; }
            float t2=pr*wr-pq*wq; pq=pr*wq+pq*wr; pr=t2;
            if(++rn==1024){ float g2=1.0f/std::sqrt(pr*pr+pq*pq); pr*=g2; pq*=g2; rn=0; }
            uint64_t a=(uint64_t)(int64_t)lrintf(mr*8.0f), b=(uint64_t)(int64_t)lrintf(mq*8.0f);
            ii[0]+=a; ii[1]+=ii[0]; ii[2]+=ii[1]; ii[3]+=ii[2];
            iq[0]+=b; iq[1]+=iq[0]; iq[2]+=iq[1]; iq[3]+=iq[2];
            if(++dec<R) continue;
            dec=0;
            uint64_t yi=ii[3], yq=iq[3];
            for(int k=0;k<NS;k++){ uint64_t t=yi-ci[k]; ci[k]=yi; yi=t; t=yq-cq[k]; cq[k]=yq; yq=t; }
            fi[fp]=fi[fp+NTAP]=(float)(int64_t)yi*g; fq[fp]=fq[fp+NTAP]=(float)(int64_t)yq*g;
            if(++fp==NTAP) fp=0;
            const float* hi=fi+fp; const float* hq=fq+fp;
            float a0=0,a1=0,a2=0,a3=0,b0=0,b1=0,b2=0,b3=0; int k=0;   // 누산기 4개 — 벡터화·의존성 분리
            for(; k+4<=NTAP; k+=4){ a0+=h[k]*hi[k]; a1+=h[k+1]*hi[k+1]; a2+=h[k+2]*hi[k+2]; a3+=h[k+3]*hi[k+3];
                                    b0+=h[k]*hq[k]; b1+=h[k+1]*hq[k+1]; b2+=h[k+2]*hq[k+2]; b3+=h[k+3]*hq[k+3]; }
            for(; k<NTAP; k++){ a0+=h[k]*hi[k]; b0+=h[k]*hq[k]; }
            cd y(a0+a1+a2+a3, b0+b1+b2+b3);
            if(ny>0) while(ypos<=(double)ny){ double fr=ypos-(double)(ny-1); bb.push_back(yprev*(1-fr)+y*fr); ypos+=step; }
            yprev=y; ny++;
        }
    }
    void trim(long j){ if(j<=jbase) return; long k=std::min<long>(j-jbase,(long)bb.size());
        bb.erase(bb.begin(),bb.begin()+k); jbase+=k; }
};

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
    // CRC16 은 초기값에 선형: crc(d,init)=crc(d,0)^crc(0…,init). 0 데이터 11B 전파는 전단사라
    // 역표 하나로 패킷마다 init=(UID4<<8|UID5)^(OTA_VER<<8)^nonce 를 정확히 역산한다 → SYNC 없이 UID4,5.
    std::vector<uint16_t> crc_inv(65536);
    { uint8_t z[16]={0}; for(int i=0;i<65536;i++) crc_inv[crc.calc(z,11,(uint16_t)i)]=(uint16_t)i; }
    std::vector<uint16_t> crc_inv6(65536);   // OTA4(6B) 용 같은 역표
    { uint8_t z[16]={0}; for(int i=0;i<65536;i++) crc_inv6[crc.calc(z,6,(uint16_t)i)]=(uint16_t)i; }

    // 채널라이저 파라미터 (레이트 무관 — sr 만)
    long L=1; while(L<sr*0.002) L<<=1; if(L<1024) L=1024;
    long M=1; while(M<L && sr*M/L<2.4e6) M<<=1;
    double r=sr*M/L; long H=L/2, Hm=M/2; double half=sr/2-BW/2;
    std::vector<int> chs; std::vector<double> offs;
    auto build_ch=[&](){ chs.clear(); offs.clear();
        for(int c=0;c<elrs_dsp::FC_N;c++){ double off;
            if(elrs_fold_off(c,cf,sr,half,off)){ chs.push_back(c); offs.push_back(off); } } };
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
    fftwf_plan pf=bewe_fftw_locked([&]{ return fftwf_plan_dft_1d(L,xin,spec,FFTW_FORWARD,FFTW_ESTIMATE); });
    fftwf_complex* tb0=fftwf_alloc_complex(M);
    fftwf_plan pi=bewe_fftw_locked([&]{ return fftwf_plan_dft_1d(M,tb0,tb0,FFTW_BACKWARD,FFTW_ESTIMATE); });
    fftwf_free(tb0);
    std::vector<fftwf_complex*> tbs(NT), ys(NT), xins(NT); std::vector<std::vector<cd>> bbs(NT);
    for(int t=0;t<NT;t++){ tbs[t]=fftwf_alloc_complex(M); ys[t]=fftwf_alloc_complex(ny);
        xins[t]=fftwf_alloc_complex(L); bbs[t].assign(nbb,cd(0,0)); }
    // pass A 채널 baseband 풀 — passB 가 재채널라이즈 없이 재사용 (채널라이징 절반). 메모리 상한 POOL개.
    const int POOL=std::min<int>(24, elrs_dsp::FC_N);
    std::vector<std::vector<cd>> pool(POOL); for(auto& p:pool) p.assign(nbb,cd(0,0));

    BlindTracker tracker;
    struct Boot { double t; int hi, lo; };                // 미귀속 비-SYNC 의 역산 init (UID 부트스트랩)
    std::vector<Boot> boot;
    std::map<uint32_t,std::array<int,9>> tzh;             // 링크 → DATA nonce 끝자리 0 개수 분포 (하행 비율 추정)
    std::unordered_map<uint32_t,MavReasm> mav;            // 링크 → 텔레메트리 재조립 (창 넘어 유지)
    std::unordered_map<uint32_t,CrsfReasm> crsf;         // 링크 → CRSF 재조립 (자동판별용 병행)
    std::unordered_map<uint32_t,uint8_t> lmode;          // 링크 → 락된 링크모드 (0=미상 1=MAVLink 2=CRSF)
    std::map<uint32_t,ElrsRecord> acc;                    // 링크 → 1초 누적 레코드
    std::map<uint32_t,std::set<int>> acc_hops;            // 링크 → 1초 고유 홉 채널
    // 추적 모드에선 복조 스레드도 집계를 부르므로 집계·힌트·링크별 누적은 agg_mx 로 묶는다.
    std::mutex agg_mx;
    int64_t last_emit=now_ms(), dg_t=now_ms(); long dg_win=0, dg_skip=0, dg_ms=0;
    std::atomic<long> dg_pk{0}, dg_ok{0}, dg_hop{0}, dg_drop{0}, dg_dem_us{0};   // dg_dem_us = 복조 스레드 처리 시간
    double dg_trk=0;                                      // 추적 DDC 처리 시간(s)
    std::atomic<int> good_rate{-1}; std::atomic<int64_t> good_ms{0};   // 마지막으로 CRC 통과를 낸 레이트·시각

    bewe_log_push(0,"ELRS[%d] start: cf=%.3f MHz SR=%u L=%ld M=%ld r=%.0f %zu ch NT=%d (6 rates)\n",
        ch_idx, cf/1e6, msr, L, M, r, chs.size(), NT);

    // ── SYNC 없이 UID4,5 찾기: 진짜 링크 패킷은 hi(=UID4) 가 같고 lo=UID5^nonce 에서 nonce 가
    // 슬롯마다 1씩 는다. hi 다수결 → UID5 후보 중 nonce 증가가 시각차와 맞는 것을 고른다.
    // 잡음 복호는 hi·lo 가 무작위라 다수결·연속성 둘 다 못 넘는다.
    auto bootstrap_uid=[&](double slot){
        if(boot.empty()) return;
        double newest=boot.back().t;
        boot.erase(std::remove_if(boot.begin(),boot.end(),[&](const Boot& b){ return newest-b.t>2.0; }),boot.end());
        int cnt[256]={0}; for(auto& b:boot) cnt[b.hi]++;
        int u4=(int)(std::max_element(cnt,cnt+256)-cnt); if(cnt[u4]<30) return;
        std::vector<Boot> sel; for(auto& b:boot) if(b.hi==u4) sel.push_back(b);
        std::sort(sel.begin(),sel.end(),[](const Boot& a,const Boot& b){ return a.t<b.t; });
        // u5 와 u5^0x80 은 nonce 차분이 같아 늘 동률 — 쌍으로 묶어 비교하고 극성은 FHSS 복구가 정한다.
        // 인접 쌍은 nonce 차가 1 이라 XOR 이 거의 안 갈린다 → 여러 원거리 간격 쌍으로 자리올림을 많이 태운다.
        int n=(int)sel.size(), np=0, sc[128]={0};
        for(int div=2; div<=5; div++){ int g=n/div;
            for(int i=0;i+g<n;i++){ const Boot &a=sel[i], &b=sel[i+g]; long ds=lround((b.t-a.t)/slot); np++;
                for(int u5=0;u5<128;u5++) if((((b.lo^u5)-(a.lo^u5))&0xFF)==(ds&0xFF)) sc[u5]++; } }
        int best=(int)(std::max_element(sc,sc+128)-sc), second=0;
        for(int u=0;u<128;u++) if(u!=best && sc[u]>second) second=sc[u];
        if(sc[best]<0.9*np || second>0.7*np) return;
        tracker.add_boot(u4,best);
        boot.erase(std::remove_if(boot.begin(),boot.end(),[&](const Boot& b){ return b.hi==u4; }),boot.end());
    };

    // ── 링크별 추적 힌트: 방향별 CFO(송신기·수신기 수정 오차가 다르다) 최근 16개 중앙값 + 하행 버스트
    //    시작 오프셋(슬롯, 상행 기준). 추적 복조가 이걸로 CFO 스윕·버스트 탐색 범위를 좁힌다.
    struct LinkHint {
        double df[2][16]={}; int n[2]={0,0}, w[2]={0,0}; double off_dl=-0.097; int miss=0;
        void add(int d,double x){ df[d][w[d]]=x; w[d]=(w[d]+1)%16; if(n[d]<16) n[d]++; }
        bool get(int d,double& x) const { if(n[d]<4) return false; double t[16]; std::copy(df[d],df[d]+n[d],t);
            std::nth_element(t,t+n[d]/2,t+n[d]); x=t[n[d]/2]; return true; }
    };
    std::map<uint32_t,LinkHint> hints;

    // ── 링크별 집계 (UID4,5 키). SYNC 로 UID4,5, 블라인드로 UID2,3, DATA→MAVLink, RC→조종 ──
    auto aggregate_links=[&](std::vector<Pkt>& pkts, int rate, const std::vector<BlindTracker::Link>& snap, bool trk){
        const RateCfg& R=cfg[rate]; const elrs_dsp::Chirp& CH=chp[rate]; const elrs_dsp::CrLi& CR=crli[rate];
        double slot=R.iv_ms/1000.0;
        std::vector<BlindTracker::Hop> hopobs;
        std::vector<uint8_t> O(R.npay*R.sf); uint8_t payload[16];
        int64_t now=now_ms();
        std::vector<BlindTracker::Cand> cands=tracker.candidates();
        auto link_rec=[&](int u4,int u5)->ElrsRecord&{ uint32_t k=((uint32_t)u4<<8)|u5;
            auto it=acc.find(k); if(it!=acc.end()) return it->second;
            ElrsRecord m{}; m.uid4=u4; m.uid5=u5; acc[k]=m; return acc[k]; };
        for(auto& p : pkts){
            for(int s=0;s<R.npay;s++){ int g=elrs_dsp::gray_decode((p.sym[s]+CH.N-1)%CH.N);
                for(int k=0;k<R.sf;k++) O[s*R.sf+k]=(g>>k)&1; }
            if(!CR.decode(O.data(),payload)) continue;
            int rx=payload[R.ota-2]|(payload[R.ota-1]<<8), typ=payload[0]&3;
            bool crc_ok=false; int u4=0,u5=0,nonce=-1;
            if(typ==2){ int isync=((payload[5]<<8)|payload[6])^(OTA_VER<<8);
                if(crc.calc(payload,R.ota-2,(uint16_t)isync)==rx){ crc_ok=true; u4=payload[5]; u5=payload[6]; } }
            else {
                // 비-SYNC 는 UID 가 payload 에 없다 → CRC 초기값(UID4,5 ^ nonce)으로 소속을 가린다.
                // 1순위: 이 (홉,채널)을 예측하는 락 링크 → 락 링크 → SYNC 로 UID4,5 만 본 미락 링크.
                // 미락 링크까지 받아야 블라인드 락용 홉이 모인다 (연결 중엔 SYNC 가 수 초에 1개뿐).
                // init 은 패킷당 1회 역산 (전단사 → 후보마다 nonce=init^INIT 가 <256 인지만 보면 된다)
                const int pinit=(R.ota==13?crc_inv:crc_inv6)[rx^crc.calc(payload,R.ota-2,0)];
                auto try_uid=[&](int cu4,int cu5)->bool{ int INIT=((cu4<<8)|cu5)^(OTA_VER<<8), n=pinit^INIT;
                    if(n<256){ nonce=n; return true; } return false; };
                for(const auto& L : snap) if(link_uses_channel(L,p.t,slot,p.ch) && try_uid(L.u4,L.u5)){ crc_ok=true; u4=L.u4; u5=L.u5; break; }
                if(!crc_ok) for(const auto& L : snap) if(try_uid(L.u4,L.u5)){ crc_ok=true; u4=L.u4; u5=L.u5; break; }
                if(!crc_ok) for(const auto& c : cands) if(try_uid(c.u4,c.u5)){ crc_ok=true; u4=c.u4; u5=c.u5; break; }
                if(!crc_ok && R.ota==13){ int init=pinit;
                    boot.push_back({p.t,((init>>8)^OTA_VER)&0xFF,init&0xFF}); }
            }
            if(!u4 && !u5) continue;
            ElrsRecord& rc=link_rec(u4,u5); rc.crc_n++; rc.rate_idx=(uint8_t)rate;
            if(!crc_ok) continue;
            rc.crc_ok++; dg_ok++; good_rate=rate; good_ms=now; uint32_t lk=((uint32_t)u4<<8)|u5;
            if(typ==2) nonce=payload[2];
            hopobs.push_back({p.t,p.ch,nonce,lk}); acc_hops[lk].insert(p.ch);
            if(typ==2){ int r2=(payload[4]>>1)&7;   // newTlmRatio = enum-TLM_RATIO_NO_TLM → 1:2^(8-r), 0=텔레 없음
                hints[lk].add(0,p.df);
                tracker.track(u4,u5,p.t,nonce,slot);  // SYNC 는 송신기(상행)
                tracker.add_sync(u4,u5, r2==0?1:(1<<(8-r2))); continue; }
            int denom=0; for(const auto& c : cands) if(c.u4==u4 && c.u5==u5){ denom=c.denom; break; }
            if(!denom && typ==1){   // SYNC 전: 하행 DATA 는 nonce%denom==0 → 끝자리 0 개수 하한이 log2(denom)
                auto& h=tzh[lk]; int tz=0; while(tz<8 && !((nonce>>tz)&1)) tz++; h[tz]++;
                int tot=0; for(int x:h) tot+=x;
                if(tot>=30){ int k=8, a2=0; for(; k>0; k--){ a2+=h[k]; if(a2>=0.95*tot) break; }
                    if(k>=1) tracker.set_denom_if_unknown(u4,u5,1<<k); } }
            // 하행 = 텔레 슬롯(nonce%denom==0). 비율 미상이면 DATA 만 하행으로 본다 (RC 오인 방지).
            bool dl = denom>1 ? (nonce%denom==0) : (typ==1);
            // 슬롯 오프셋은 상행 버스트로만 따라간다 — 하행은 수신기 송신이라 ~0.1 슬롯 앞서 섞으면 흔들린다.
            if(!dl) tracker.track(u4,u5,p.t,nonce,slot);
            { LinkHint& H=hints[lk]; H.add(dl?1:0,p.df);
              if(trk && dl) for(const auto& L : snap) if(L.u4==u4 && L.u5==u5){   // 하행 오프셋은 추적(정밀 시각)에서만 학습
                  double res=p.t/slot-(double)BlindTracker::abs_slot(p.t,nonce,L.c,slot)-L.c;
                  if(fabs(res-H.off_dl)<0.1) H.off_dl+=0.05*(res-H.off_dl); break; } }
            if(R.ota!=13) continue;               // 이하 OTA8(Full) 레이아웃 전용
            if(dl){
                // 링크 모드 자동판별: 미락이면 MAVLink·CRSF 양쪽에 같은 조각을 먹여 보고,
                // 유효 프레임(MAV CRC_EXTRA / CRSF CRC8)이 LOCK_HITS 넘는 쪽으로 락한다.
                uint8_t& md=lmode[lk]; MavReasm& mr=mav[lk]; CrsfReasm& cr=crsf[lk];
                auto feed=[&](int off,int nb){
                    if(md==0||md==1) mr.chunk(payload[0]>>3,payload+off,nb,now);
                    if(md==0||md==2) cr.chunk(payload[0]>>3,payload+off,nb,now); };
                if(typ==1) feed(1,10); else feed(5,6);
                if(md==0){ const long LOCK_HITS=3;
                    if(mr.frames_ok>=LOCK_HITS && mr.frames_ok>cr.frames_ok){ md=1; crsf.erase(lk); }
                    else if(cr.frames_ok>=LOCK_HITS && cr.frames_ok>mr.frames_ok){ md=2; mav.erase(lk); } } }
            else if(typ==0){ rc.rc_cnt++; rc_unpack(payload,rc); }
        }
        bootstrap_uid(slot);
        tracker.add_hops(hopobs);            // 롤링 누적 (창 넘어 150개 모으기)
        tracker.maybe_recover(slot);         // 비동기 2^16 복구 (워커 비차단)
        // 1초마다 링크별 요약 emit + 락 정보 주입(스냅샷) + 텔레메트리 최신값
        if(now-last_emit<1000) return;
        last_emit=now;
        std::vector<BlindTracker::Link> locked=tracker.snapshot();
        for(auto& kv : acc){ ElrsRecord& rc=kv.second;
            uint32_t lk=kv.first; rc.ch=ch_idx; rc.freq=(ch.s+ch.e)/2.0f;
            // UID5 극성 미확정 부트 후보(및 락으로 폐기된 반대 극성)는 표에 안 올린다 — 락 링크 또는 SYNC 확정만.
            bool show=false; for(const auto& c : cands) if(((uint32_t)c.u4<<8|c.u5)==lk && !c.boot) show=true;
            for(const auto& L : locked) if(((uint32_t)L.u4<<8|L.u5)==lk) show=true;
            if(!show) continue;
            if(!mav.count(lk) && mav.count(lk^0x80)){ mav[lk]=mav[lk^0x80]; mav.erase(lk^0x80); }
            if(!crsf.count(lk) && crsf.count(lk^0x80)){ crsf[lk]=crsf[lk^0x80]; crsf.erase(lk^0x80); }
            if(!lmode.count(lk) && lmode.count(lk^0x80)){ lmode[lk]=lmode[lk^0x80]; lmode.erase(lk^0x80); }
            rc.nhop=(uint16_t)acc_hops[lk].size(); rc.npkt=rc.crc_n;
            int u4=(lk>>8)&0xFF,u5=lk&0xFF;
            for(const auto& L : locked) if(L.u4==u4 && L.u5==u5){ rc.locked=1; rc.uid2=L.u2; rc.uid3=L.u3; rc.lock_q=(uint16_t)(L.q*1000); break; }
            uint8_t md=lmode.count(lk)?lmode[lk]:0; rc.link_mode=md;
            if(md==2){ auto ci=crsf.find(lk); if(ci!=crsf.end()) ci->second.fill(rc,now); }
            else { auto mi=mav.find(lk); if(mi!=mav.end()) mi->second.fill(rc,now); }
            host_emit(v, rc);
        }
        acc.clear(); acc_hops.clear();
    };

    const long WIN=K+H;                 // FFT 가 win[j*H+k], j<nblk,k<L → 최대 (nblk-1)*H+L-1 = K+H-1
    std::vector<cd> win(WIN); size_t fill=0;
    const size_t MAX_LAG=ring_max_lag(msr, v.hw.burst_samples);
    std::atomic<size_t>& my_rp=worker_rp(ch_idx); my_rp.store(v.ring_wp.load());
    uint64_t sample_ctr=0;
    // 시각 기준: 창 처리(수백 ms) 동안 ring(수십 ms)이 추월당하므로 샘플 수만으론 시각을 이을 수 없다.
    // 새 구간을 시작할 때마다 벽시계로 앵커 — 구간 안은 샘플 클럭, 구간 사이는 nonce 가 정렬.
    double t_anchor=0, last_read=steady_s(); uint64_t ctr_anchor=0;
    bool hold_prev=false;

    // ── 추적 모드 (락 후): 링크마다 DDC 1개가 홉을 따라가며 연속 스트리밍. 전대역 창은 SCAN_S 마다 1회
    //    (새 드론 탐색) — 그 창 처리 동안 ring 이 추월당해 추적 구간이 끊기면 DDC 를 새 앵커로 다시 연다.
    const double SCAN_S=10.0;
    const double SW=0.14;   // NCO 전환점: 홉 경계 0.14 슬롯 앞 (앞 홉 마지막 상행 끝 ~ 다음 홉 첫 하행 시작 사이)
    std::map<uint32_t,TrackDdc> ddc; std::map<uint32_t,long> next_hop;
    bool tracking=false, seg_restart=true; double next_scan=0;

    // ── 복조 스레드: 워커(DDC)가 잘라 보낸 홉 구간을 복조·집계한다. 두 단계가 각각 코어 절반 이하라
    //    한 스레드에 몰면 실시간 여유가 1.2배뿐 — 나누면 DDC 가 밀려 추적이 끊기는 일이 없다.
    struct TJob { uint32_t lk; long k; int ch, rate; bool inband; double c, t0; std::vector<cd> bb; };
    std::deque<TJob> jq; std::mutex jmx; std::condition_variable jcv; bool jstop=false;
    std::thread demod_thr([&](){
        std::vector<Pkt> dpk; int64_t dpk_ms=now_ms(); std::vector<double> tpw;
        std::vector<BlindTracker::Cand> cands; int64_t cands_ms=0;
        for(;;){
            TJob J;
            { std::unique_lock<std::mutex> lk(jmx);
              jcv.wait_for(lk,std::chrono::milliseconds(100),[&]{ return jstop||!jq.empty(); });
              if(jq.empty()){ if(jstop) break; }
              else { J=std::move(jq.front()); jq.pop_front(); } }
            if(!J.bb.empty()){
                double q0=steady_s();
                const RateCfg& R=cfg[J.rate]; const elrs_dsp::Chirp& CH=chp[J.rate]; const double slot=R.iv_ms/1000.0;
                if(now_ms()-cands_ms>=250){ cands=tracker.candidates(); cands_ms=now_ms(); }
                int denom=0; for(const auto& c2 : cands) if(((uint32_t)c2.u4<<8|c2.u5)==J.lk){ denom=c2.denom; break; }
                LinkHint HN; { std::lock_guard<std::mutex> lk(agg_mx); HN=hints[J.lk]; }
                double hdf[2]; bool hok0=HN.get(0,hdf[0]), hok1=HN.get(1,hdf[1]);
                // 힌트(방향별 CFO·하행 오프셋)와 하행 비율을 알면 슬롯마다 예측 버스트 앞뒤만 좁게 복조하고
                // CFO 는 힌트 ±1 스텝만 스윕한다. 모르면(추적 직후·힌트 소실) 홉 전체를 전수 탐색.
                const bool slotmode = denom>0 && hok0 && (denom==1 || hok1) && HN.miss<40;
                const long nbbj=(long)J.bb.size(), MINSEG=CH.NSYM*(R.npre+R.npay+10);
                auto jidx=[&](double t){ return lround((t-J.t0)*FS_BB); };
                auto run=[&](long ja,long jb,const double* hint)->bool{
                    ja=std::max(0L,ja); jb=std::min(nbbj,jb); long nseg=jb-ja; if(nseg<MINSEG) return false;
                    const cd* seg=&J.bb[ja]; long nsb=nseg/CH.NSYM; if((long)tpw.size()<nsb) tpw.resize(nsb);
                    block_energy(seg,nseg,CH.NSYM,tpw.data()); size_t before=dpk.size();
                    demod_channel(seg,nseg,J.ch,J.t0+(double)ja/FS_BB,CH,R,nullptr,tpw.data(),dpk,hint);
                    return dpk.size()>before; };
                int miss=0, hit=0;
                if(J.inband){
                    if(slotmode){
                        const long SPRE=4, SLEN=R.npre+R.npay+18;      // 예측 시작 4심볼 앞부터 SLEN 심볼
                        for(int sj=0; sj<HOP_SLOTS; sj++){ long S=J.k*HOP_SLOTS+sj;
                            bool dl = denom>1 && ((S%denom)+denom)%denom==0;
                            long ja=jidx(((double)S+J.c+(dl?HN.off_dl:0.0))*slot)-SPRE*CH.NSYM;
                            if(run(ja,ja+SLEN*CH.NSYM,&hdf[dl?1:0])) hit++; else miss++; }
                    } else run(jidx(((double)J.k*HOP_SLOTS-SW+J.c)*slot), jidx(((double)(J.k+1)*HOP_SLOTS-SW+J.c)*slot), nullptr);
                    dg_hop++;
                }
                if(slotmode){ std::lock_guard<std::mutex> lk(agg_mx); LinkHint& H=hints[J.lk];
                    if(hit) H.miss=0; else H.miss+=miss;
                    if(H.miss>=40) H=LinkHint(); }           // 힌트가 빗나가 연속 실패 → 비우고 전수 탐색으로
                dg_dem_us+=(long)((steady_s()-q0)*1e6);
            }
            if(!dpk.empty() && (now_ms()-dpk_ms>=250 || J.bb.empty())){
                dpk_ms=now_ms(); dedup(dpk); dg_pk+=(long)dpk.size();
                int rate=good_rate.load(); if(rate<0) rate=1;
                { std::lock_guard<std::mutex> lk(agg_mx); aggregate_links(dpk,rate,tracker.snapshot(),true); }
                dpk.clear(); }
        }
    });

    while(!worker_stop_req(ch_idx) && !v.sdr_stream_error.load() && ch.filter_active){
        bool hold=ch.dem_paused.load(std::memory_order_relaxed);
        if(hold!=hold_prev){ bewe_mod_host_ch_hold(ch_idx,hold); if(hold){ fill=0; seg_restart=true; tracker.reset_time(); } hold_prev=hold; }
        if(hold){ my_rp.store(v.ring_wp.load(std::memory_order_acquire),std::memory_order_release);
            std::this_thread::sleep_for(std::chrono::milliseconds(50)); continue; }
        { uint64_t cur=v.live_cf_hz.load(std::memory_order_acquire);
          if((double)cur!=cf){ cf=(double)cur; fill=0; seg_restart=true; build_ch(); } }
        size_t wp=v.ring_wp.load(std::memory_order_acquire), rp=my_rp.load(std::memory_order_relaxed);
        size_t lag=(wp-rp)&IQ_RING_MASK;
        double now_s=steady_s();
        // 마지막 읽기 이후 MAX_LAG 넘게 흘렀으면 ring 이 한 바퀴 이상 돌았을 수 있다(lag 는 mask 라 못 본다).
        if(lag>MAX_LAG || (now_s-last_read)*sr>(double)MAX_LAG){ size_t keep=ring_keep_after_lag(msr, v.hw.burst_samples);
            rp=(wp-keep)&IQ_RING_MASK; my_rp.store(rp,std::memory_order_release); fill=0; seg_restart=true; lag=(wp-rp)&IQ_RING_MASK; dg_skip++; }
        last_read=now_s;
        if(lag==0){ std::this_thread::sleep_for(std::chrono::milliseconds(tracking?2:5)); continue; }

        std::vector<BlindTracker::Link> snap = tracker.snapshot();
        bool want = !snap.empty() && good_rate.load()>=0 && now_ms()-good_ms.load()<3000 && now_s<next_scan;
        if(want!=tracking){ tracking=want; fill=0; seg_restart=true; }

        if(tracking){
            double tc0=steady_s();
            if(seg_restart){ t_anchor=now_s-(double)lag/sr; ctr_anchor=sample_ctr; ddc.clear(); next_hop.clear(); seg_restart=false; }
            const int rate=good_rate.load(); const RateCfg& R=cfg[rate];
            const double slot=R.iv_ms/1000.0;
            const double tA=t_anchor+(double)(sample_ctr-ctr_anchor)/sr;   // rp 샘플 시각
            for(const auto& Lk : snap){
                uint32_t lk=((uint32_t)Lk.u4<<8)|Lk.u5;
                TrackDdc& d=ddc[lk]; if(d.sr==0) d.init(sr);
                auto hop_at=[&](double t){ return (long)floor((t/slot-Lk.c+SW)/HOP_SLOTS); };
                auto hop_t=[&](long k){ return ((double)k*HOP_SLOTS-SW+Lk.c)*slot; };   // 홉 k 의 NCO 구간 시작
                // 홉이 바뀌는 지점마다 끊어 NCO 주파수만 바꿔 흘린다
                for(size_t i=0;i<lag; ){
                    double t=tA+(double)i/sr; long k=hop_at(t);
                    size_t ie=std::min(lag,(size_t)std::max<double>((double)i+1,ceil((hop_t(k+1)-tA)*sr)));
                    int c=link_channel(Lk,k); double f; bool ok=elrs_fold_off(c,cf,sr,half,f);
                    d.set_freq(ok?f:0.0, !ok);   // 접힘 불가(|off|>=sr) 채널만 mute, 아니면 접힌 오프셋 사용
                    d.push(v.ring.data(),(rp+i)&IQ_RING_MASK,ie-i,t); i=ie; }
                // 다 모인 홉을 잘라 복조 스레드로: [홉 첫 슬롯-0.25, 다음 홉 첫 슬롯) — 슬롯 구간·홉 전체 구간을 다 덮는다
                auto nh=next_hop.find(lk);
                if(nh==next_hop.end()) nh=next_hop.emplace(lk,hop_at(d.t0)+1).first;
                for(;;){
                    long k=nh->second;
                    double ta=((double)k*HOP_SLOTS+Lk.c-0.25)*slot, tb=((double)(k+1)*HOP_SLOTS+Lk.c)*slot;
                    long ja=std::max(d.jbase,lround((ta-d.t0)*FS_BB)), jb=lround((tb-d.t0)*FS_BB);
                    if(d.jbase+(long)d.bb.size()<jb) break;
                    int c=link_channel(Lk,k);
                    TJob J; J.lk=lk; J.k=k; J.ch=c; J.rate=rate; J.c=Lk.c; J.t0=d.t0+(double)ja/FS_BB;
                    { double ff; J.inband=elrs_fold_off(c,cf,sr,half,ff); }   // 접힘 포함 "복구 가능" 여부
                    if(J.inband && jb>ja) J.bb.assign(d.bb.begin()+(ja-d.jbase), d.bb.begin()+(jb-d.jbase));
                    if(!J.bb.empty()){ std::lock_guard<std::mutex> lk2(jmx);
                        if(jq.size()>=64){ jq.pop_front(); dg_drop++; }   // 복조가 0.75s 넘게 밀리면 오래된 홉부터 버린다
                        jq.push_back(std::move(J)); jcv.notify_one(); }
                    d.trim(lround((((double)(k+1)*HOP_SLOTS+Lk.c-0.25)*slot-d.t0)*FS_BB));
                    nh->second++;
                }
            }
            for(auto it=ddc.begin(); it!=ddc.end(); ){   // 락이 풀린 링크의 DDC 정리
                bool keep=false; for(const auto& Lk : snap) if(((uint32_t)Lk.u4<<8|Lk.u5)==it->first) keep=true;
                if(keep) ++it; else { next_hop.erase(it->first); it=ddc.erase(it); } }
            my_rp.store((rp+lag)&IQ_RING_MASK,std::memory_order_release); sample_ctr+=lag;
            dg_trk+=steady_s()-tc0;
        } else {
            // ── 전대역 창 모드 (락 전 탐색 / 추적 중 SCAN_S 마다 새 드론 탐색) ──
            if(fill==0){ t_anchor=now_s-(double)lag/sr; ctr_anchor=sample_ctr; }   // rp 샘플의 수신 시각
            size_t avail=std::min<size_t>(lag,(size_t)WIN-fill);
            for(size_t s2=0;s2<avail;s2++){ size_t pos=(rp+s2)&IQ_RING_MASK;
                win[fill+s2]=cd(v.ring[pos*2]*inv_scale, v.ring[pos*2+1]*inv_scale); }
            fill+=avail; my_rp.store((rp+avail)&IQ_RING_MASK,std::memory_order_release); sample_ctr+=avail;
            if(fill<(size_t)WIN) continue;
            int64_t wt0=now_ms();
            double t0=t_anchor+(double)(sample_ctr-WIN+P-ctr_anchor)/sr;

            // 레이트: 최근 2초 안에 CRC 통과를 낸 값이 있으면 그걸 쓴다 — 저SNR 에서 포락선 감지가 흔들린다.
            int rate = (good_rate.load()>=0 && now_ms()-good_ms.load()<2000) ? good_rate.load() : detect_rate(win.data(), K, sr, cfg);
            const RateCfg& R=cfg[rate]; const elrs_dsp::Chirp& CH=chp[rate];

            // ── 포워드 FFT (블록 단위 멀티스레드; per-thread xin, plan 은 distinct 배열에 thread-safe) ──
            { std::vector<std::thread> th; long per=(nblk+NT-1)/NT;
              auto fwd=[&](int t){ for(long j=t*per; j<std::min((long)nblk,(long)(t+1)*per); j++){
                  fftwf_complex* xi=xins[t];
                  for(long k=0;k<L;k++){ xi[k][0]=(float)win[j*H+k].real(); xi[k][1]=(float)win[j*H+k].imag(); }
                  fftwf_execute_dft(pf,xi,spec+j*L); } };
              for(int t=0;t<NT;t++){ if((long)t*per>=nblk) break; th.emplace_back(fwd,t); }
              for(auto& x:th) x.join(); }
            // ── pass A: 채널별 블록 에너지 → 블록별 최대(win) [누출 게이트용]. baseband 는 POOL 에 보존 ──
            long nsym_blk=nbb/CH.NSYM; size_t NSC=chs.size();
            std::vector<double> Emat(NSC*nsym_blk), winmax(nsym_blk,0);
            auto passA=[&](int t,size_t i0,size_t i1){ for(size_t i=i0;i<i1;i++){
                cd* bb = (i<(size_t)POOL)? pool[i].data() : bbs[t].data();
                channelize(spec,nblk,L,M,H,Hm,offs[i],sr,ny,nbb,r,mask.data(),pi,tbs[t],ys[t],bb);
                block_energy(bb,nbb,CH.NSYM,&Emat[i*nsym_blk]); } };
            { std::vector<std::thread> th; size_t per=(NSC+NT-1)/NT;
              for(int t=0;t<NT;t++){ size_t i0=t*per,i1=std::min(NSC,i0+per); if(i0>=i1) break; th.emplace_back(passA,t,i0,i1); }
              for(auto& x:th) x.join(); }
            for(long b2=0;b2<nsym_blk;b2++){ double mx=0; for(size_t i=0;i<NSC;i++){ double e=Emat[i*nsym_blk+b2]; if(e>mx)mx=e; } winmax[b2]=mx; }
            // ── pass B: 디처프 → 패킷. POOL 에 있는 채널은 passA baseband 재사용(재채널라이즈 생략) ──
            std::vector<std::vector<Pkt>> perT(NT);
            auto passB=[&](int t,size_t i0,size_t i1){ for(size_t i=i0;i<i1;i++){
                cd* bb;
                if(i<(size_t)POOL) bb=pool[i].data();
                else { bb=bbs[t].data(); channelize(spec,nblk,L,M,H,Hm,offs[i],sr,ny,nbb,r,mask.data(),pi,tbs[t],ys[t],bb); }
                demod_channel(bb,nbb,chs[i],t0,CH,R,winmax.data(),&Emat[i*nsym_blk],perT[t]); } };
            { std::vector<std::thread> th; size_t per=(NSC+NT-1)/NT;
              for(int t=0;t<NT;t++){ size_t i0=t*per,i1=std::min(NSC,i0+per); if(i0>=i1) break; th.emplace_back(passB,t,i0,i1); }
              for(auto& x:th) x.join(); }
            std::vector<Pkt> pkts; for(auto& pv:perT) for(auto& p:pv) pkts.push_back(std::move(p));
            dedup(pkts); dg_win++; dg_pk+=(long)pkts.size();

            // 창 overlap: 코어 C 만큼 전진 → 마지막 (WIN-C)=P+Q+H 샘플을 앞으로 당긴다 (연속성·t0 정합)
            size_t carry=(size_t)(WIN-C);
            if(fill>=carry){ std::memmove(win.data(), win.data()+(fill-carry), carry*sizeof(cd)); fill=carry; }
            else fill=0;
            { std::lock_guard<std::mutex> lk(agg_mx); aggregate_links(pkts,rate,snap,false); }
            next_scan=steady_s()+SCAN_S;
            dg_ms+=now_ms()-wt0;
        }

        { int64_t nw=now_ms(); if(nw-dg_t>=10000){
            auto lk=tracker.snapshot(); auto cs=tracker.candidates();
            double el=(nw-dg_t)/1000.0;
            bewe_log_push(0,"ELRS[%d] diag: win=%ld(%.0fms) track=%ld hops(ddc %.0f%% demod %.0f%% drop %ld) lag_skip=%ld pkts=%ld crc_ok=%ld links=%zu locked=%zu\n",
                ch_idx,dg_win,dg_win?(double)dg_ms/dg_win:0.0,dg_hop.load(),dg_trk*100.0/el,dg_dem_us.load()/1e4/el,dg_drop.load(),
                dg_skip,dg_pk.load(),dg_ok.load(),cs.size(),lk.size());
            dg_t=nw; dg_win=dg_skip=dg_ms=0; dg_pk=0; dg_ok=0; dg_hop=0; dg_drop=0; dg_dem_us=0; dg_trk=0; } }
    }
    { std::lock_guard<std::mutex> lk(jmx); jstop=true; } jcv.notify_one(); demod_thr.join();
    bewe_fftw_destroy(pf); bewe_fftw_destroy(pi); fftwf_free(xin); fftwf_free(spec);
    for(int t=0;t<NT;t++){ fftwf_free(tbs[t]); fftwf_free(ys[t]); fftwf_free(xins[t]); }
    if(!worker_stop_req(ch_idx)) worker_natural_exit(v, ch_idx);
    bewe_log_push(0,"ELRS[%d] stop\n",ch_idx);
}

} // namespace elrs_mod
