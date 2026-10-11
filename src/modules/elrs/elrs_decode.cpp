// ── ELRS HOST 워커: 광대역 IQ ring 독립 탭 → 1초 창 누적 → ELRS 80채널 필터뱅크
//    (FFTW overlap-save) → 버스트 디처프(SF5) → CR_LI 해독 → CRC → SYNC UID4,5 +
//    블라인드 UID2,3 복구 → MAVLink 텔레메트리. 1초마다 링크 요약 1건 host_emit.
// 현재 333Full(SF5/BW812.5k/CR_LI_4_8/OTA13) 전용 — 유일하게 실기 검증된 레이트.
// demod_worker/오디오 ring 과 완전 분리. wifi_decode.cpp 구조 참조.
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
#include <cstring>

namespace elrs_mod {
using elrs_dsp::cd;

static int64_t now_ms(){
    return (int64_t)std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
}

// 333Full 링크 상수
static constexpr double BW = 812500.0;
static constexpr int    OS = 4;
static constexpr int    SF = 5;
static constexpr double FS_BB = BW*OS;           // 3.25 MHz baseband
static constexpr int    NPAY = 44;               // OTA13 심볼수
static constexpr int    NPRE = 12;
static constexpr int    RATE_IDX = 1;            // ELRS_RATES[1] = 333Full
static constexpr int    OTA = 13;
static constexpr double SLOT_S = 0.003003;
static constexpr double HOP_S = 4*SLOT_S;

// 한 버스트 = ch + 시각 + NPAY 심볼
struct Pkt { int ch; double t; int sym[NPAY]; };

// ── 블라인드 FHSS 트래커 (blind_fhss.BlindTracker 포팅) ──────────────────────
struct BlindTracker {
    std::map<std::pair<int,int>,int> sync_votes;   // (u4,u5) → count
    struct Link { int u2,u3,u4,u5; double q; int pos[80][3]; int poscnt[80]; };
    std::map<std::pair<int,int>,Link> links;

    static void build_seq(int u2,int u3,int u4,int u5,int* seq){
        elrs_dsp::build_sequence(elrs_dsp::uid_to_seed(u2,u3,u4,u5), seq);
    }
    static void pos_of(const int* seq, int pos[80][3], int* poscnt){
        for(int c=0;c<80;c++) poscnt[c]=0;
        for(int i=0;i<elrs_dsp::SEQ_LEN;i++){ int c=seq[i]; if(c>=0&&c<80&&poscnt[c]<3) pos[c][poscnt[c]++]=i; }
    }
    // (ms,ch) 홉 관측으로 한 (u4,u5) 의 UID2,3 brute. score/npk 반환.
    double recover(const std::vector<std::pair<double,int>>& pk, int u4,int u5,int& ru2,int& ru3){
        int npk=(int)pk.size(); if(!npk) return 0;
        int bestsc=-1, bestseed=0;
        int seq[elrs_dsp::SEQ_LEN], pos[80][3], pc[80];
        // 2^16 brute — coarse 단일위상. (운용 1Hz, 락 후엔 캐시되어 재호출 안 함)
        for(int seed16=0; seed16<65536; seed16++){
            int u2=seed16>>8, u3=seed16&0xFF;
            build_seq(u2,u3,u4,u5,seq); pos_of(seq,pos,pc);
            // 단일위상 match 히스토그램 최대
            static thread_local int hist[elrs_dsp::SEQ_LEN];
            memset(hist,0,sizeof(hist));
            int mx=0;
            for(auto& p : pk){ int ch=p.second; if(ch<0||ch>=80) continue;
                long k=(long)floor(p.first/1000.0/HOP_S);
                for(int q=0;q<pc[ch];q++){ long dd=(((long)pos[ch][q]-k)%elrs_dsp::SEQ_LEN+elrs_dsp::SEQ_LEN)%elrs_dsp::SEQ_LEN;
                    if(++hist[dd]>mx) mx=hist[dd]; }
            }
            if(mx>bestsc){ bestsc=mx; bestseed=seed16; }
        }
        ru2=bestseed>>8; ru3=bestseed&0xFF;
        return npk ? (double)bestsc/npk : 0.0;
    }
    void add_sync(int u4,int u5){ sync_votes[{u4,u5}]++; }
    void update(const std::vector<std::pair<double,int>>& pk){
        if((int)pk.size() < 150) return;
        for(auto& sv : sync_votes){
            auto key=sv.first; if(links.count(key)) continue;
            int u4=key.first,u5=key.second,u2,u3;
            double q=recover(pk,u4,u5,u2,u3);
            if(q>=0.70){ Link L; L.u2=u2;L.u3=u3;L.u4=u4;L.u5=u5;L.q=q;
                int seq[elrs_dsp::SEQ_LEN]; build_seq(u2,u3,u4,u5,seq); pos_of(seq,L.pos,L.poscnt);
                links[key]=L; }
        }
    }
    const Link* primary() const { return links.empty()? nullptr : &links.begin()->second; }
};

// ── MAVLink2 재조립 (live_decode.feed_mav 포팅) ─────────────────────────────
struct MavReasm {
    std::vector<uint8_t> buf; size_t pos=0;
    ElrsRecord* rec=nullptr;
    void feed(const uint8_t* p, int plen){
        // DATA-DL payload = buf[1 .. plen-3]
        for(int i=1;i<plen-2;i++) buf.push_back(p[i]);
        int n=(int)buf.size();
        while((int)pos+2<=n){
            if(buf[pos]!=0xFD){ pos++; continue; }
            int ln=buf[pos+1]; int end=(int)pos+12+ln;
            if(end>n) break;
            int base=(int)pos+10;
            int msgid=buf[pos+7]|(buf[pos+8]<<8)|(buf[pos+9]<<16);
            auto rd_i32=[&](int o){ int32_t x; memcpy(&x,&buf[o],4); return x; };
            auto rd_f  =[&](int o){ float x; memcpy(&x,&buf[o],4); return x; };
            auto rd_i16=[&](int o){ int16_t x; memcpy(&x,&buf[o],2); return x; };
            auto rd_u16=[&](int o){ uint16_t x; memcpy(&x,&buf[o],2); return x; };
            if(msgid==24 && base+16<=n){                 // GPS_RAW_INT
                double la=rd_i32(base+8)/1e7, lo=rd_i32(base+12)/1e7;
                if(la>=-90&&la<=90&&lo>=-180&&lo<=180){ rec->has_pos=1; rec->lat=la; rec->lon=lo; }
            } else if(msgid==33 && base+20<=n){           // GLOBAL_POSITION_INT
                double la=rd_i32(base+4)/1e7, lo=rd_i32(base+8)/1e7; float al=rd_i32(base+12)/1000.f;
                if(la>=-90&&la<=90&&lo>=-180&&lo<=180){ rec->has_pos=1; rec->lat=la; rec->lon=lo; rec->alt=al; }
            } else if(msgid==30 && base+16<=n){           // ATTITUDE: time(4) roll pitch yaw
                float ro=rd_f(base+4),pi=rd_f(base+8),ya=rd_f(base+12);
                if(fabsf(ro)<=3.2f&&fabsf(pi)<=3.2f&&fabsf(ya)<=3.2f){ rec->has_att=1; rec->roll=ro; rec->pitch=pi; rec->yaw=ya; }
            } else if(msgid==1 && base+16<=n){            // SYS_STATUS: volt(u16@14) cur(s16@16)
                float vo=rd_u16(base+14)/1000.f, cu=rd_i16(base+16)/100.f;
                if(vo>=0&&vo<=60&&cu>=-300&&cu<=300){ rec->has_bat=1; rec->volt=vo; rec->cur=cu; }
            }
            pos=end;
        }
    }
};

// ── 채널라이저(overlap-save FFT 필터뱅크) 1채널 추출 (elrs_demod_r.channelize 포팅) ──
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
        double ph=-2*M_PI*(double)k0*(double)(j*H-L/4)/L;
        float cr=cos(ph), ci=sin(ph);
        for(long n=0;n<Hm;n++){ float a=tb[M/4+n][0],b=tb[M/4+n][1];
            y[j*Hm+n][0]=a*cr-b*ci; y[j*Hm+n][1]=a*ci+b*cr; }
    }
    for(long j=0;j<nbb;j++){ double sp=j*r/FS_BB; long i0=(long)sp; double fr=sp-i0;
        if(i0+1>=ny) bb[j]=cd(0,0);
        else bb[j]=cd(y[i0][0]*(1-fr)+y[i0+1][0]*fr, y[i0][1]*(1-fr)+y[i0+1][1]*fr); }
}

// ── 1채널 baseband 버스트 디처프 (elrs_demod_r.demod_channel 축약: SF5 전용, win 생략) ──
static void demod_channel(const cd* bb, long nbb, int ch, double t0,
                          const elrs_dsp::Chirp& chp, const double* win, std::vector<Pkt>& out){
    const int NSYM=chp.NSYM, N=chp.N;
    long nsym_blk=nbb/NSYM;
    if(nsym_blk<NPRE+NPAY+10) return;
    std::vector<double> pw(nsym_blk), tmp(nsym_blk); double pmax=0;
    for(long b=0;b<nsym_blk;b++){ double e=0; for(int k=0;k<NSYM;k++){ const cd& v=bb[b*NSYM+k]; e+=std::norm(v); }
        pw[b]=tmp[b]=e; if(e>pmax)pmax=e; }
    std::nth_element(tmp.begin(),tmp.begin()+nsym_blk/10,tmp.end());
    double thr=tmp[nsym_blk/10]*3.0; if(thr<pmax*1e-6) thr=pmax*1e-6;
    const long WLEN=NSYM*(NPRE+NPAY+24);
    std::vector<cd> dw(WLEN);
    auto derot=[&](const cd* src,long n,double df){ cd ph(1,0), w=std::exp(cd(0,-2*M_PI*df/FS_BB));
        for(long j=0;j<n;j++){ dw[j]=src[j]*ph; ph*=w; if((j&1023)==1023) ph/=std::abs(ph); } };
    auto pre_q=[&](long st,int& bin)->double{ double q=0; int b0=-1;
        for(int k=0;k<8;k++){ double sn; int bk=chp.dechirp(&dw[st+k*NSYM],chp.up.data(),&sn);
            if(k==0)b0=bk; else if(bk!=b0) return 0; q+=sn; } bin=b0; return q; };
    long maxblk=nsym_blk-(NPRE+NPAY+10);
    for(long b=0;b<maxblk; ){
        if(pw[b]<thr){ b++; continue; }
        if(win && pw[b]<win[b]*0.5){ b++; continue; }
        long base=b*NSYM-2*NSYM; if(base<0) base=0;
        long wlen=WLEN; if(base+wlen>nbb) wlen=nbb-base;
        { int bk[4],cnt=0; double sn;
          for(int k=0;k<4;k++){ bk[k]=chp.dechirp(&bb[b*NSYM+k*NSYM],chp.up.data(),&sn); if(sn<6) bk[k]=-1-k; }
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
          for(double df=-12.5e3; df<=12.5e3; df+=2.5e3){ derot(bb+base,wlen,df);
            for(long st=st1-2; st<=st1+2 && st+NSYM*8<wlen; st++){ if(st<0) continue; int b0=0; double q=pre_q(st,b0);
                if(q>bestq){ bestq=q; bestdf=df; found=st; bup=b0; } } } }
        derot(bb+base,wlen,bestdf);
        int bdn=-1; double sbest=0;
        for(int k=4;k<26;k++){ long p0=found+(long)k*NSYM; if(p0+2*NSYM>wlen) break;
            double s1,s2; int d1=chp.dechirp(&dw[p0],chp.dn.data(),&s1), d2=chp.dechirp(&dw[p0+NSYM],chp.dn.data(),&s2);
            if(d1==d2 && std::min(s1,s2)>sbest){ sbest=std::min(s1,s2); bdn=d1; } }
        if(bdn<0||sbest<6){ b++; continue; }
        double d=(double)(((bup-bdn)%N+N)%N), tau=0; long grid=0; int kd=-1; sbest=0;
        for(int cI=0;cI<2;cI++){ double tc=d/2-cI*N/2.0; long gc=found-lround(tc*OS); while(gc<0) gc+=NSYM;
            for(int k=4;k<26;k++){ long p0=gc+(long)k*NSYM; if(p0+2*NSYM>wlen) break;
                double s1,s2; chp.dechirp(&dw[p0],chp.dn.data(),&s1); chp.dechirp(&dw[p0+NSYM],chp.dn.data(),&s2);
                if(std::min(s1,s2)>sbest){ sbest=std::min(s1,s2); kd=k; grid=gc; tau=tc; } } }
        double nu=fmod(bup-tau+1.5*N,N)-N/2.0, nfr=nu-floor(nu);
        if(nfr!=0){ bestdf+=nfr*BW/N; nu-=nfr; derot(bb+base,wlen,bestdf); }
        std::vector<int> hist(N,0);
        for(int k=0;k<kd-4;k++){ double sn; int bk=chp.dechirp(&dw[grid+k*NSYM],chp.up.data(),&sn); if(sn>6) hist[bk]++; }
        int prebin=0; for(int k=1;k<N;k++) if(hist[k]>hist[prebin]) prebin=k;
        long ds=grid+(long)((kd+2.25)*NSYM);
        if(kd<0||ds+NSYM*NPAY>wlen){ b++; continue; }
        Pkt p; p.ch=ch; p.t=t0+(double)(base+grid)/FS_BB;
        for(int s=0;s<NPAY;s++){ int bn=chp.dechirp(&dw[ds+s*NSYM],chp.up.data(),nullptr);
            p.sym[s]=((bn-prebin)%N+N)%N; }
        out.push_back(p);
        b=(base+ds+(long)(NPAY*NSYM))/NSYM+1;
    }
}

void worker(FFTViewer& v, int ch_idx){
    Channel& ch = v.channels[ch_idx];
    uint32_t msr = v.header.sample_rate;
    const float inv_scale=1.0f/v.hw.iq_scale;
    double cf = (double)v.live_cf_hz.load(std::memory_order_acquire);

    // ELRS 수신엔 광대역이 필요. SR 이 1채널 폭(812.5k)에도 못 미치면 디코드 불가.
    if((double)msr < BW){ bewe_log_push(0,"ELRS[%d] SR %u < %.0f — abort\n",ch_idx,msr,BW);
        if(!worker_stop_req(ch_idx)) worker_natural_exit(v, ch_idx); return; }

    elrs_dsp::Chirp chp; chp.init(SF, OS);
    elrs_dsp::CrLi crli; crli.build(SF, 8, OTA);
    elrs_dsp::Crc16 crc; crc.init(0x3D65);

    // 채널라이저 파라미터 (elrs_demod_r main 포팅)
    double sr=(double)msr;
    long L=1; while(L<sr*0.002) L<<=1; if(L<1024) L=1024;
    long M=1; while(M<L && sr*M/L<2.4e6) M<<=1;
    double r=sr*M/L; long H=L/2, Hm=M/2;
    double half=sr/2-BW/2;
    // 대역 안 채널 목록 (alias 미사용 — a0)
    std::vector<int> chs; std::vector<double> offs;
    for(int c=0;c<elrs_dsp::FC_N;c++){ double off=elrs_dsp::channel_hz(c)-cf;
        if(fabs(off)>half) continue; chs.push_back(c); offs.push_back(off); }
    if(chs.empty()){ bewe_log_push(0,"ELRS[%d] no channel in band (cf=%.3f MHz, SR=%u)\n",ch_idx,cf/1e6,msr);
        if(!worker_stop_req(ch_idx)) worker_natural_exit(v, ch_idx); return; }
    // raised-cosine 마스크
    const double CH_PASS=600e3, CH_STOP=750e3;
    std::vector<float> mask(M);
    for(long m=0;m<M;m++){ long mm=m<M/2?m:m-M; double f=fabs(mm*sr/L);
        double val = f<=CH_PASS?1.0 : f>=CH_STOP?0.0 : 0.5*(1+cos(M_PI*(f-CH_PASS)/(CH_STOP-CH_PASS)));
        mask[m]=(float)(val/L); }

    // 1초 창 (core) + look-back/ahead
    double SEG_S=1.0;
    long C=((long)(SEG_S*sr)/H+1)*H, P=H, Q=((long)(0.005*sr)/H+1)*H;
    long K=P+C+Q, nblk=K/H, ny=nblk*Hm, nbb=(long)(ny*FS_BB/r);

    fftwf_complex* xin=fftwf_alloc_complex(K+H);
    fftwf_complex* spec=fftwf_alloc_complex((size_t)L*nblk);
    fftwf_plan pf=fftwf_plan_dft_1d(L,xin,spec,FFTW_FORWARD,FFTW_ESTIMATE);
    fftwf_complex* tb=fftwf_alloc_complex(M);
    fftwf_plan pi=fftwf_plan_dft_1d(M,tb,tb,FFTW_BACKWARD,FFTW_ESTIMATE);
    fftwf_complex* y=fftwf_alloc_complex(ny);
    std::vector<cd> bb(nbb);

    BlindTracker tracker;
    std::unordered_map<int,MavReasm> mav;   // (u4<<8|u5) → reassembler

    bewe_log_push(0,"ELRS[%d] start: cf=%.3f MHz SR=%u  L=%ld M=%ld r=%.0f  %zu channels  333Full/SF5\n",
        ch_idx, cf/1e6, msr, L, M, r, chs.size());

    // IQ 창 누적 버퍼
    std::vector<cd> win(K+H); size_t fill=0; double win_t0=0; bool have_base=false;
    const size_t MAX_LAG = ring_max_lag(msr, v.hw.burst_samples);
    std::atomic<size_t>& my_rp = worker_rp(ch_idx);
    my_rp.store(v.ring_wp.load());
    uint64_t sample_ctr=0;   // 워커 시작 후 소비 샘플수 (시각 기준)

    bool hold_prev=false;
    while(!worker_stop_req(ch_idx) && !v.sdr_stream_error.load() && ch.filter_active){
        bool hold = ch.dem_paused.load(std::memory_order_relaxed);
        if(hold!=hold_prev){ bewe_mod_host_ch_hold(ch_idx, hold);
            if(hold){ fill=0; have_base=false; } hold_prev=hold; }
        if(hold){ my_rp.store(v.ring_wp.load(std::memory_order_acquire),std::memory_order_release);
            std::this_thread::sleep_for(std::chrono::milliseconds(50)); continue; }
        { uint64_t cur=v.live_cf_hz.load(std::memory_order_acquire);
          if((double)cur!=cf){ cf=(double)cur; fill=0; have_base=false;   // 재튠 → 채널 오프셋 재계산
              offs.clear(); chs.clear();
              for(int c=0;c<elrs_dsp::FC_N;c++){ double off=elrs_dsp::channel_hz(c)-cf;
                  if(fabs(off)>half) continue; chs.push_back(c); offs.push_back(off); } } }
        size_t wp=v.ring_wp.load(std::memory_order_acquire);
        size_t rp=my_rp.load(std::memory_order_relaxed);
        size_t lag=(wp-rp)&IQ_RING_MASK;
        if(lag>MAX_LAG){ size_t keep=ring_keep_after_lag(msr, v.hw.burst_samples);
            rp=(wp-keep)&IQ_RING_MASK; my_rp.store(rp,std::memory_order_release);
            fill=0; have_base=false; sample_ctr+=keep; lag=(wp-rp)&IQ_RING_MASK; }
        if(lag==0){ std::this_thread::sleep_for(std::chrono::milliseconds(5)); continue; }
        size_t avail=std::min<size_t>(lag, (size_t)(K+H)-fill);
        for(size_t s=0;s<avail;s++){ size_t pos=(rp+s)&IQ_RING_MASK;
            win[fill+s]=cd(v.ring[pos*2]*inv_scale, v.ring[pos*2+1]*inv_scale); }
        fill+=avail; my_rp.store((rp+avail)&IQ_RING_MASK,std::memory_order_release); sample_ctr+=avail;
        if(fill < (size_t)(K+H)){ continue; }   // 창 미완 — 더 모은다

        // ── 1초 창 처리 ──
        double t0=(double)(sample_ctr-(K+H)+P)/sr;   // bb[0] 절대시각 (look-back P 보정)
        for(long j=0;j<nblk;j++){
            for(long k=0;k<L;k++){ xin[k][0]=(float)win[j*H+k].real(); xin[k][1]=(float)win[j*H+k].imag(); }
            fftwf_execute_dft(pf,xin,spec+j*L);
        }
        std::vector<Pkt> pkts;
        for(size_t ci=0;ci<chs.size();ci++){
            channelize(spec,nblk,L,M,H,Hm,offs[ci],sr,ny,nbb,r,mask.data(),pi,tb,y,bb.data());
            std::vector<Pkt> cp;
            demod_channel(bb.data(),nbb,chs[ci],t0,chp,nullptr,cp);
            for(auto& p : cp) pkts.push_back(p);
        }
        // 창 overlap 유지: 끝 P+Q 샘플을 앞으로 당긴다
        size_t carry=(size_t)(P+Q);
        if(fill>=carry){ std::memmove(win.data(), win.data()+(fill-carry), carry*sizeof(cd)); fill=carry; }
        else fill=0;

        // ── 디코드: CR_LI → CRC → 타입/텔레메트리 ──
        ElrsRecord rec{}; rec.ch=ch_idx; rec.freq=(ch.s+ch.e)/2.0f; rec.rate_idx=RATE_IDX;
        std::vector<std::pair<double,int>> hopobs;   // (ms,ch)
        std::map<int,int> hopch;                     // 고유 홉 채널
        const int OTA_VER=4;
        uint8_t O[NPAY*SF], payload[OTA];
        for(auto& p : pkts){
            for(int s=0;s<NPAY;s++){ int g=elrs_dsp::gray_decode((p.sym[s]+chp.N-1)%chp.N);
                for(int k=0;k<SF;k++) O[s*SF+k]=(g>>k)&1; }
            bool par_ok=false;
            if(!crli.decode(O,payload,&par_ok)) continue;
            rec.crc_n++;
            int rx = payload[OTA-2] | (payload[OTA-1]<<8);
            int typ = payload[0]&3;
            bool crc_ok=false; int u4=0,u5=0;
            if(typ==2){   // SYNC: nonce 0, 자기 UID4,5 (payload[5],[6])
                int isync=((payload[5]<<8)|payload[6])^(OTA_VER<<8);
                if(crc.calc(payload,OTA-2,(uint16_t)isync)==rx){ crc_ok=true; u4=payload[5]; u5=payload[6]; }
            } else {      // RC/DATA/LINK: nonce brute (UID4,5 은 락된 링크 기준)
                const BlindTracker::Link* lk=tracker.primary();
                int bu4 = lk? lk->u4 : (tracker.sync_votes.empty()?0:tracker.sync_votes.begin()->first.first);
                int bu5 = lk? lk->u5 : (tracker.sync_votes.empty()?0:tracker.sync_votes.begin()->first.second);
                int INIT=((bu4<<8)|bu5)^(OTA_VER<<8); int hits=0,hn=-1;
                for(int n=0;n<256;n++) if(crc.calc(payload,OTA-2,(uint16_t)(INIT^n))==rx){ hits++; hn=n; }
                crc_ok = (hits==1); (void)hn; u4=bu4; u5=bu5;
            }
            if(crc_ok){ rec.crc_ok++;
                hopobs.push_back({p.t*1000.0, p.ch}); hopch[p.ch]=1;
                if(typ==2) tracker.add_sync(u4,u5);
                if(typ==1){   // DATA-DL → MAVLink
                    const BlindTracker::Link* lk=tracker.primary();
                    int key = lk? (lk->u4<<8|lk->u5) : (u4<<8|u5);
                    MavReasm& mr=mav[key]; mr.rec=&rec; mr.feed(payload,OTA);
                }
            }
        }
        rec.npkt=(uint16_t)hopobs.size();
        rec.nhop=(uint16_t)hopch.size();
        tracker.update(hopobs);
        const BlindTracker::Link* lk=tracker.primary();
        if(lk){ rec.locked=1; rec.uid2=lk->u2; rec.uid3=lk->u3; rec.uid4=lk->u4; rec.uid5=lk->u5;
            rec.lock_q=(uint16_t)(lk->q*1000); }
        else if(!tracker.sync_votes.empty()){ auto k=tracker.sync_votes.begin()->first;
            rec.uid4=k.first; rec.uid5=k.second; }

        if(rec.crc_n>0 || rec.npkt>0) host_emit(v, rec);
    }
    fftwf_destroy_plan(pf); fftwf_destroy_plan(pi);
    fftwf_free(xin); fftwf_free(spec); fftwf_free(tb); fftwf_free(y);
    if(!worker_stop_req(ch_idx)) worker_natural_exit(v, ch_idx);
    bewe_log_push(0,"ELRS[%d] stop\n",ch_idx);
}

} // namespace elrs_mod
