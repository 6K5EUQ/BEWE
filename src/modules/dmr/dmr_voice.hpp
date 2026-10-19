#pragma once
// ── DMR 음성 디코더 (BEWE 자체 구현) ─────────────────────────────────────────
// FM 판별기 샘플 → RRC 정합필터 → SYNC 소프트 상관 포착 → TDMA 타임슬롯 고정 추적
// → CACH(TACT)·EMB → AMBE+2 프레임 3개/버스트 → mbelib 합성 → PCM 콜백.
//
// dsd-fme(dmr_bs.c·dsd_frame_sync.c·dsd_symbol.c) 의 흐름을 참고하되 다음을 바꿨다:
//  · SYNC: 하드판정 24심볼 완전일치 → 소프트 상관(정규화) + 허용 불일치. 극성 무관.
//  · 타이밍: 프리런(심볼당 정수 10샘플) → 매 SYNC 버스트마다 상관 피크로 소수점 재정렬.
//  · 레벨: SYNC 포착 때만 갱신 → SYNC 24심볼 최소자승(이득·DC) 으로 버스트마다 갱신.
//  · 슬롯: TACT 실패 시 슬롯 교번으로 추정 (TDMA 는 엄격 교번).
#include <cstdint>
#include <cmath>
#include <cstring>
#include <functional>
#include <vector>
extern "C" {
#include "mbelib.h"
}
#include "dmr_ambe.hpp"
#include "dmr_sync.hpp"
#include "dmr_fec.hpp"

namespace dmr {

class DmrVoice {
public:
    struct Frame {
        int     slot;        // 0/1
        int     vc;          // 슈퍼프레임 위치 0=A..5=F
        int     errs2;       // AMBE FEC 정정 비트수 (C0+C1)
        bool    erased;      // 품질 미달로 소거(합성은 직전 파라미터 반복)
        int     enc;         // 1 암호(PI 헤더 또는 LC 서비스옵션 PRIV) / 0 평문 / -1 미상(헤더 못 봄)
        int64_t pos;         // 버스트 끝 샘플 위치 (입력 기준)
        const float* pcm;    // 160 @ 8 kHz (mbelib 스케일)
        char    ambe_d[49];
    };
    std::function<void(const Frame&)> on_frame;
    // Embedded LC (음성 B–E 조각 4개) 복원 성공 시: 슬롯 0/1, LC 9바이트 (FLCO·FID·SVC·DST·SRC)
    std::function<void(int, const uint8_t*)> on_elc;

    // 튜닝 파라미터 (하니스 비교용으로 노출)
    float thr_acq  = 0.85f;   // 포착: 정규화 상관 하한
    int   mis_acq  = 1;       // 포착: 하드 불일치 상한
    float thr_cf   = 0.80f;   // 확정(2번째 SYNC)·새 통화 A
    int   mis_cf   = 2;
    float thr_trk  = 0.70f;   // 추적: 예상 위치 SYNC
    int   mis_trk  = 3;
    int   max_miss = 14;      // SYNC 없는 타임슬롯 연속 → 동기 해제
    float lev_a    = 0.5f;    // 레벨 평활 (새 측정 비중)
    bool  flywheel = true;    // A 위치 SYNC 놓쳐도 다음 슈퍼프레임 1회 계속
    int   chase_l  = 5;       // AMBE 소프트 FEC: Chase 뒤집기 비트수 (0 = mbelib 경판정과 동일)
    int   c0_ext   = 1;       // C0 확장 패리티 비트 사용
    double rrc_beta = 0.2;    // 정합필터 롤오프 (configure 전에 설정)
    int   burst_erase = 5;    // 버스트(3프레임) 정정비트 합 ≥ 이 값이면 소거

    void configure(double fs){
        fs_ = fs; sps_ = fs/4800.0;
        ring_.assign(RING, 0.f);
        for(int k=0;k<24;k++) soff_[k]=(int)lround((23-k)*sps_);
        // RRC 정합필터 β=0.2 (DMR 송신필터와 동일), ±4 심볼, DC 이득 1
        int half = (int)lround(4.0*sps_); h_.assign(2*half+1, 0.f);
        double sum=0;
        for(int i=-half;i<=half;i++){
            double t=i/sps_, b=rrc_beta, v;
            if(fabs(t)<1e-9) v=1-b+4*b/M_PI;
            else if(fabs(fabs(4*b*t)-1)<1e-9) v=b/sqrt(2.0)*((1+2/M_PI)*sin(M_PI/(4*b))+(1-2/M_PI)*cos(M_PI/(4*b)));
            else v=(sin(M_PI*t*(1-b))+4*b*t*cos(M_PI*t*(1+b)))/(M_PI*t*(1-(4*b*t)*(4*b*t)));
            h_[i+half]=(float)v; sum+=v;
        }
        for(float& x : h_) x=(float)(x/sum);
        hx_.assign(2*h_.size(), 0.f);
        for(int p=0;p<4;p++){ int8_t s[24]; sync_to_syms(SYNC_PATTERNS[BASE[p]].bits48, s);
            for(int k=0;k<24;k++) pat_[p][k] = s[k]>0 ? 1 : -1; }
        reset();
    }
    void reset(){
        std::fill(ring_.begin(), ring_.end(), 0.f);
        std::fill(hx_.begin(), hx_.end(), 0.f); hp_=0;
        n_=0; locked_=false; cand_=false;
        vc_[0]=vc_[1]=-1; miss_sf_[0]=miss_sf_[1]=0;
        nsync_=0; pend_.clear();
        enc_[0]=enc_[1]=-1; pi_[0]=pi_[1]=false;
        elc_mask_[0]=elc_mask_[1]=0;
        for(int s=0;s<2;s++) mbe_initMbeParms(&mp_[s][0], &mp_[s][1], &mp_[s][2]);
    }

    void feed(float x){
        // RRC 정합필터 (이중 버퍼: 연속 구간으로 내적)
        const int N=(int)h_.size();
        hx_[hp_] = hx_[hp_+N] = x;
        hp_ = (hp_+1)%N;
        const float* w = &hx_[hp_];          // 가장 오래된 → 최신
        float acc=0; for(int k=0;k<N;k++) acc += h_[k]*w[k];
        ring_[n_ & (RING-1)] = acc;
        n_++;
        if(!locked_) search();
        while(locked_ && (double)n_ > t0_ + 143.0*sps_ + 4.0) timeslot();
    }

private:
    static constexpr int RING = 8192;
    static constexpr int BASE[4] = {0, 2, 5, 7};   // BS_VOICE, MS_VOICE, DIR_V_TS1, DIR_V_TS2 (DATA = 부호반전)
    double fs_=48000, sps_=10;
    std::vector<float> ring_;
    std::vector<float> h_, hx_; int hp_=0;
    int64_t n_=0;
    int8_t pat_[4][24];
    int    soff_[24];

    // 포착 후보
    bool cand_=false; int cand_p_=0; float cand_nc_=0; int64_t cand_n_=0;
    // 동기 상태
    bool   locked_=false;
    int    fam_=0;            // 0=BS(CACH 있음) 1=MS/Direct
    double t0_=0;             // 다음 처리할 타임슬롯의 CACH 첫 심볼 시각(샘플)
    float  la_=1, lc_=0;      // 레벨: 외곽(±3) 진폭, DC
    int    next_slot_=0;      // 다음 타임슬롯 슬롯 예측
    int    miss_ts_=0;
    int    vc_[2];            // 슬롯별 슈퍼프레임 위치 (-1 없음, 0=A..5=F)
    int    pol_=1;            // 판별기 극성 (+1 정상 / -1 반전). 동기 해제돼도 유지
    int    good_=0, bad_=0, inv_=0, vgood_=0;
    bool   pol_ok_=false;     // 극성 확인됨 → 음성 방출 허용
    int    nsync_=0;          // 이번 동기에서 SYNC 확인 횟수 (≥2 = 확정, 잡음 오포착 배제)
    struct Pend { int slot, vc; int64_t pos; float z[144]; };
    std::vector<Pend> pend_;  // 확정 전 음성 버스트 (확정 시 순서대로 합성, 해제 시 폐기)
    int    miss_sf_[2];
    mbe_parms mp_[2][3];

    float at(double t) const {             // 선형보간 (t 는 절대 샘플 시각)
        int64_t i = (int64_t)floor(t); float f = (float)(t - (double)i);
        float a = ring_[i & (RING-1)], b = ring_[(i+1) & (RING-1)];
        return a + (b-a)*f;
    }
    // t_last = SYNC 마지막 심볼 시각. 반환 정규화 상관(부호 = voice+/data-), a/c/mis 출력
    float fit(double t_last, int p, float& a, float& c, int& mis) const {
        float v[24], m=0;
        for(int k=0;k<24;k++){ v[k]=at(t_last-(23-k)*sps_); m+=v[k]; }
        m/=24.f;
        float dot=0, ab=0; int sp=0;
        for(int k=0;k<24;k++){ float d=v[k]-m; dot+=pat_[p][k]*d; ab+=fabsf(d); sp+=pat_[p][k]; }
        float nc = ab>0 ? dot/ab : 0;
        int sg = nc>=0 ? 1 : -1; mis=0;
        for(int k=0;k<24;k++) if(((v[k]-m)>=0 ? 1 : -1) != sg*pat_[p][k]) mis++;
        // 최소자승: v = a*sg*pat + c
        float S=(float)sp*sg, sy=0; for(int k=0;k<24;k++) sy+=sg*pat_[p][k]*v[k];
        float den = 24.f - S*S/24.f;
        a = den>0 ? (sy - S*m)/den : 0;
        c = m - a*S/24.f;
        return nc;
    }

    void search(){
        if(n_ < (int64_t)(24*sps_)+2) return;
        double t = (double)(n_-1);
        // 빠른 1차 판정: 정수 샘플 위치 상관만 (보간·최소자승은 통과 후보만)
        float v[24], m=0;
        for(int k=0;k<24;k++){ v[k]=ring_[(n_-1-soff_[k]) & (RING-1)]; m+=v[k]; }
        m*=1.f/24.f;
        float ab=0; for(int k=0;k<24;k++){ v[k]-=m; ab+=fabsf(v[k]); }
        int bp=-1; float bnc=0;
        if(ab>0) for(int p=0;p<4;p++){
            float dot=0; for(int k=0;k<24;k++) dot+=pat_[p][k]*v[k];
            float nc=dot/ab;
            if(fabsf(nc)<thr_acq || fabsf(nc)<=fabsf(bnc)) continue;
            float a,c; int mis; fit(t,p,a,c,mis);
            if(mis<=mis_acq){ bnc=nc; bp=p; }
        }
        if(bp>=0 && (!cand_ || fabsf(bnc)>fabsf(cand_nc_))){
            cand_=true; cand_p_=bp; cand_nc_=bnc; cand_n_=n_-1;
        }
        if(cand_ && n_-1-cand_n_ >= 3){          // 피크 확정 → 소수점 보정 후 고정
            cand_=false;
            double tp = refine((double)cand_n_, cand_p_);
            fam_ = cand_p_==0 ? 0 : 1;
            t0_ = tp - 89.0*sps_;
            float a,c; int mis; fit(tp,cand_p_,a,c,mis); la_=a; lc_=c;
            locked_=true; miss_ts_=0; nsync_=0; pend_.clear();
            if(fam_==1) next_slot_ = (cand_p_==3) ? 1 : 0;
        }
    }
    // SYNC 진폭(최소자승 a) 이 최대인 시각 = 심볼 중심. ±w 정수 탐색 후 포물선 소수점.
    float amp(double t, int p) const { float a,c; int mis; fit(t,p,a,c,mis); return a; }
    double refine(double t, int p, int w=4) const {
        int bd=0; float ba=-1e30f;
        for(int d=-w; d<=w; d++){ float a=amp(t+d,p); if(a>ba){ ba=a; bd=d; } }
        float y0=amp(t+bd-1,p), y1=ba, y2=amp(t+bd+1,p);
        float den = y0 - 2*y1 + y2;
        double f = (den<0) ? 0.5*(y0-y2)/den : 0.0;
        if(f>1) f=1; if(f<-1) f=-1;
        return t + bd + f;
    }

    static bool hamming74(uint8_t* b){        // TACT: H 행 = {1110100, 0111010, 1101001}
        static const uint8_t H[3][7]={{1,1,1,0,1,0,0},{0,1,1,1,0,1,0},{1,1,0,1,0,0,1}};
        int s=0; for(int r=0;r<3;r++){ int x=0; for(int i=0;i<7;i++) x^=b[i]&H[r][i]; s=(s<<1)|x; }
        if(!s) return true;
        for(int i=0;i<7;i++) if(((H[0][i]<<2)|(H[1][i]<<1)|H[2][i])==s){ b[i]^=1; return true; }
        return false;
    }
    int slice(float y, float a, float c) const {
        float z=(y-c)/a;
        if(z>=0) return z>2.f/3.f ? 1 : 0;      // +3→01, +1→00
        return z<-2.f/3.f ? 3 : 2;              // -1→10, -3→11
    }

    void timeslot(){
        // ① 슬롯: CACH TACT (예측 타이밍·레벨). 실패 시 교번 예측.
        int slot = next_slot_;
        if(fam_==0){
            static const int CI[24]={0,7,8,9,1,10,11,12,2,13,14,15,3,16,4,17,18,19,5,20,21,22,6,23};
            uint8_t cach[24];
            for(int i=0;i<12;i++){ int d=slice(at(t0_+i*sps_), la_*pol_, lc_);
                cach[CI[2*i]]=(d>>1)&1; cach[CI[2*i+1]]=d&1; }
            uint8_t tb[7]; for(int i=0;i<7;i++) tb[i]=cach[i];
            if(hamming74(tb)) slot = tb[1];
        }
        // ② 예상 SYNC 위치에서 정렬 + 판정. 음성 B–F 자리(SYNC 없어야 정상)는 엄격 기준.
        bool strict = vc_[slot]>=0 && vc_[slot]<5;       // 음성 B–F 자리: SYNC 없어야 정상
        float thr = strict ? thr_acq : nsync_<2 ? thr_cf : thr_trk;
        int  mmax = strict ? mis_acq : nsync_<2 ? mis_cf : mis_trk;
        double ts = t0_ + 89.0*sps_;
        int pbeg = fam_==0 ? 0 : 1, pend = fam_==0 ? 1 : 4;
        float best=0; int bp=-1;
        for(int p=pbeg;p<pend;p++) for(int d=-2; d<=2; d++){
            float a,c; int mis; float nc=fit(ts+d,p,a,c,mis);
            if(fabsf(nc)>fabsf(best)){ best=nc; bp=p; }
        }
        bool sync=false, voice=false; float a=la_, c=lc_;
        if(bp>=0){
            double tr = refine(ts,bp,3);
            float aa,cc; int mis; float nc=fit(tr,bp,aa,cc,mis);
            bool ok = fabsf(nc)>=thr && mis<=mmax && aa>0;
            if(ok && nc*pol_>0 && vc_[slot]<0 && !(fabsf(nc)>=thr_cf && mis<=mis_cf)) ok=false;   // 새 통화 A 는 확정 기준
            if(ok){
                sync=true; voice = nc*pol_>0;
                t0_ += tr - ts;
                a=aa; c=cc; la_ += lev_a*(aa-la_); lc_ += lev_a*(cc-lc_);
                if(fam_==1){ if(bp==2) slot=0; else if(bp==3) slot=1; }
            }
        }
        next_slot_ = slot^1;
        // ③ 정규화 심볼 (±1 = 외곽 ±3, ±1/3 = 내곽 ±1)
        float z[144];
        for(int k=0;k<144;k++) z[k]=pol_*(at(t0_+k*sps_)-c)/a;
        if(sync && polarity(z, voice)){ next_slot_=slot^1; t0_ += 144.0*sps_; return; }
        if(sync && !voice) header(slot, z);

        // ④ 슈퍼프레임 진행
        int& vc = vc_[slot];
        bool dec = false;
        if(sync && voice){ if(vc<0) newcall(slot); vc=0; miss_sf_[slot]=0; dec=true; }
        else if(sync && !voice){ vc=-1; }
        else if(vc>=0 && vc<5){ vc++; dec=true; }
        else if(vc==5){                                  // A 자리인데 SYNC 못 봄
            if(flywheel && miss_sf_[slot]==0){ miss_sf_[slot]=1; vc=0; dec=true; }
            else vc=-1;
        }
        int64_t pos = (int64_t)llround(t0_ + 144.0*sps_);
#ifdef DMRV_DEBUG
        for(int k=0;k<144;k++) fprintf(stderr,"%.3f%c",z[k],k==143?'\n':' ');
        fprintf(stderr,"# sync=%d voice=%d a=%.1f c=%.1f t0=%.2f slot=%d vc=%d dec=%d\n",sync,voice,a,c,t0_,slot,vc,dec);
#endif
        if(sync) nsync_++;
        if(dec){
            if(nsync_>=2 && pol_ok_) voice_burst(slot, vc, pos, z);
            else { Pend p; p.slot=slot; p.vc=vc; p.pos=pos; memcpy(p.z,z,sizeof z); pend_.push_back(p); }
        }
        if(nsync_>=2 && pol_ok_ && !pend_.empty()){
            for(const Pend& p : pend_) voice_burst(p.slot, p.vc, p.pos, p.z);
            pend_.clear();
        }

        // ⑤ 동기 유지
        if(sync) miss_ts_=0;
        else if(++miss_ts_ > max_miss){ locked_=false; vc_[0]=vc_[1]=-1; pend_.clear(); }
        t0_ += 144.0*sps_;
    }

    // ── 극성 판정: 데이터 버스트의 Slot Type(Golay 20,8) 이 깨끗이 풀리면 현재 극성 맞음.
    //    음성으로 본 SYNC 버스트가 반전 극성에서 Slot Type 이 풀리면 반전 증거. 반환 true = 극성 뒤집음.
    int slottype_dist(const float z[144], float sg) const {
        uint32_t cw=0;
        for(int k=0;k<10;k++){ int d=slice(sg*z[k<5 ? 61+k : 90+(k-5)],1.f,0.f); cw=(cw<<2)|(uint32_t)d; }
        uint8_t o; return golay20_8_decode(cw,o);
    }
    bool polarity(const float z[144], bool voice){
        if(!voice){ if(slottype_dist(z, 1.f)<=2) good_++; else bad_++; }
        else      { if(slottype_dist(z,-1.f)<=1) inv_++;  else vgood_++; }
        if((inv_>=2 && inv_>good_) || (bad_>=4 && good_==0)){
            pol_=-pol_; good_=bad_=inv_=vgood_=0; pol_ok_=false;
            vc_[0]=vc_[1]=-1; pend_.clear();
            return true;
        }
        if(good_>=1 || vgood_>=2) pol_ok_=true;
        return false;
    }

    // ── 데이터 버스트: PI 헤더 / Voice LC 헤더 / 종결 → 슬롯별 암호 여부 ──
    int    enc_[2]={-1,-1};
    bool   pi_[2]={false,false};
    void header(int slot, const float z[144]){
        uint8_t st;
        { uint32_t cw=0;
          for(int k=0;k<10;k++){ int d=slice(z[k<5 ? 61+k : 90+(k-5)],1.f,0.f); cw=(cw<<2)|(uint32_t)d; }
          if(golay20_8_decode(cw,st)>2) return; }
        int dt = st & 0xF;
        if(dt==2){ enc_[slot]=-1; pi_[slot]=false; return; }          // Terminator LC = 통화 끝
        if(dt!=0 && dt!=1) return;
        uint8_t info[196];
        for(int i=0;i<49;i++){ int d=slice(z[12+i],1.f,0.f); info[2*i]=(d>>1)&1; info[2*i+1]=d&1; }
        for(int i=0;i<49;i++){ int d=slice(z[95+i],1.f,0.f); info[98+2*i]=(d>>1)&1; info[98+2*i+1]=d&1; }
        uint8_t p96[96]; bptc196_96(info, p96);
        if(dt==0){                                                     // PI 헤더 (CRC 마스크 0x6969)
            uint16_t comp=crc16_ccitt(p96,80), stored=(uint16_t)bits_to_uint(p96+80,16);
            if((uint16_t)(comp^stored)==(uint16_t)~CRCM_PI) pi_[slot]=true;
        } else {                                                       // Voice LC 헤더 (RS(12,9) 마스크 0x96)
            uint8_t lc[12]; for(int i=0;i<12;i++) lc[i]=(uint8_t)bits_to_uint(p96+8*i,8);
            if(rs12_9_ok(lc,0x96)){ enc_[slot] = ((lc[2]&0x40) || pi_[slot]) ? 1 : 0; pi_[slot]=false; }
        }
    }

    void newcall(int s){ mbe_initMbeParms(&mp_[s][0], &mp_[s][1], &mp_[s][2]); }

    // ── AMBE 3600x2450 소프트 FEC ──
    // 비트 신뢰도: 부호비트 = |z|, 크기비트 = ||z|-2/3|. Chase-II: 최저신뢰 L 비트 뒤집기 조합마다
    // Golay(23,12) 경판정 → 수신 소프트값과 가장 가까운 코드워드 선택. L=0 이면 mbelib 경판정과 동일.
    struct Golay {
        int gen[12]; uint32_t corr[2048];
        Golay(){
            static const int G[12]={0x63a,0x31d,0x7b4,0x3da,0x1ed,0x6cc,0x366,0x1b3,0x6e3,0x54b,0x49f,0x475};
            for(int i=0;i<12;i++) gen[i]=G[i];
            for(int i=0;i<2048;i++) corr[i]=0;
            // 무게 ≤3 오류패턴 전수 → 신드롬표 (완전부호: 2048 신드롬 = 1+23+253+1771)
            for(int x=0;x<23;x++) for(int y=x;y<23;y++) for(int w=y;w<23;w++){
                uint32_t e=(1u<<x)|(1u<<y)|(1u<<w);
                corr[syn(e)]=e;                  // x==y==w 등 중복은 더 가벼운 패턴과 같은 신드롬
            }
            corr[0]=0;
            for(int x=0;x<23;x++) corr[syn(1u<<x)]=1u<<x;
            for(int x=0;x<23;x++) for(int y=x+1;y<23;y++) corr[syn((1u<<x)|(1u<<y))]=(1u<<x)|(1u<<y);
        }
        uint32_t ecc(uint32_t d12) const { uint32_t x=0; for(int i=0;i<12;i++) if(d12&(0x800u>>i)) x^=gen[i]; return x; }
        uint32_t syn(uint32_t r) const { return ecc(r>>11) ^ (r&0x7FF); }
        uint32_t dec(uint32_t r) const { return r ^ corr[syn(r)]; }
    };
    static const Golay& golay(){ static const Golay g; return g; }

    // r = 경판정 23비트(bit j = 위치 j), rel[j] = 신뢰도, ext/rext = 확장 패리티(-1 = 없음). 반환 코드워드.
    uint32_t chase23(uint32_t r, const float* rel, int ext, float rext) const {
        const Golay& g = golay();
        int idx[24]; int n=0;
        for(int j=0;j<23;j++) idx[n++]=j;
        // 최저신뢰 L 위치 (부분 선택정렬)
        int L = chase_l < 23 ? chase_l : 23;
        for(int a=0;a<L;a++){ int m=a; for(int b=a+1;b<n;b++) if(rel[idx[b]]<rel[idx[m]]) m=b; std::swap(idx[a],idx[m]); }
        uint32_t best=g.dec(r); float bm=1e30f;
        for(int pat=0; pat<(1<<L); pat++){
            uint32_t t=r; for(int a=0;a<L;a++) if(pat>>a&1) t^=1u<<idx[a];
            uint32_t c=g.dec(t);
            uint32_t df=c^r; float m=0;
            for(int j=0;j<23;j++) if(df>>j&1) m+=rel[j];
            if(ext>=0){ int pc=__builtin_popcount(c)&1; if(pc!=ext) m+=rext; }
            if(m<bm){ bm=m; best=c; }
        }
        return best;
    }

    // ── Embedded LC: 음성 B..E 버스트 가운데(심볼 70..85, EMB 사이) 32비트씩 모아 B 부터 E 까지 4조각 ──
    uint8_t elc_[2][128];
    int     elc_mask_[2]={0,0};
    void embedded(int slot, int vc, const float z[144]){
        if(vc<1 || vc>4) return;
        if(vc==1) elc_mask_[slot]=0;
        uint8_t* f = elc_[slot] + 32*(vc-1);
        for(int k=0;k<16;k++){ int d=slice(z[70+k],1.f,0.f); f[2*k]=(d>>1)&1; f[2*k+1]=d&1; }
        elc_mask_[slot] |= 1<<(vc-1);
        if(vc==4 && elc_mask_[slot]==0xF){
            uint8_t lc[9];
            if(embedded_lc_decode(elc_[slot], lc) && on_elc) on_elc(slot, lc);
            elc_mask_[slot]=0;
        }
    }

    void voice_burst(int slot, int vc, int64_t pos, const float z[144]){
        embedded(slot, vc, z);
        Frame o[3]; int er[3], er2[3], sum=0;
        for(int i=0;i<3;i++){
            // 프레임 i 의 36 심볼 위치
            int sy[36];
            for(int k=0;k<36;k++){
                if(i==0) sy[k]=12+k; else if(i==2) sy[k]=108+k;
                else sy[k] = k<18 ? 48+k : 90+(k-18);
            }
            char fr[4][24]; float rl[4][24]; memset(fr,0,sizeof fr); memset(rl,0,sizeof rl);
            for(int k=0;k<36;k++){
                float v=z[sy[k]]; int d=slice(v,1.f,0.f);
                fr[AMBE_rW[k]][AMBE_rX[k]] = (char)((d>>1)&1); rl[AMBE_rW[k]][AMBE_rX[k]] = fabsf(v);
                fr[AMBE_rY[k]][AMBE_rZ[k]] = (char)(d&1);      rl[AMBE_rY[k]][AMBE_rZ[k]] = fabsf(fabsf(v)-2.f/3.f);
            }
            o[i].slot=slot; o[i].pos=pos; o[i].vc=vc; o[i].enc=enc_[slot];
            // C0: 23비트 (fr[0][1..23]) + 확장 패리티 fr[0][0]
            uint32_t r0=0; float rel0[23];
            for(int j=0;j<23;j++){ r0|=(uint32_t)fr[0][j+1]<<j; rel0[j]=rl[0][j+1]; }
            uint32_t c0 = chase23(r0, rel0, c0_ext ? fr[0][0] : -1, rl[0][0]);
            er[i] = __builtin_popcount((c0^r0)>>11);
            for(int j=0;j<23;j++) fr[0][j+1]=(char)(c0>>j&1);
            mbe_demodulateAmbe3600x2450Data(fr);              // C0 데이터 → PN → C1 해제
            uint32_t r1=0; float rel1[23];
            for(int j=0;j<23;j++){ r1|=(uint32_t)fr[1][j]<<j; rel1[j]=rl[1][j]; }
            uint32_t c1 = chase23(r1, rel1, -1, 0);
            er2[i] = er[i] + __builtin_popcount((c1^r1)>>11);
            sum += er2[i];
            char* d=o[i].ambe_d;
            for(int j=23;j>11;j--) *d++=fr[0][j];
            for(int j=22;j>10;j--) *d++=(char)(c1>>j&1);
            for(int j=10;j>=0;j--) *d++=fr[2][j];
            for(int j=13;j>=0;j--) *d++=fr[3][j];
        }
        // 버스트 전체 정정수가 크면 보호 안 되는 C2/C3 도 깨졌을 공산 → 3프레임 모두 소거(직전 파라미터 반복)
        bool erase = sum >= burst_erase;
        for(int i=0;i<3;i++){
            int e=er[i], e2 = erase && er2[i]<4 ? 4 : er2[i];
            char es[128];
            mbe_processAmbe2450Dataf(pcm_, &e, &e2, es, o[i].ambe_d,
                                     &mp_[slot][0], &mp_[slot][1], &mp_[slot][2], 3);
            o[i].errs2=er2[i]; o[i].erased=erase; o[i].pcm=pcm_;
            if(on_frame) on_frame(o[i]);
        }
    }
    float pcm_[160];
};

} // namespace dmr
