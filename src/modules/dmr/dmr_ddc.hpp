#pragma once
// ── DMR 채널 DDC 필터: 2단 선형위상 FIR 데시메이터 (복소 입력, 실수 탭) ─────────
// 1단: 입력 SR → fs1 (~96~144 kHz). 통과 = 채널 저지 끝까지 평탄, 저지 = fs1-저지끝 부터
//      (fs1 배수에서 접혀 들어오는 대역만 막는다). 70 dB.
// 2단: fs1 → out_sr (~48 kHz). 채널 필터: 통과 0.26·BW, 저지 0.42·BW (12.5k → 3.25/5.25 kHz). 60 dB.
//      폭은 녹음 IQ 잡음 주입 A/B 로 정함 — 넓히면(0.44/0.60 이상) 약신호 AMBE 오류가 기존 IIR 보다 나빠진다.
// Kaiser 창 sinc. 출력 샘플 때만 내적 (폴리페이즈와 같은 연산량), 8폭 벡터.
#include <cmath>
#include <cstdint>
#include <vector>
#include <algorithm>
#include <cstring>

namespace dmr {

class ChanDDC {
public:
    // msr: 입력 SR, bw_hz: 채널 폭. 반환 = 출력 SR (≈48 kHz, msr 의 정수분의 1)
    uint32_t configure(uint32_t msr, float bw_hz, double fp_r=0.26, double fst_r=0.42){
        long D = std::max(1L, std::lround((double)msr/48000.0));
        int d2;
        if(D < 4)            d2 = (int)D;              // 저속 입력: 한 단
        else if(D%3==0)      d2 = 3;
        else if(D%2==0)      d2 = 2;
        else {                                         // 홀수·3 의 배수 아님 → 48 kHz 에 가까운 쪽 짝수로
            long lo=D-1, hi=D+1;
            D = (fabs((double)msr/lo-48000.0) <= fabs((double)msr/hi-48000.0)) ? lo : hi;
            d2 = (D%3==0) ? 3 : 2;
        }
        d1_ = (int)(D/d2); d2_ = d2;
        double fs1 = (double)msr/d1_, fo = fs1/d2_;
        double fp = fp_r*bw_hz, fst = fst_r*bw_hz;
        fst = std::min(fst, 0.45*fo); fp = std::min(fp, 0.8*fst);
        if(d1_ > 1) design(h1_, msr, fst, fs1-fst, 70.0);
        else        h1_.assign(1, 1.f);
        design(h2_, fs1, fp, fst, 60.0);
        pad(h1_); pad(h2_);
        n1_=(int)h1_.size(); n2_=(int)h2_.size();
        i1_.assign(2*n1_, 0.f); q1_.assign(2*n1_, 0.f); i2_.assign(2*n2_, 0.f); q2_.assign(2*n2_, 0.f);
        reset();
        return (uint32_t)(msr / (uint32_t)D);
    }
    void reset(){
        for(auto* b : {&i1_,&q1_,&i2_,&q2_}) std::fill(b->begin(), b->end(), 0.f);
        p1_=p2_=0; c1_=c2_=0;
    }
    // 입력 1샘플. 출력 샘플이 나오면 true + oi/oq.
    inline bool push(float i, float q, float& oi, float& oq){
        float a, b;
        if(d1_ > 1){
            put(i1_, q1_, p1_, n1_, i, q);
            if(++c1_ < d1_) return false;
            c1_ = 0; dot(i1_, q1_, p1_, h1_, a, b);
        } else { a=i; b=q; }
        put(i2_, q2_, p2_, n2_, a, b);
        if(++c2_ < d2_) return false;
        c2_ = 0; dot(i2_, q2_, p2_, h2_, oi, oq);
        return true;
    }
    int taps1() const { return d1_>1 ? n1_ : 0; }
    int taps2() const { return n2_; }
    int d1() const { return d1_; }
    int d2() const { return d2_; }

private:
    int d1_=1, d2_=1, n1_=1, n2_=1, p1_=0, p2_=0, c1_=0, c2_=0;
    std::vector<float> h1_, h2_, i1_, q1_, i2_, q2_;   // I/Q 따로 이중 버퍼 (창이 늘 연속)

    // 탭 수를 8 의 배수로 (앞쪽 0 채움 = 지연만 늘고 응답 동일) → 8폭 벡터 내적
    static void pad(std::vector<float>& h){
        size_t n=(h.size()+7)&~(size_t)7; h.insert(h.begin(), n-h.size(), 0.f);
    }
    static inline void put(std::vector<float>& bi, std::vector<float>& bq, int& p, int n, float i, float q){
        bi[p]=bi[p+n]=i; bq[p]=bq[p+n]=q;
        if(++p==n) p=0;
    }
    // 창 = b[p .. p+n-1] (오래된 → 최신). GCC/Clang 벡터 확장으로 8개씩 곱해 더한다.
    typedef float v8f __attribute__((vector_size(32)));
    static inline void dot(const std::vector<float>& bi, const std::vector<float>& bq, int p,
                           const std::vector<float>& h, float& oi, float& oq){
        const int n=(int)h.size(); const float *wi=&bi[p], *wq=&bq[p], *hh=h.data();
        v8f ai={0}, aq={0};
        for(int k=0;k<n;k+=8){ v8f x,y,c;
            memcpy(&c,hh+k,32); memcpy(&x,wi+k,32); memcpy(&y,wq+k,32);
            ai+=c*x; aq+=c*y; }
        float si=0, sq=0; for(int j=0;j<8;j++){ si+=ai[j]; sq+=aq[j]; }
        oi=si; oq=sq;
    }
    static double bessel_i0(double x){
        double s=1, t=1; for(int k=1;k<30;k++){ t*=(x/(2*k))*(x/(2*k)); s+=t; } return s;
    }
    // Kaiser 창 저역통과: 통과끝 fp, 저지시작 fs_, 감쇠 A dB. 홀수 탭, DC 이득 1.
    static void design(std::vector<float>& h, double fs, double fp, double fstop, double A){
        double df = std::max(fstop-fp, fs*1e-4);
        int n = (int)ceil((A-8.0)/(2.285*2.0*M_PI*df/fs)) + 1;
        n = std::max(n, 3); if(!(n&1)) n++;
        double beta = A>50 ? 0.1102*(A-8.7) : 0.5842*pow(A-21,0.4)+0.07886*(A-21);
        double fc = (fp+fstop)/2.0/fs;   // 정규화 차단 (cycles/sample)
        h.resize(n); double sum=0, i0b=bessel_i0(beta);
        for(int k=0;k<n;k++){
            double m = k-(n-1)/2.0;
            double s = fabs(m)<1e-9 ? 2*fc : sin(2*M_PI*fc*m)/(M_PI*m);
            double r = 2.0*k/(n-1)-1.0;
            double w = bessel_i0(beta*sqrt(std::max(0.0,1-r*r)))/i0b;
            h[k]=(float)(s*w); sum+=h[k];
        }
        for(float& x : h) x=(float)(x/sum);
    }
};

} // namespace dmr
