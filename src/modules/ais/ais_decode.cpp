// ── AIS HOST 워커: IQ ring 독립 read-ptr 탭 → 채널 DDC → FM 판별기 → GMSK 비트동기
//    → NRZI → HDLC 프레임 디코드. demod_worker/오디오 ring 과 완전 분리.
//    결과는 host_emit() 으로 로그+일단위 저장+전 JOIN 브로드캐스트 (ACARS/WiFi 와 동형).
#include "fft_viewer.hpp"
#include "ais_module.hpp"
#include "ais_decode.hpp"
#include "module_api.hpp"
#include <cmath>
#include <algorithm>
#include <chrono>
#include <thread>
#include <vector>

namespace ais_mod {

static int64_t now_ms(){
    return (int64_t)std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
}

// GMSK 정합 가우시안 LPF (9600 bps @ ~48 kHz, 5 sps). GNU AIS receiver.c 계수.
static const float GMSK_FIR[36] = {
   2.5959e-55f,2.9479e-49f,1.4741e-43f,3.2462e-38f,3.1480e-33f,
   1.3443e-28f,2.5280e-24f,2.0934e-20f,7.6339e-17f,1.2259e-13f,
   8.6690e-11f,2.6996e-08f,3.7020e-06f,2.2355e-04f,5.9448e-03f,
   6.9616e-02f,3.5899e-01f,8.1522e-01f,8.1522e-01f,3.5899e-01f,
   6.9616e-02f,5.9448e-03f,2.2355e-04f,3.7020e-06f,2.6996e-08f,
   8.6690e-11f,1.2259e-13f,7.6339e-17f,2.0934e-20f,2.5280e-24f,
   1.3443e-28f,3.1480e-33f,3.2462e-38f,1.4741e-43f,2.9479e-49f,
   2.5959e-55f };

void worker(FFTViewer& v, int ch_idx){
    Channel& ch = v.channels[ch_idx];
    uint32_t msr = v.header.sample_rate;
    const float inv_scale=1.0f/v.hw.iq_scale;  // ÷ → ×
    uint64_t init_cf = v.live_cf_hz.load(std::memory_order_acquire);
    float off_hz = (((ch.s+ch.e)/2.0f) - (float)(init_cf/1e6f)) * 1e6f;
    float bw_hz  = fabsf(ch.e-ch.s) * 1e6f;

    // ── DDC: ~48 kHz 정수배 데시메이트 (9600 bps → ~5 sps) ──
    uint32_t decim  = std::max(1u, (uint32_t)llround((double)msr / 48000.0));
    uint32_t out_sr = msr / decim;

    Oscillator osc; osc.set_freq((double)off_hz, (double)msr);
    uint64_t prev_cf = init_cf;
    float prev_s = ch.s, prev_e = ch.e;   // 채널 폭 추종용 (detect 가 s/e 를 움직인다)
    // 데시메이션 전 anti-alias LPF: cutoff = min(채널BW/2, out_sr*0.45)
    IIR1 lpi[4], lpq[4];
    float lp_cn = 0.f;                    // 현재 LPF 정규화 컷오프 (재설정 판정용)
    { float cut = std::min(bw_hz*0.5f, out_sr*0.45f);
      float cn = cut/(float)msr; if(cn>0.45f)cn=0.45f; if(cn<0.005f)cn=0.005f;
      lp_cn = cn;
      for(int k=0;k<4;k++){ lpi[k].set(cn); lpq[k].set(cn); } }
    double dec_i=0, dec_q=0; uint32_t dec_cnt=0;

    // FM 판별기 상태 + GMSK 정합 FIR 딜레이라인
    float prev_i=0, prev_q=0;
    float fir[36]={}; int fir_pos=0;

    // DPLL 비트동기 (GNU AIS 구조): pllinc 1비트 = out_sr/9600 샘플
    const uint32_t PLLINC = (uint32_t)llround(65536.0*9600.0/(double)out_sr);
    uint32_t pll=0; int prev_zc=0; uint8_t lastbit=0;

    AisDecoder dec; dec.reset_all();
    long frames=0;
    dec.on_record = [&](const AisRecord& r){
        frames++;
        AisRecord m=r; m.ch=ch_idx;
        host_emit(v, m);
    };

    bewe_log_push(0,"AIS[%d] start: %.4f MHz  BW=%.1f kHz  sr=%u  decim=%u out=%u Hz (%.2f sps)\n",
        ch_idx,(ch.s+ch.e)/2.0f, bw_hz/1000.f, msr, decim, out_sr, (double)out_sr/9600.0);

    const size_t MAX_LAG = ring_max_lag(msr, v.hw.burst_samples);
    const size_t BATCH  =std::max<size_t>(4096, msr/50);
    std::atomic<size_t>& my_rp = worker_rp(ch_idx);
    my_rp.store(v.ring_wp.load());
    int64_t last_diag=now_ms(); long diag_bits=0;
    long lp=0,lg=0,lt=0,lo=0;   // 진단 카운터 직전 스냅샷 (워커별 — static 금지: 2채널 공유되면 오염)

    bool hold_prev=false;
    while(!worker_stop_req(ch_idx) && !v.sdr_stream_error.load() && ch.filter_active){
        // 가시대역 밖(Holding) → 복조 불가 → DDC 정지(연산/배터리 절약). 진입 edge 에서 상태 리셋
        // (HDLC framing/FIR/DPLL 잔류 → 복귀 시 false frame 방지) + runtime 누적 freeze.
        bool hold = ch.dem_paused.load(std::memory_order_relaxed);
        if(hold!=hold_prev){
            bewe_mod_host_ch_hold(ch_idx, hold);
            if(hold){ for(int k=0;k<4;k++){ lpi[k].s=lpq[k].s=0; } dec_i=dec_q=0; dec_cnt=0; prev_i=prev_q=0;
                      std::fill(fir,fir+36,0.f); fir_pos=0; pll=0; prev_zc=0; lastbit=0; dec.reset_all(); }
            hold_prev=hold;
        }
        if(hold){
            my_rp.store(v.ring_wp.load(std::memory_order_acquire), std::memory_order_release);
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            continue;
        }
        // 튜닝 추종: SDR 중심주파수(cf) 변경 **또는 채널 s/e 변경**.
        // detect 채널은 버스트를 잡을 때마다 s/e 를 그 신호 폭으로 좁혔다가 놓으면 원래
        // 탐색 폭으로 되돌린다 — 초당 여러 번 움직일 수 있다. 따라가지 않으면 믹서가 옛
        // 중심을 가리킨 채라 좁혀진 주파수의 신호를 복조하지 못한다 (AIS 두 주파수를 한
        // detect 필터로 덮는 용법: 161.975 ↔ 162.025 를 오가면 중심이 50 kHz 이동한다).
        //
        // 믹서는 매번 다시 잡는다 (sin/cos 두 번 — 초당 몇 번이든 무시 가능).
        // LPF 는 **컷오프가 실제로 달라질 때만** 다시 잡는다: AIS 는 버스트 폭이 늘 ~25 kHz
        // 라 lock/release 를 반복해도 컷오프가 사실상 같다 → 계수 재계산이 아예 안 돈다.
        // decim/out_sr/PLLINC 은 msr 에만 의존하므로 폭과 무관하게 불변 — DPLL/FIR 상태를
        // 버릴 이유도 없다.
        { uint64_t cur=v.live_cf_hz.load(std::memory_order_acquire);
          float cs = ch.s, ce = ch.e;
          if(cur != prev_cf || cs != prev_s || ce != prev_e){
              off_hz=(((cs+ce)/2.0f)-(float)(cur/1e6f))*1e6f;
              osc.retune((double)off_hz,(double)msr);   // 위상 유지 — 버스트 중 재튜닝 시 판별기 스파이크 방지
              prev_cf=cur; prev_s=cs; prev_e=ce;

              float nbw = fabsf(ce-cs)*1e6f;
              float cut = std::min(nbw*0.5f, out_sr*0.45f);
              float cn = cut/(float)msr; if(cn>0.45f)cn=0.45f; if(cn<0.005f)cn=0.005f;
              // 1% 이상 달라질 때만 계수 재계산 (같은 폭으로 다시 잡는 낭비 방지)
              if(fabsf(cn - lp_cn) > lp_cn*0.01f){
                  lp_cn = cn; bw_hz = nbw;
                  for(int k=0;k<4;k++){ lpi[k].set(cn); lpq[k].set(cn); }
              }
          }
        }
        size_t wp=v.ring_wp.load(std::memory_order_acquire);
        size_t rp=my_rp.load(std::memory_order_relaxed);
        size_t lag=(wp-rp)&IQ_RING_MASK;
        if(lag>MAX_LAG){                                   // 과부하 → 경계 점프 + 상태 리셋
            size_t keep = ring_keep_after_lag(msr, v.hw.burst_samples);
            rp=(wp-keep)&IQ_RING_MASK; my_rp.store(rp,std::memory_order_release);
            for(int k=0;k<4;k++){ lpi[k].s=lpq[k].s=0; }
            dec_i=dec_q=0; dec_cnt=0; prev_i=prev_q=0;
            lag=(wp-rp)&IQ_RING_MASK;
        }
        if(lag==0){ std::this_thread::sleep_for(std::chrono::milliseconds(10)); continue; }

        size_t avail=std::min(lag,BATCH);
        for(size_t s=0;s<avail;s++){
            size_t pos=(rp+s)&IQ_RING_MASK;
            float si=v.ring[pos*2]*inv_scale, sq=v.ring[pos*2+1]*inv_scale;
            float mi,mq; osc.mix(si,sq,mi,mq);
            mi=lpi[0].p(mi); mi=lpi[1].p(mi); mi=lpi[2].p(mi); mi=lpi[3].p(mi);
            mq=lpq[0].p(mq); mq=lpq[1].p(mq); mq=lpq[2].p(mq); mq=lpq[3].p(mq);
            dec_i+=mi; dec_q+=mq;
            if(++dec_cnt < decim) continue;
            float oi=(float)(dec_i/dec_cnt), oq=(float)(dec_q/dec_cnt);
            dec_i=dec_q=0; dec_cnt=0;

            // FM 판별: arg(z * conj(prev)) — 순시주파수 (GMSK mark/space). 부호모호성은 NRZI 가 흡수.
            float d = atan2f(oq*prev_i - oi*prev_q, oi*prev_i + oq*prev_q + 1e-20f);
            prev_i=oi; prev_q=oq;

            // GMSK 정합 가우시안 FIR
            fir[fir_pos]=d;
            float out=0; int idx=fir_pos;
            for(int k=0;k<36;k++){ out+=GMSK_FIR[k]*fir[idx]; if(--idx<0) idx=35; }
            fir_pos=(fir_pos+1)%36;

            // DPLL: 영교차마다 위상 보정, wrap 마다 1심볼 샘플 → slice → NRZI → 디코더
            int curr=(out>0);
            if((curr^prev_zc)==1){ pll += (pll<0x8000)? +(int)(PLLINC/16) : -(int)(PLLINC/16); }
            prev_zc=curr;
            pll+=PLLINC;
            if(pll>0xFFFF){
                uint8_t bit=(out>0)?1:0;
                uint8_t b=(uint8_t)!(bit^lastbit);          // NRZI
                dec.feed_bit(b);
                lastbit=bit; pll&=0xFFFF; diag_bits++;
            }
        }
        my_rp.store((rp+avail)&IQ_RING_MASK,std::memory_order_release);

        int64_t t=now_ms();
        if(t-last_diag>=300000){                             // 5분마다 진단 (콘솔만)
            // 단계별 버스트 산출 (5분 델타): pre=프리앰블후보 gate=페이로드진입(버스트확정)
            // crctry=CRC검사 crcok=통과. gate>>crcok 면 복조 병목, gate 자체 낮으면 비트동기 실패.
            long dpre=dec.dg_pre-lp, dgate=dec.dg_gate-lg, dtry=dec.dg_crctry-lt, dok=dec.dg_crcok-lo;
            lp=dec.dg_pre; lg=dec.dg_gate; lt=dec.dg_crctry; lo=dec.dg_crcok;
            bewe_log_push(0,"AIS[%d] diag: bits/5min=%ld frames=%ld | pre=%ld gate=%ld crctry=%ld crcok=%ld\n",
                          ch_idx, diag_bits, frames, dpre, dgate, dtry, dok);
            last_diag=t; diag_bits=0;
        }
    }
    if(!worker_stop_req(ch_idx)) worker_natural_exit(v, ch_idx);
    bewe_log_push(0,"AIS[%d] stop\n",ch_idx);
}

} // namespace ais_mod
