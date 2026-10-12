// ── DMR HOST 워커: IQ ring 독립 read-ptr 탭 → 채널 DDC → FM 판별기 →
//    · 메타: RRC 정합필터 → DmrDecoder(sync/Slot Type Golay/BPTC/CSBK·LC) → host_emit()
//    · 음성: 판별기 원시출력 → DmrVoice(자체 SYNC 추적·AMBE 소프트 FEC, dmr_voice.hpp) → PCM → 채널 오디오·녹음
#include "fft_viewer.hpp"
#include "module_api.hpp"
#include "dmr_module.hpp"
#include "dmr_decode.hpp"
#include "dmr_voice.hpp"
#include "bewe_paths.hpp"
#include <cmath>
#include <algorithm>
#include <chrono>
#include <thread>
#include <string>
#include <sys/stat.h>

namespace dmr_mod {

static int64_t now_ms(){
    return (int64_t)std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
}

void worker(FFTViewer& v, int ch_idx){
    Channel& ch = v.channels[ch_idx];
    uint32_t msr = v.header.sample_rate;
    const float inv_scale=1.0f/v.hw.iq_scale;  // ÷ → ×
    uint64_t init_cf = v.live_cf_hz.load(std::memory_order_acquire);
    float off_hz = (((ch.s+ch.e)/2.0f) - (float)(init_cf/1e6f)) * 1e6f;
    float bw_hz  = fabsf(ch.e-ch.s) * 1e6f;

    // ── DDC: ~48 kHz 정수배 데시메이트 (4800 sym/s → ~10 sps) ──
    uint32_t decim  = std::max(1u, (uint32_t)llround((double)msr / 48000.0));
    uint32_t out_sr = msr / decim;

    Oscillator osc; osc.set_freq((double)off_hz, (double)msr);
    uint64_t prev_cf = init_cf;
    IIR1 lpi[4], lpq[4];
    { float cut = std::min(bw_hz*0.5f, out_sr*0.45f);
      float cn = cut/(float)msr; if(cn>0.45f)cn=0.45f; if(cn<0.005f)cn=0.005f;
      for(int k=0;k<4;k++){ lpi[k].set(cn); lpq[k].set(cn); } }
    double dec_i=0, dec_q=0; uint32_t dec_cnt=0;

    // FM 판별기 상태 + DMR RRC(β=0.7) 정합필터 (dsd-fme dmrcoeffs, 61탭, ~10 sps=48kHz).
    // boxcar 대비 ISI 대폭↓ → AMBE FEC 오류율 급감(하니스 A/B: high-err 26%→~18%).
    float prev_i=0, prev_q=0;
    static const float RRC[61]={0.0301506278f,0.0269200615f,0.0159662432f,-0.0013114705f,-0.0216605133f,-0.0404938748f,-0.0528141756f,-0.0543747957f,-0.0428325003f,-0.0186176083f,0.0147202645f,0.0508418571f,0.0816392577f,0.0988113688f,0.0957187780f,0.0691512084f,0.0206194642f,-0.0431564563f,-0.1107569268f,-0.1675773224f,-0.1981519842f,-0.1889130786f,-0.1308939560f,-0.0218608492f,0.1325685970f,0.3190962499f,0.5182530574f,0.7070497652f,0.8623526878f,0.9644213921f,1.0000000000f,0.9644213921f,0.8623526878f,0.7070497652f,0.5182530574f,0.3190962499f,0.1325685970f,-0.0218608492f,-0.1308939560f,-0.1889130786f,-0.1981519842f,-0.1675773224f,-0.1107569268f,-0.0431564563f,0.0206194642f,0.0691512084f,0.0957187780f,0.0988113688f,0.0816392577f,0.0508418571f,0.0147202645f,-0.0186176083f,-0.0428325003f,-0.0543747957f,-0.0528141756f,-0.0404938748f,-0.0216605133f,-0.0013114705f,0.0159662432f,0.0269200615f,0.0301506278f};
    const float RRC_G=6.82973073748f;   // DC 이득 1 정규화
    float rhist[61]={0}; int rpos=0;

    DmrDecoder dec; dec.configure((double)out_sr);
    long frames=0;
    // ── 통화별 음성 녹음 (8kHz mono int16 WAV; rec_id = 파일명 키 = 음성레코드에 부착) ──
    FILE*    rec_fp=nullptr; uint64_t rec_frames=0, cur_rec_id=0;
    uint32_t pend_src=0, pend_dst=0; int pend_slot=0;
    bool meta_enc=false;   // 메타 디코더의 현재 통화 암호 판정 (음성 헤더 못 본 늦은 진입용)

    // ── 음성: DmrVoice(워커 스레드 안에서 동기 처리) → 8 kHz PCM → 8k→out_sr 리샘플 → 채널 오디오 ring ──
    // 음성 프레임 올 때만 push → 음성 없으면 무음(스컬치). FM 오디오는 ext_audio 로 억제.
    dmr::DmrVoice vdec; vdec.configure((double)out_sr);
    // 음성 AGC: 합성 PCM 레벨이 송신기·수신세기마다 크게 다름(실측 피크 1.5k~30k).
    // 프레임 RMS 엔벨로프(attack 0.3, ~2.8 s 반감 decay) 를 0.3 으로 맞추고 tanh 로 스파이크 제한. 최대 ×30.
    float agc_env = 0.f; bool agc_first = true;   // 통화 첫 프레임 크기에서 출발 (0 에서 시작하면 첫 프레임 이득이 x30 으로 튄다)
    const int up = std::max(1, (int)llround((double)out_sr/8000.0));   // 8k→out_sr 정수배
    float a_prev = 0.f;
    std::vector<float> nbuf; nbuf.reserve(256);
    // 한 샘플 출력: 로컬 ring(L/R/pan 재생) + 네트워크(구독 operator) — dem_worker 와 동형
    auto emit_audio = [&](float out){
        ch.push_audio(out);
#ifdef BEWE_HOST_BUILD
        if(v.net_srv && (ch.audio_mask.load() & ~0x1u)){
            nbuf.push_back(out);
            if(nbuf.size()>=256){ uint32_t mask=(ch.audio_mask.load()>>1);
                v.net_srv->send_audio(mask,(uint8_t)ch_idx,(int8_t)ch.pan,nbuf.data(),(uint32_t)nbuf.size());
                nbuf.clear(); }
        }
#endif
    };
    // 통화 품질 누적 (음성 프레임 단위) → 통화 종료 시 요약 레코드 1건
    int q_frames=0; double q_err=0, q_sig=0;
    // 통화 컨텍스트: Voice LC Header(RS 통과분)에서 모은 신원·플래그. 레코드로는 내보내지 않고 통화 종료 요약에 싣는다.
    DmrRecord ctx{}; bool ctx_ok=false;
    // 녹음 종료(헤더 frames 갱신 후 닫기) / 시작(통화별 새 WAV)
    auto rec_close = [&](){
        if(rec_fp){ fseek(rec_fp,0,SEEK_SET); ch.audio_rec_write_wav_hdr(rec_fp,8000,rec_frames); fclose(rec_fp); rec_fp=nullptr; }
        if(cur_rec_id && q_frames>0){
            DmrRecord s{}; if(ctx_ok) s=ctx;                       // 신원·암호·비상 등은 헤더 컨텍스트에서
            s.ch=ch_idx; s.is_voice=true; s.rec_id=cur_rec_id; s.data_type=-1; s.csbko=-1; s.crc_ok=false;
            if(s.slot<=0) s.slot=pend_slot;
            s.vframes=q_frames; s.ambe_err=(float)(q_err/q_frames); s.sig_db=(float)(q_sig/q_frames);
            host_emit(v, s);
        }
        if(cur_rec_id){ ctx_ok=false; ctx=DmrRecord{}; pend_src=pend_dst=0; }   // 다음 통화에 묵은 신원을 물리지 않는다
        q_frames=0; q_err=q_sig=0;
        rec_frames=0; cur_rec_id=0;
    };
    auto rec_open = [&](){
        rec_close();
        std::string dir = BEWEPaths::data_dir()+"/modules/dmr/rec";
        mkdir((BEWEPaths::data_dir()+"/modules").c_str(),0755);
        mkdir((BEWEPaths::data_dir()+"/modules/dmr").c_str(),0755);
        mkdir(dir.c_str(),0755);
        cur_rec_id=(uint64_t)now_ms();
        char fn[192]; snprintf(fn,sizeof(fn),"%s/dmr_%llu_%u_%u_%d.wav", dir.c_str(),
            (unsigned long long)cur_rec_id, pend_src, pend_dst, pend_slot);
        rec_fp=fopen(fn,"wb"); rec_frames=0;
        if(rec_fp) ch.audio_rec_write_wav_hdr(rec_fp,8000,0);   // 자리표시 헤더
    };
    // 사람이 읽을 수 있는 정보만 기록한다: LC/CSBK/데이터 헤더/음성 활동 조각은 레코드로 내보내지 않고
    // 통화 컨텍스트로만 모았다가 통화 종료 요약 1건(음성 녹음 있는 통화)에 싣는다.
    dec.on_record = [&](const DmrRecord& r){
        frames++; DmrRecord m=r; m.ch=ch_idx;
        if(!m.is_voice) return;
        meta_enc = m.enc || (m.svc>=0 && (m.svc&0x40));
        if(m.data_type==1){                              // Voice LC Header = 새 통화 시작
            if(rec_fp) rec_close();                      // 직전 통화가 안 닫혔으면 먼저 요약 방출
            ctx=m; ctx_ok=true;
            pend_src=m.src_id; pend_dst=m.dst_id; if(m.slot>0) pend_slot=m.slot;
        } else if(m.data_type==2 && rec_fp && !ctx_ok){  // 헤더를 못 본(늦은 진입) 통화는 종료 LC 로 신원 보충
            ctx=m; ctx_ok=true;
            pend_src=m.src_id; pend_dst=m.dst_id; if(m.slot>0) pend_slot=m.slot;
        }
    };
    // 통화 경계 = 음성 프레임 공백(>500 ms). 두 슬롯 동시 통화면 먼저 시작한 슬롯만 재생.
    int act_slot = -1; int64_t last_voice_ms[2] = {0, 0};
    vdec.on_frame = [&](const dmr::DmrVoice::Frame& r){
        int64_t t = now_ms(); int sl = r.slot & 1;
        bool active = act_slot >= 0 && t - last_voice_ms[act_slot] <= 500;
        last_voice_ms[sl] = t;
        if(!active){ act_slot = sl; pend_slot = sl + 1; rec_open(); agc_env = 0.f; agc_first = true; }   // 새 통화 → 새 WAV
        else if(sl != act_slot) return;
        q_frames++; q_err += r.errs2; q_sig += ch.sq_sig.load(std::memory_order_relaxed);
        bool muted = r.enc==1 || (r.enc<0 && meta_enc);               // 헤더 못 본 통화(늦은 진입)는 메타 판정
        if(muted) return;                                             // 암호화 → 무음
        float e2 = 0.f;
        for(int i=0;i<160;i++){ float a = r.pcm[i] * (1.f/32768.f); e2 += a*a; }
        float rms = sqrtf(e2/160.f);
        if(agc_first){ agc_env = rms; agc_first = false; }
        agc_env = rms > agc_env ? agc_env + 0.3f*(rms-agc_env) : agc_env*0.995f;
        const float g = std::min(30.f, std::max(1.f, 0.3f / std::max(agc_env, 1e-6f)));
        short pcm[160];
        for(int i=0;i<160;i++) pcm[i] = (short)(32767.f * tanhf(r.pcm[i] * (g/32768.f)));
        if(rec_fp){ fwrite(pcm,sizeof(short),160,rec_fp); rec_frames+=160; }   // 8kHz mono int16 녹음
        for(int i=0;i<160;i++){
            float s = pcm[i] * (1.f/32768.f);
            if(s>1.f)s=1.f; else if(s<-1.f)s=-1.f;
            for(int j=1;j<=up;j++){ float al=(float)j/up;             // 선형보간 업샘플
                emit_audio(a_prev + (s-a_prev)*al); }
            a_prev = s;
        }
    };
    ch.ext_audio.store(true, std::memory_order_relaxed);   // DMR 이 채널 오디오 소유

    bewe_log_push(0,"DMR[%d] start: %.4f MHz  BW=%.1f kHz  decim=%u out=%u Hz (%.2f sps)\n",
        ch_idx,(ch.s+ch.e)/2.0f, bw_hz/1000.f, decim, out_sr, (double)out_sr/4800.0);

    const size_t MAX_LAG = ring_max_lag(msr, v.hw.burst_samples);
    // 앞 잘림 방지: 게이트가 닫힌 동안에도 IQ 를 이만큼 남겨 두었다가 열리면 그 앞부분부터 복조한다 (게이트·동기 지연 흡수).
    const size_t PRE_KEEP = std::max<size_t>(ring_keep_after_lag(msr, v.hw.burst_samples),
                                             std::min<size_t>((size_t)(msr*0.4), IQ_RING_CAPACITY/4));
    // 뒤 잘림 방지: 게이트가 닫혀도 이 시간은 복조를 계속해 마지막 슈퍼프레임(B–F)까지 받은 뒤 통화를 마무리한다.
    const int64_t TAIL_HANG_MS = 400;
    int64_t gate_off_ms = 0; bool preroll = false;
    const size_t BATCH  =std::max<size_t>(4096, msr/50);
    std::atomic<size_t>& my_rp = worker_rp(ch_idx);
    my_rp.store(v.ring_wp.load());
    int64_t last_diag=now_ms();
    bool gate_prev=false;   // 스컬치 게이트 이전상태 (AM/FM 과 동일 sq_gate 사용)
    bool hold_prev=false;   // Holding 이전상태 (전환 edge 에서만 runtime freeze/resume)
    bool idle_skip=false;   // 무신호 스킵 상태 — 복귀 시 워커 DSP 리셋 (demod.cpp 와 동형)

    // 프런트엔드(혼합/IIR/decimator/RRC) 상태 clear — idle→active, MAX_LAG 점프에서 공용.
    auto reset_frontend=[&](){
        for(int k=0;k<4;k++){ lpi[k].s=lpq[k].s=0; }
        dec_i=dec_q=0; dec_cnt=0; prev_i=prev_q=0;
        std::fill(rhist,rhist+61,0.f); rpos=0;
    };

    while(!worker_stop_req(ch_idx) && !v.sdr_stream_error.load() && ch.filter_active){
        // ── Holding(CF 범위 밖): 복조 불가 → 무거운 DDC 루프 건너뛰고 연산 정지.
        //    runtime 누적도 freeze. read-ptr 만 wp 로 당겨 복귀 시 lag 폭주/스테일 방지.
        bool hold = ch.dem_paused.load(std::memory_order_relaxed);
        if(hold != hold_prev){
            bewe_mod_host_ch_hold(ch_idx, hold);
            if(hold){   // 진입 엣지 1회만 리셋 — hold 중엔 feed() 없고 reset 멱등이라 매 20ms 반복 불필요
                if(gate_prev){ dec.clear_voice(); a_prev=0.f; rec_close(); act_slot=-1; gate_prev=false; gate_off_ms=0; }
                dec.reset(); vdec.reset(); meta_enc=false;
            }
            hold_prev=hold;
        }
        if(hold){
            my_rp.store(v.ring_wp.load(std::memory_order_acquire), std::memory_order_release);
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            continue;
        }
        { uint64_t cur=v.live_cf_hz.load(std::memory_order_acquire);
          if(cur!=prev_cf){
              off_hz=(((ch.s+ch.e)/2.0f)-(float)(cur/1e6f))*1e6f;
              osc.set_freq((double)off_hz,(double)msr); prev_cf=cur;
          }
        }
        // ── 스컬치 게이트: AM/FM 과 동일한 ch.sq_gate (HOST FFT 기반) 사용.
        //    닫힘 = 신호 없음 → 복조기에 노이즈 안 넣음(가짜 voice-sync 방지).
        //    닫힘 edge 에서 예약 음성(B–F) 폐기 + AMBE 리셋 → 잔향/클릭 차단.
        bool gate = ch.sq_gate.load(std::memory_order_relaxed);
        if(gate) gate_off_ms = 0;
        if(!gate && gate_prev){                         // 방금 닫힘 — 꼬리 구간을 마저 복조하며 대기
            int64_t tn = now_ms();
            if(!gate_off_ms) gate_off_ms = tn;
            if(tn - gate_off_ms < TAIL_HANG_MS) gate = true;
        }
        if(gate_prev && !gate){ dec.clear_voice(); a_prev=0.f; rec_close(); act_slot=-1; gate_off_ms=0; }  // 통화 끝 → WAV 닫기
        gate_prev = gate;

        // 무신호 → 무거운 per-sample DSP(혼합/8단 IIR/atan2) 스킵 (demod.cpp 와 동형).
        // read-ptr 은 wp 까지가 아니라 20ms 꼬리를 남김: 게이트 열림 순간 현재 코드가
        // 공급하던 링 리드인(디코더가 sync 앞 56심볼 필요)을 그대로 보존.
        // gate 는 FFT 행 피크 기반(cli_host/ui 스레드 계산)이라 DSP 정지와 무관하게 열림 감지.
        if(!gate){
            size_t wp0=v.ring_wp.load(std::memory_order_acquire);
            my_rp.store((wp0-PRE_KEEP)&IQ_RING_MASK, std::memory_order_release);
            idle_skip=true;
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            continue;
        }
        if(idle_skip){   // idle→active: 프런트엔드만 리셋. dec.reset() 은 호출하지 않음
                         // (polLock_/omega_ 적응 유지 — 약신호 재획득 성능 보존).
            reset_frontend();
            vdec.reset();          // 입력 공백 → 타임슬롯 추적 무효 (재포착)
            idle_skip=false; preroll=true;   // 남겨 둔 앞부분을 따라잡는 동안은 과부하 점프 한도를 늘린다
        }

        size_t wp=v.ring_wp.load(std::memory_order_acquire);
        size_t rp=my_rp.load(std::memory_order_relaxed);
        size_t lag=(wp-rp)&IQ_RING_MASK;
        if(preroll && lag<=MAX_LAG) preroll=false;
        if(lag>(preroll ? MAX_LAG+PRE_KEEP : MAX_LAG)){
            size_t keep = ring_keep_after_lag(msr, v.hw.burst_samples);
            rp=(wp-keep)&IQ_RING_MASK; my_rp.store(rp,std::memory_order_release);
            reset_frontend();
            dec.reset(); vdec.reset();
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

            // FM 판별 (순시주파수) → 음성: DmrVoice(자체 정합필터) / 메타: RRC 정합필터(β=0.7, 61탭 FIR) → 디코더
            float dft = atan2f(oq*prev_i - oi*prev_q, oi*prev_i + oq*prev_q + 1e-20f);
            prev_i=oi; prev_q=oq;
            vdec.feed(dft);
            rhist[rpos]=dft;
            float acc=0; int j=rpos;
            for(int k=0;k<61;k++){ acc+=RRC[k]*rhist[j]; j=(j==0)?60:j-1; }
            rpos=(rpos+1)%61;
            dec.feed(acc/RRC_G);            // 스컬치 열림 구간만 복조 (gate 닫힘은 위에서 continue)
        }
        my_rp.store((rp+avail)&IQ_RING_MASK,std::memory_order_release);

        int64_t t=now_ms();
        if(t-last_diag>=10000){
            bewe_log_push(0,"DMR[%d] diag: records=%ld\n", ch_idx, frames);
            last_diag=t;
        }
    }
    rec_close();                                            // 종료 시 녹음 마무리
    ch.ext_audio.store(false, std::memory_order_relaxed);   // FM 오디오 복귀
    if(!worker_stop_req(ch_idx)) worker_natural_exit(v, ch_idx);
    bewe_log_push(0,"DMR[%d] stop\n",ch_idx);
}

} // namespace dmr_mod
