// ── DMR HOST 워커: IQ ring 독립 read-ptr 탭 → 채널 DDC → FM 판별기 →
//    · 메타: RRC 정합필터 → DmrDecoder(sync/Slot Type Golay/BPTC/CSBK·LC) → host_emit()
//    · 음성: 판별기 원시출력 → DmrVoice(자체 SYNC 추적·AMBE 소프트 FEC, dmr_voice.hpp) → PCM → 채널 오디오·녹음
#include "fft_viewer.hpp"
#include "module_api.hpp"
#include "dmr_module.hpp"
#include "dmr_decode.hpp"
#include "dmr_voice.hpp"
#include "dmr_ddc.hpp"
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
    // SDR 없이 기동(sample_rate 0)하면 아래 DDC 설계가 out_sr=0 을 내고 msr/out_sr 가
    // 정수 0 나눗셈(SIGFPE)으로 프로세스를 죽인다. 어차피 아래 루프는 sdr_stream_error 면
    // 즉시 빠지므로 같은 종료 경로로 바로 나간다.
    if(msr == 0){
        if(!worker_stop_req(ch_idx)) worker_natural_exit(v, ch_idx);
        bewe_log_push(0,"DMR[%d] stop (no SDR)\n",ch_idx);
        return;
    }
    const float inv_scale=1.0f/v.hw.iq_scale;  // ÷ → ×
    uint64_t init_cf = v.live_cf_hz.load(std::memory_order_acquire);
    float off_hz = (((ch.s+ch.e)/2.0f) - (float)(init_cf/1e6f)) * 1e6f;
    float bw_hz  = fabsf(ch.e-ch.s) * 1e6f;

    // ── DDC: 2단 선형위상 FIR 로 ~48 kHz 정수배 데시메이트 (4800 sym/s → ~10 sps) ──
    Oscillator osc; osc.set_freq((double)off_hz, (double)msr);
    uint64_t prev_cf = init_cf;
    dmr::ChanDDC ddc;
    uint32_t out_sr = ddc.configure(msr, bw_hz);
    uint32_t decim  = msr / out_sr;

    // FM 판별기 상태 + DMR RRC(β=0.7) 정합필터 (dsd-fme dmrcoeffs, 61탭, ~10 sps=48kHz).
    // boxcar 대비 ISI 대폭↓ → AMBE FEC 오류율 급감(하니스 A/B: high-err 26%→~18%).
    float prev_i=0, prev_q=0;
    static const float RRC[61]={0.0301506278f,0.0269200615f,0.0159662432f,-0.0013114705f,-0.0216605133f,-0.0404938748f,-0.0528141756f,-0.0543747957f,-0.0428325003f,-0.0186176083f,0.0147202645f,0.0508418571f,0.0816392577f,0.0988113688f,0.0957187780f,0.0691512084f,0.0206194642f,-0.0431564563f,-0.1107569268f,-0.1675773224f,-0.1981519842f,-0.1889130786f,-0.1308939560f,-0.0218608492f,0.1325685970f,0.3190962499f,0.5182530574f,0.7070497652f,0.8623526878f,0.9644213921f,1.0000000000f,0.9644213921f,0.8623526878f,0.7070497652f,0.5182530574f,0.3190962499f,0.1325685970f,-0.0218608492f,-0.1308939560f,-0.1889130786f,-0.1981519842f,-0.1675773224f,-0.1107569268f,-0.0431564563f,0.0206194642f,0.0691512084f,0.0957187780f,0.0988113688f,0.0816392577f,0.0508418571f,0.0147202645f,-0.0186176083f,-0.0428325003f,-0.0543747957f,-0.0528141756f,-0.0404938748f,-0.0216605133f,-0.0013114705f,0.0159662432f,0.0269200615f,0.0301506278f};
    const float RRC_G=6.82973073748f;   // DC 이득 1 정규화
    float rhist[61]={0}; int rpos=0;

    DmrDecoder dec; dec.configure((double)out_sr);
    long frames=0;
    // ── 통화별 음성 녹음 (8kHz mono int16 WAV; rec_id = 파일명 키 = 음성레코드에 부착) ──
    // 중계기는 TS1/TS2 두 통화를 동시에 나르므로 통화 상태(녹음·품질·신원)는 슬롯별로 따로 둔다.
    // 신원은 같은 슬롯의 Voice LC Header(또는 늦은 진입이면 Term LC)에서만 가져온다.
    struct Call {
        FILE*     fp=nullptr; uint64_t rec_id=0, frames=0;
        int       q_frames=0; double q_err=0, q_sig=0, q_snr=0;
        DmrRecord ctx{}; bool ctx_ok=false; int64_t ctx_ms=0;   // 이 슬롯 통화 신원 (헤더 수신 시각)
        int64_t   last_ms=0;                                    // 마지막 음성 프레임
        int64_t   term_ms=0;                                    // 마지막 Term LC 로 닫은 시각
        bool      meta_enc=false;                               // 메타 디코더 암호 판정 (헤더 못 본 늦은 진입용)
        float     agc_env=0.f; bool agc_first=true;          // 통화 첫 프레임 크기에서 출발 (0 에서 시작하면 첫 프레임 이득이 x30 으로 튄다)
        std::string fn; bool fn_anon=false;                     // 녹음 경로, 신원 없이(0_0) 열렸는지 → 닫을 때 신원 붙여 개명
    };
    Call cs[2];
    uint64_t last_rec_id=0;
    constexpr int64_t CALL_GAP_MS = 500;    // 같은 슬롯 음성 공백이 이보다 길면 새 통화
    constexpr int64_t HDR_TTL_MS  = 3000;   // 헤더 후 이 안에 음성이 시작해야 그 통화 신원으로 인정

    // ── 음성: DmrVoice(워커 스레드 안에서 동기 처리) → 8 kHz PCM → 8k→out_sr 리샘플 → 채널 오디오 ring ──
    // 음성 프레임 올 때만 push → 음성 없으면 무음(스컬치). FM 오디오는 ext_audio 로 억제.
    dmr::DmrVoice vdec; vdec.configure((double)out_sr);
    // 음성 AGC: 합성 PCM 레벨이 송신기·수신세기마다 크게 다름(실측 피크 1.5k~30k).
    // 프레임 RMS 엔벨로프(attack 0.3, ~2.8 s 반감 decay) 를 0.3 으로 맞추고 tanh 로 스파이크 제한. 최대 ×30.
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
    // 통화 1건 = 슬롯 하나의 음성 구간. 경계 = 같은 슬롯 Voice LC Header / Term LC / 음성 공백(>500 ms).
    // 종료 시 요약 레코드 1건 (신원·암호·비상 등은 그 슬롯 헤더 컨텍스트에서).
    DmrRecord orphan{}; int64_t orphan_ms=0;   // 슬롯 판정 실패 헤더 — 다음에 열리는 통화가 신원 없으면 물려받음
    auto rec_close = [&](Call& c, int sl){
        if(!c.rec_id && !c.fp) return;
        if(c.fp){ fseek(c.fp,0,SEEK_SET); ch.audio_rec_write_wav_hdr(c.fp,8000,c.frames); fclose(c.fp); c.fp=nullptr;
            if(c.fn_anon && c.ctx_ok && c.ctx.src_id){              // 통화 중 Embedded LC 로 신원을 얻었으면 파일명에 반영
                std::string nf = c.fn.substr(0, c.fn.rfind('/')+1);
                char tail[96]; snprintf(tail,sizeof(tail),"dmr_%llu_%u_%u_%d.wav",
                    (unsigned long long)c.rec_id, c.ctx.src_id, c.ctx.dst_id, sl+1);
                rename(c.fn.c_str(), (nf+tail).c_str());
            }
            c.fn.clear(); c.fn_anon=false; }
        if(c.rec_id && c.q_frames>0){
            DmrRecord s{}; if(c.ctx_ok) s=c.ctx;
            s.ch=ch_idx; s.is_voice=true; s.rec_id=c.rec_id; s.data_type=-1; s.csbko=-1; s.crc_ok=false;
            s.slot=sl+1;                                          // 음성 프레임의 슬롯 (CACH)
            s.vframes=c.q_frames; s.ambe_err=(float)(c.q_err/c.q_frames); s.sig_db=(float)(c.q_sig/c.q_frames);
            s.snr_db=(float)(c.q_snr/c.q_frames);
            host_emit(v, s);
        }
        c.ctx_ok=false; c.ctx=DmrRecord{}; c.meta_enc=false;     // 다음 통화에 묵은 신원을 물리지 않는다
        c.q_frames=0; c.q_err=c.q_sig=c.q_snr=0; c.frames=0; c.rec_id=0;
    };
    auto rec_open = [&](Call& c, int sl, int64_t t){
        rec_close(c, sl);
        if(c.ctx_ok && t - c.ctx_ms > HDR_TTL_MS){ c.ctx_ok=false; c.ctx=DmrRecord{}; }
        if(!c.ctx_ok && orphan_ms && t - orphan_ms <= HDR_TTL_MS){ c.ctx=orphan; c.ctx_ok=true; c.ctx_ms=orphan_ms; orphan_ms=0; }
        c.rec_id = std::max((uint64_t)t, last_rec_id+1); last_rec_id=c.rec_id;   // 두 슬롯 동시 시작에도 파일명 유일
        std::string dir = rec_day_dir_ms((int64_t)c.rec_id);    // YYYY-MM-DD (KST) 일자 폴더
        char fn[192]; snprintf(fn,sizeof(fn),"%s/dmr_%llu_%u_%u_%d.wav", dir.c_str(),
            (unsigned long long)c.rec_id, c.ctx_ok?c.ctx.src_id:0u, c.ctx_ok?c.ctx.dst_id:0u, sl+1);
        c.fp=fopen(fn,"wb"); c.frames=0;
        c.fn=fn; c.fn_anon=!(c.ctx_ok && c.ctx.src_id);
        if(c.fp) ch.audio_rec_write_wav_hdr(c.fp,8000,0);       // 자리표시 헤더
        c.agc_env=0.f; c.agc_first=true;
    };
    int act_slot = -1;                          // 재생 슬롯: 두 슬롯 동시 통화면 먼저 시작한 쪽만 재생
    auto close_all = [&](){
        for(int i=0;i<2;i++){ rec_close(cs[i], i); cs[i].ctx_ok=false; cs[i].meta_enc=false; cs[i].term_ms=0; }
        orphan_ms=0; act_slot=-1;
    };
    // 슬롯 판정 실패 메타 레코드: 지금 통화 중인 슬롯이 하나뿐이면 그 슬롯으로
    auto guess_slot = [&](int64_t t)->int{
        bool a0 = cs[0].rec_id && t - cs[0].last_ms <= CALL_GAP_MS, a1 = cs[1].rec_id && t - cs[1].last_ms <= CALL_GAP_MS;
        return a0==a1 ? -1 : (a0 ? 0 : 1);
    };
    // 사람이 읽을 수 있는 정보만 기록한다: LC/CSBK/데이터 헤더/음성 활동 조각은 레코드로 내보내지 않고
    // 통화 컨텍스트로만 모았다가 통화 종료 요약 1건(음성 녹음 있는 통화)에 싣는다.
    dec.on_record = [&](const DmrRecord& r){
        frames++; DmrRecord m=r; m.ch=ch_idx;
        if(!m.is_voice) return;
        int64_t t = now_ms();
        int sl = (m.slot==1||m.slot==2) ? m.slot-1 : guess_slot(t);
        bool enc = m.enc || (m.svc>=0 && (m.svc&0x40));
        if(m.data_type==1){                              // Voice LC Header = 이 슬롯 새 통화 시작
            if(sl<0){ orphan=m; orphan_ms=t; return; }
            Call& c=cs[sl];
            if(c.rec_id) rec_close(c, sl);               // 이 슬롯 직전 통화가 안 닫혔으면 먼저 요약 방출
            c.ctx=m; c.ctx_ok=true; c.ctx_ms=t; c.meta_enc=enc;
        } else if(m.data_type==2){                       // Term LC = 이 슬롯 통화 끝
            if(sl<0) return;
            Call& c=cs[sl];
            if(c.rec_id){
                // 헤더를 못 봤거나(늦은 진입) 헤더 신원이 종료 LC 와 다르면 종료 LC 가 이 통화의 신원
                if(!c.ctx_ok || c.ctx.src_id!=m.src_id || c.ctx.dst_id!=m.dst_id){ c.ctx=m; c.ctx_ok=true; c.ctx_ms=t; }
                rec_close(c, sl); c.term_ms=t;
            } else { c.ctx_ok=false; c.meta_enc=false; }
        } else {
            if(sl>=0) cs[sl].meta_enc = cs[sl].meta_enc || enc;
        }
    };
    vdec.on_frame = [&](const dmr::DmrVoice::Frame& r){
        int64_t t = now_ms(); int sl = r.slot & 1;
        Call& c = cs[sl];
        if(!c.rec_id || t - c.last_ms > CALL_GAP_MS){
            if(c.term_ms && t - c.term_ms < 120) return;  // 종료 LC 직후 남은 프레임 — 새 통화로 열지 않는다
            rec_open(c, sl, t);                           // 새 통화 → 새 WAV
        }
        c.last_ms = t;
        bool play = !(act_slot>=0 && act_slot!=sl && t - cs[act_slot].last_ms <= CALL_GAP_MS);
        if(play) act_slot = sl;
        c.q_frames++; c.q_err += r.errs2;
        { float sg=ch.sq_sig.load(std::memory_order_relaxed); c.q_sig += sg; c.q_snr += sg - ch.sq_nf.load(std::memory_order_relaxed); }
        bool muted = r.enc==1 || (r.enc<0 && c.meta_enc);             // 헤더 못 본 통화(늦은 진입)는 메타 판정
        if(muted) return;                                             // 암호화 → 무음
        float e2 = 0.f;
        for(int i=0;i<160;i++){ float a = r.pcm[i] * (1.f/32768.f); e2 += a*a; }
        float rms = sqrtf(e2/160.f);
        if(c.agc_first){ c.agc_env = rms; c.agc_first = false; }
        c.agc_env = rms > c.agc_env ? c.agc_env + 0.3f*(rms-c.agc_env) : c.agc_env*0.995f;
        const float g = std::min(30.f, std::max(1.f, 0.3f / std::max(c.agc_env, 1e-6f)));
        short pcm[160];
        for(int i=0;i<160;i++) pcm[i] = (short)(32767.f * tanhf(r.pcm[i] * (g/32768.f)));
        if(c.fp){ fwrite(pcm,sizeof(short),160,c.fp); c.frames+=160; }   // 8kHz mono int16 녹음
        if(!play) return;
        for(int i=0;i<160;i++){
            float s = pcm[i] * (1.f/32768.f);
            if(s>1.f)s=1.f; else if(s<-1.f)s=-1.f;
            for(int j=1;j<=up;j++){ float al=(float)j/up;             // 선형보간 업샘플
                emit_audio(a_prev + (s-a_prev)*al); }
            a_prev = s;
        }
    };
    // Embedded LC: 헤더를 못 본 통화(늦은 진입·헤더 손실)도 음성 B–E 에 실린 LC 로 신원을 얻는다.
    // 헤더 신원이 이미 있으면 그대로 둔다 (헤더가 정본, Embedded LC 는 같은 값을 반복할 뿐).
    vdec.on_elc = [&](int sl, const uint8_t* lc){
        int flco = lc[0] & 0x3F;
        if(flco!=0x00 && flco!=0x03) return;
        Call& c = cs[sl & 1];
        if(!c.rec_id) return;
        bool enc = (lc[2] & 0x40) != 0;
        c.meta_enc = c.meta_enc || enc;
        if(c.ctx_ok) return;
        DmrRecord m{};
        m.ch=ch_idx; m.slot=(sl&1)+1; m.is_voice=true; m.data_type=-1; m.csbko=-1;
        m.flco=flco; m.call_type=dmr_flco_calltype(flco);
        m.fid=lc[1]; m.svc=lc[2]; m.enc=enc;
        m.dst_id=((uint32_t)lc[3]<<16)|((uint32_t)lc[4]<<8)|lc[5];
        m.src_id=((uint32_t)lc[6]<<16)|((uint32_t)lc[7]<<8)|lc[8];
        c.ctx=m; c.ctx_ok=true; c.ctx_ms=now_ms();
    };
    ch.ext_audio.store(true, std::memory_order_relaxed);   // DMR 이 채널 오디오 소유

    bewe_log_push(0,"DMR[%d] start: %.4f MHz  BW=%.1f kHz  decim=%u(%dx%d) taps=%d+%d out=%u Hz (%.2f sps)\n",
        ch_idx,(ch.s+ch.e)/2.0f, bw_hz/1000.f, decim, ddc.d1(), ddc.d2(), ddc.taps1(), ddc.taps2(),
        out_sr, (double)out_sr/4800.0);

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
    long last_diag_frames=0;
    bool gate_prev=false;   // 스컬치 게이트 이전상태 (AM/FM 과 동일 sq_gate 사용)
    bool hold_prev=false;   // Holding 이전상태 (전환 edge 에서만 runtime freeze/resume)
    bool idle_skip=false;   // 무신호 스킵 상태 — 복귀 시 워커 DSP 리셋 (demod.cpp 와 동형)

    // 프런트엔드(혼합/IIR/decimator/RRC) 상태 clear — idle→active, MAX_LAG 점프에서 공용.
    auto reset_frontend=[&](){
        ddc.reset(); prev_i=prev_q=0;
        std::fill(rhist,rhist+61,0.f); rpos=0;
    };

    while(!worker_stop_req(ch_idx) && !v.sdr_stream_error.load() && ch.filter_active){
        // ── Holding(CF 범위 밖): 복조 불가 → 무거운 DDC 루프 건너뛰고 연산 정지.
        //    runtime 누적도 freeze. read-ptr 만 wp 로 당겨 복귀 시 lag 폭주/스테일 방지.
        bool hold = ch.dem_paused.load(std::memory_order_relaxed);
        if(hold != hold_prev){
            bewe_mod_host_ch_hold(ch_idx, hold);
            if(hold){   // 진입 엣지 1회만 리셋 — hold 중엔 feed() 없고 reset 멱등이라 매 20ms 반복 불필요
                if(gate_prev){ dec.clear_voice(); a_prev=0.f; gate_prev=false; gate_off_ms=0; }
                close_all(); dec.reset(); vdec.reset();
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
        if(gate_prev && !gate){ dec.clear_voice(); a_prev=0.f; close_all(); gate_off_ms=0; }  // 통화 끝 → WAV 닫기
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
            float oi,oq;
            if(!ddc.push(mi,mq,oi,oq)) continue;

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
            if(frames!=last_diag_frames){   // 변화 없으면 안 찍음 (채널당 10초 반복 스팸)
                bewe_log_push(0,"DMR[%d] diag: records=%ld\n", ch_idx, frames);
                last_diag_frames=frames;
            }
            last_diag=t;
        }
    }
    close_all();                                            // 종료 시 녹음 마무리
    ch.ext_audio.store(false, std::memory_order_relaxed);   // FM 오디오 복귀
    if(!worker_stop_req(ch_idx)) worker_natural_exit(v, ch_idx);
    bewe_log_push(0,"DMR[%d] stop\n",ch_idx);
}

} // namespace dmr_mod
