#pragma once
#include "config.hpp"
#include <fftw3.h>
#include <cstdint>
#include <cstdio>
#include <cmath>
#include <cstring>
#include <string>
#include <vector>
#include <thread>
#include <mutex>
#include <atomic>
#include <functional>

// ── Oscillator ────────────────────────────────────────────────────────────
struct Oscillator {
    float re=1,im=0,dre=1,dim=0; int cnt=0;
    static constexpr int NORM=4096;
    void set_freq(double freq_hz,double sr){
        double w=-2.0*M_PI*freq_hz/sr;
        dre=(float)cos(w); dim=(float)sin(w); re=1; im=0; cnt=0;
    }
    // 위상을 유지한 채 주파수만 바꾼다 — 도플러 추적처럼 자주 갱신할 때 set_freq 를
    // 쓰면 갱신마다 위상이 0 으로 튀어 코히어런트 복조가 깨진다.
    void retune(double freq_hz,double sr){
        double w=-2.0*M_PI*freq_hz/sr;
        dre=(float)cos(w); dim=(float)sin(w);
    }
    inline void mix(float si,float sq,float& mi,float& mq){
        mi=si*re-sq*im; mq=si*im+sq*re;
        float nr=re*dre-im*dim, ni=re*dim+im*dre; re=nr; im=ni;
        if(++cnt>=NORM){ float m=1.0f/sqrtf(re*re+im*im+1e-30f); re*=m; im*=m; cnt=0; }
    }
};

// ── 1st-order IIR low-pass filter ─────────────────────────────────────────
struct IIR1 {
    float a=0,b=1,s=0;
    void set(double cn){ a=(float)exp(-2.0*M_PI*cn); b=1-a; }
    inline float p(float x){ s=a*s+b*x; return s; }
};

// ── Raw IQ writer (interleaved int16 I,Q — SigMF .sigmf-data) ──────────────
// 헤더 없음. 중심주파수/시각/SR 등 메타는 별도 .sigmf-meta 파일이 담는다.
struct WAVWriter {
    FILE*    fp=nullptr;
    uint32_t sample_rate=0;
    uint64_t num_samples=0;
    std::vector<int16_t> buf;
    static constexpr size_t BUF_FRAMES=65536;

    bool open(const std::string& fn, uint32_t sr){
        fp=fopen(fn.c_str(),"wb"); if(!fp) return false;
        sample_rate=sr; num_samples=0; buf.reserve(BUF_FRAMES*2); return true;
    }
    void push(int16_t i,int16_t q){
        buf.push_back(i); buf.push_back(q); ++num_samples;
        if(buf.size()>=BUF_FRAMES*2) flush();
    }
    void flush(){
        if(!fp||buf.empty()) return;
        fwrite(buf.data(),2,buf.size(),fp);
        buf.clear();
        fflush(fp);
    }
    void close(){ flush(); if(!fp) return; fclose(fp); fp=nullptr; }
};

// ── Per-channel state ─────────────────────────────────────────────────────
struct Channel {
    // Filter geometry (absolute MHz)
    float s=0, e=0;
    bool  filter_active=false;
    bool  selected=false;
    char  owner[32]={};   // creator ID (empty = unknown)

    enum DemodMode{ DM_NONE=0, DM_AM, DM_FM } mode=DM_NONE;

    int   pan=0;   // -1=L  0=both  1=R
    // audio_mask: bit0=host local, bit_i=operator_i gets audio
    std::atomic<uint32_t> audio_mask{0x1};  // default: host only

    // Demod thread (음성)
    std::atomic<bool>   dem_run{false};
    std::atomic<bool>   dem_stop_req{false};
    std::thread         dem_thr;
    std::atomic<size_t> dem_rp{0};
    std::atomic<bool>   dem_paused{false};        // 주파수 범위 벗어나 자동 pause됨 (Holding)
    DemodMode           dem_paused_mode=DM_NONE;  // pause 직전 mode 보존

    // IQ-only thread (demod 우회 — 채널 BW만큼 LPF + decim 후 wav)
    std::atomic<bool>   iq_only_run{false};
    std::atomic<bool>   iq_only_stop_req{false};
    std::thread         iq_only_thr;
    std::atomic<size_t> iq_only_rp{0};

    // Per-channel audio ring (float mono)
    static constexpr size_t AR_SZ   = 16384;
    static constexpr size_t AR_MASK = AR_SZ-1;
    float ar[AR_SZ]={};
    std::atomic<size_t> ar_wp{0};
    std::atomic<size_t> ar_rp{0};

    void push_audio(float v){
        size_t w=ar_wp.load(std::memory_order_relaxed);
        ar[w&AR_MASK]=v;
        ar_wp.store(w+1,std::memory_order_release);
    }
    bool pop_audio(float& v){
        size_t r=ar_rp.load(std::memory_order_relaxed);
        size_t w=ar_wp.load(std::memory_order_acquire);
        if(r==w) return false;
        v=ar[r&AR_MASK];
        ar_rp.store(r+1,std::memory_order_release);
        return true;
    }
    size_t audio_avail(){
        return ar_wp.load(std::memory_order_acquire)-ar_rp.load(std::memory_order_relaxed);
    }
    // 외부 디코더(DMR 음성 등)가 오디오를 소유 → demod 워커는 FM/AM 오디오 push 억제.
    // (4FSK 를 FM 복조하면 잡음 → DMR 디코드 음성으로 대체. 음성 없을 땐 무음=스컬치)
    std::atomic<bool> ext_audio{false};

    // ── Audio recording (demod 스레드 내에서만 접근) ──────────────────────
    static constexpr size_t REC_BUF_FRAMES = 2048;  // 일괄 fwrite 단위 (샘플당 fwrite 방지)
    std::atomic<bool> audio_rec_on{false};
    FILE*             audio_rec_fp      = nullptr;
    uint64_t          audio_rec_frames  = 0;
    uint32_t          audio_rec_sr      = 0;
    std::string       audio_rec_path;
    std::vector<int16_t> audio_rec_buf;  // 기록 스테이징 (worker 스레드 전용)

    // 스컬치 기반 녹음 상태머신 (worker 스레드 전용)
    enum SqRecState : int { SQR_IDLE=0, SQR_RECORDING=1, SQR_TAIL=2 };
    int      sqr_state       = SQR_IDLE;
    uint32_t sqr_tail_remain = 0;

    // mono int16 WAV 헤더 기록 (open / close 시 호출)
    void audio_rec_write_wav_hdr(FILE* fp, uint32_t sr, uint64_t frames){
        auto w32=[&](uint32_t v){ fwrite(&v,4,1,fp); };
        auto w16=[&](uint16_t v){ fwrite(&v,2,1,fp); };
        uint32_t db=(uint32_t)(frames*2);
        fwrite("RIFF",1,4,fp); w32(36+db); fwrite("WAVE",1,4,fp);
        fwrite("fmt ",1,4,fp); w32(16); w16(1); w16(1); // PCM, mono
        w32(sr); w32(sr*2); w16(2); w16(16);
        fwrite("data",1,4,fp); w32(db);
    }

    // 녹음 버퍼/fp 를 만지는 중인 워커 수. stop_*_rec 은 on 플래그를 내린 뒤 0 이 될 때까지
    // 기다렸다가 drain/fclose 한다 (Dekker: 워커 inc→on 재확인, stop 은 on=false→inflight 확인; seq_cst).
    std::atomic<int> rec_inflight{0};
    // start_/stop_ iq·audio rec 직렬화 (제어 경로 전용 — 샘플 워커는 잡지 않는다).
    // 없으면 진행 중 stop 이 새 start 의 fp 를 fclose 하거나 iq_only_thr 를 이중 join 한다.
    // 락 순서: rec_ctl_mtx → rec_entries_mtx (안에서 rec_entries_mtx 를 잡는다).
    std::mutex rec_ctl_mtx;
    struct RecInflight {
        std::atomic<int>& n;
        explicit RecInflight(std::atomic<int>& c) : n(c) { n.fetch_add(1); }
        ~RecInflight(){ n.fetch_sub(1, std::memory_order_release); }
    };

    // demod worker에서 호출: 스컬치 기반 녹음 상태머신
    inline void maybe_rec_audio(float out, bool gate_open){
        if(!audio_rec_on.load(std::memory_order_relaxed)) return;   // 비녹음 fast path
        RecInflight rg(rec_inflight);
        if(!audio_rec_on.load()) return;
        if(!audio_rec_fp) return;
        if(dem_paused.load(std::memory_order_relaxed)) return; // Holding 중 쓰기 정지

        uint32_t tail_samples = audio_rec_sr; // 1초

        switch(sqr_state){
        case SQR_IDLE:
            if(!gate_open) return;
            sqr_state = SQR_RECORDING;
            break;
        case SQR_RECORDING:
            if(!gate_open){
                sqr_state = SQR_TAIL;
                sqr_tail_remain = tail_samples;
            }
            break;
        case SQR_TAIL:
            if(gate_open){
                sqr_state = SQR_RECORDING;
            } else if(sqr_tail_remain == 0){
                sqr_state = SQR_IDLE;
                return;
            } else {
                sqr_tail_remain--;
            }
            break;
        }

        int16_t s16=(int16_t)(out<-1.f?-32767:out>1.f?32767:(int)(out*32767.f));
        // 샘플당 fwrite(스레드세이프 락 포함) 대신 REC_BUF_FRAMES 단위 일괄 기록
        audio_rec_buf.push_back(s16);
        audio_rec_frames++;
        if(audio_rec_buf.size() >= REC_BUF_FRAMES){
            fwrite(audio_rec_buf.data(),2,audio_rec_buf.size(),audio_rec_fp);
            audio_rec_buf.clear();
        }
    }

    // stop 경로(작성 스레드 정지 확인 후)에서 잔여 버퍼를 파일에 밀어넣는다
    inline void audio_rec_drain(){
        if(audio_rec_fp && !audio_rec_buf.empty())
            fwrite(audio_rec_buf.data(),2,audio_rec_buf.size(),audio_rec_fp);
        audio_rec_buf.clear();
    }

    // ── Per-channel IQ recording (demod 스레드 내에서만 접근) ────────────
    std::atomic<bool> iq_rec_on{false};
    std::atomic<bool> iq_rec_force_all{false}; // true면 squelch와 무관하게 전 구간 녹음 (예약 녹음용)
    FILE*             iq_rec_fp      = nullptr;
    std::vector<int16_t> iq_rec_buf;   // 기록 스테이징 (worker 스레드 전용)
    uint64_t          iq_rec_frames  = 0;
    uint32_t          iq_rec_sr      = 0;
    float             iq_rec_gain    = 1.f;   // 입력(hw.iq_scale 정규화) → ring 풀스케일 정규화 (start_iq_rec 이 설정)
    std::string       iq_rec_path;
    // 이 녹음의 유일한 작성자: true = dem_worker(demod-piggyback), false = iq_only_worker.
    // 둘이 같은 iq_rec_buf/fp 에 쓰면 안 된다. start_iq_rec 이 iq_rec_on 을 올리기 전에 정한다.
    std::atomic<bool> iq_rec_by_dem{false};
    int      iq_sqr_state       = SQR_IDLE;
    uint32_t iq_sqr_tail_remain = 0;

    // 라이브 IQ 녹음은 raw int16 stereo(.sigmf-data)로 append. 헤더 없음.
    // 메타(cf/시각/SR)는 .sigmf-meta 파일이 담는다 (start_iq_rec에서 생성).
    // from_dem: 호출자가 dem_worker 인지. 작성자가 아니면 버린다 (on 재확인 뒤에 읽어야
    // 그 녹음의 iq_rec_by_dem 이 보인다 — start 가 플래그를 on 보다 먼저 쓴다).
    inline void maybe_rec_iq(float fi, float fq, bool gate_open, bool from_dem){
        if(!iq_rec_on.load(std::memory_order_relaxed)) return;   // 비녹음 fast path
        RecInflight rg(rec_inflight);
        if(!iq_rec_on.load()) return;
        if(iq_rec_by_dem.load(std::memory_order_relaxed) != from_dem) return;
        if(!iq_rec_fp) return;
        if(dem_paused.load(std::memory_order_relaxed)) return; // Holding 중 쓰기 정지
        // 예약 녹음(force_all): squelch 무시하고 전 구간 실신호 녹음
        bool force = iq_rec_force_all.load(std::memory_order_relaxed);
        uint32_t tail_samples = iq_rec_sr; // 1 second silence tail (신호 분리용)
        bool write_silence = false;
        if(!force){
            switch(iq_sqr_state){
            case SQR_IDLE:
                if(!gate_open) return;          // 신호 없으면 아무것도 안 씀
                iq_sqr_state = SQR_RECORDING;   // 신호 시작 → 실신호 녹음 시작
                break;
            case SQR_RECORDING:
                if(!gate_open){
                    // 신호 끝 → silence tail 1초 시작 (이번 sample부터 0으로 채움)
                    iq_sqr_state = SQR_TAIL;
                    iq_sqr_tail_remain = tail_samples;
                    write_silence = true;
                }
                break;
            case SQR_TAIL:
                if(gate_open){
                    // 1초 안에 새 신호 → tail 중단, 다시 실신호
                    iq_sqr_state = SQR_RECORDING;
                } else if(iq_sqr_tail_remain == 0){
                    iq_sqr_state = SQR_IDLE;    // 1초 silence 완료
                    return;
                } else {
                    iq_sqr_tail_remain--;
                    write_silence = true;       // tail 동안 silence(0) write
                }
                break;
            }
        }
        auto c16=[](float v)->int16_t{ return (int16_t)(v<-1.f?-32767:v>1.f?32767:(int)(v*32767.f)); };
        int16_t si = write_silence ? 0 : c16(fi*iq_rec_gain);
        int16_t sq = write_silence ? 0 : c16(fq*iq_rec_gain);
        // 샘플당 fwrite 2회 대신 REC_BUF_FRAMES 단위 일괄 기록
        iq_rec_buf.push_back(si);
        iq_rec_buf.push_back(sq);
        iq_rec_frames++;
        bool flush_due = (iq_rec_frames & 0xFFFF) == 0;
        if(iq_rec_buf.size() >= REC_BUF_FRAMES*2 || flush_due){
            fwrite(iq_rec_buf.data(),2,iq_rec_buf.size(),iq_rec_fp);
            iq_rec_buf.clear();
            // 매 65536 샘플마다 flush (녹음 중 실시간 분석 가능 — raw라 헤더 갱신 불필요)
            if(flush_due) fflush(iq_rec_fp);
        }
    }

    // stop 경로(작성 스레드 정지 확인 후)에서 잔여 버퍼를 파일에 밀어넣는다
    inline void iq_rec_drain(){
        if(iq_rec_fp && !iq_rec_buf.empty())
            fwrite(iq_rec_buf.data(),2,iq_rec_buf.size(),iq_rec_fp);
        iq_rec_buf.clear();
    }

    // Squelch (UI 스레드에서 FFT 기반으로 중앙 관리)
    std::atomic<float> sq_threshold{-50.0f};
    // sq_nf = 채널 대역 안 잡음바닥 추정 (dBFS). sq_sig - sq_nf 가 곧 대역내 SNR 이다.
    // 초기값을 0 으로 두면 안 된다 — 첫 갱신 전에 SNR 을 읽는 쪽이 -120 dB 같은
    // 값을 보고 "잡음뿐" 으로 오판한다. sq_sig 와 같은 바닥에서 출발시켜 SNR 0 으로
    // 읽히게 한다 (모르는 상태 = 판단 보류).
    std::atomic<float> sq_sig{-120.0f}, sq_nf{-120.0f};
    std::atomic<bool>  sq_gate{false};
    std::atomic<bool>  sq_calibrated{false};
    // 사용자가 직접 조정한 임계값이면 true — autoscale 재캘리브레이션에서 제외.
    std::atomic<bool>  sq_manual{false};
    // new-row guard: 같은 FFT 행을 여러 프레임 재스캔하지 않도록 peak 캐시 (UI 스레드 전용)
    float sq_cached_peak = -120.0f;
    float sq_cached_nf   = -120.0f;      // 같은 행/대역의 잡음바닥 (peak 와 함께 캐시)
    float sq_scan_s = 0, sq_scan_e = 0;  // 캐시가 유효한 대역 (s/e 변하면 무효)
    // 캘리브레이션 (UI 스레드 전용)
    int   sq_calib_cnt = 0;
    float sq_calib_buf[60] = {};  // ~1초 (GUI 60fps) / ~1.2초 (CLI 50Hz)
    int   sq_gate_hold = 0;      // gate hold 카운터 (프레임 단위)
    float sq_last_close_t = -10.f; // 게이트 마지막 닫힌 시점 (ImGui::GetTime)
    bool  sq_gate_prev = false;  // 이전 프레임 게이트 상태

    // ── 에너지 디텍션 (Detect 모드) ───────────────────────────────────────
    // 복조 없는 채널을 선택하고 D키 → det_on. 그 채널 대역이 탐색 구간이 되고,
    // 대역 안에서 sq_threshold 를 넘는 최강 구간이 나오면 s/e 를 그 폭으로 좁히고
    // (det_locked) AM/FM 자동 복조 시작. 신호가 끊기면 원래 폭(det_s/det_e)으로 복귀.
    std::atomic<bool> det_on{false};
    std::atomic<bool> det_locked{false};
    float det_s = 0, det_e = 0;   // 사용자가 그린 원래 탐색 대역 (복귀용)
    int   det_hold = 0;           // lock 유지 홀드 카운터 (프레임)
    // ── per-bin 기준선 (baseline) ──────────────────────────────────────────
    // Detect 는 "간헐 버스트"를 잡는 기능이다 (연속 신호는 사용자가 수동으로 필터를 건다).
    // 그래서 arm 시점에 탐색 대역의 스펙트럼을 1초간 bin 별로 평균내어 기준선으로 굳히고,
    // 이후엔 그 기준선을 DET_MARGIN_DB 넘는 것만 신호로 본다.
    // 상시 켜져 있는 것(인접 방송국 / 스퍼 / DC 스파이크 / 대역별 노이즈 기울기)은 전부
    // 기준선 안에 들어가므로 자동으로 무시된다 — 대역 공통 스칼라 임계로는 불가능했던 동작.
    // 기준선이 확정되기 전에는 lock 하지 않는다.
    std::vector<float> det_base;      // bin 별 기준선 dB (확정 후)
    std::vector<double> det_base_acc; // 수집 중 bin 별 누적합
    int     det_base_rows = 0;        // 수집한 행 수
    int64_t det_base_t0_ms = 0;       // 수집 시작 시각 (steady ms)
    bool    det_base_ready = false;
    // 기준선이 유효한 조건 — 하나라도 달라지면 재수집 (SDR 재튜닝/대역변경/FFT 크기변경)
    float    det_base_s = 0, det_base_e = 0;
    uint64_t det_base_cf = 0;
    uint32_t det_base_sr = 0;
    int      det_base_fft = 0;
    int64_t  det_base_track_ms = 0;   // 기준선 EMA 추적의 직전 갱신 시각 (0 = 아직)
    void det_base_reset(){
        det_base.clear(); det_base_acc.clear();
        det_base_rows = 0; det_base_t0_ms = 0; det_base_ready = false;
        det_base_s = det_base_e = 0;
        det_base_cf = 0; det_base_sr = 0; det_base_fft = 0;
        det_base_track_ms = 0;
    }
    // lock 중 폭은 넓어지기만 한다 (한 교신의 최대 폭 유지). 다만 노이즈 스파이크 한 번으로
    // 넓어지지 않도록, 대역 밖 신호가 연속 관측된 프레임 수를 세고 그동안의 최대치를 모아둔다.
    int   det_ext_cnt = 0;
    float det_ext_s = 0, det_ext_e = 0;

    // ── 디코더 전용 게이트 (dec_gate) ─────────────────────────────────────
    // 오디오용 sq_gate 보다 훨씬 관대: EMA(sq_sig) 가 아닌 raw 행 peak 기준 +
    // thr-DEC_GATE_MARGIN_DB 임계 + 긴 hold. 무신호 구간에서 디코드 워커가
    // 풀레이트 DDC 를 건너뛰되(배터리), 약신호 버스트는 놓치지 않게 하는 목적.
    // 열림 순간 워커가 IQ ring 을 되감아(pre-roll) 버스트 선두를 복원한다.
    // 기본 true(열림) — 캘리브레이션 전/미지원 상태에서는 항상 통과시켜 안전.
    std::atomic<bool>    dec_gate{true};
    std::atomic<int64_t> dec_gate_until_ms{0};  // hold 만료 (steady ms). reset_slot 이 타 스레드에서
                                               // 쓰므로 atomic (스퀄치 스레드와 레이스 방지)

    // Filter move-drag state
    bool  move_drag=false;
    float move_anchor=0;
    float move_s0=0, move_e0=0;

    // Filter resize-drag state
    bool  resize_drag=false;
    int   resize_side=0;  // -1=left edge, +1=right edge

    // 채널 슬롯 재사용 시 모든 비-스레드 상태를 초기값으로 복원
    void reset_slot(){
        s=0; e=0;
        filter_active=false;
        selected=false;
        memset(owner, 0, sizeof(owner));
        mode=DM_NONE;
        pan=0;
        audio_mask.store(0x1);
        // demod 스레드는 호출 전에 stop_dem로 정리할 것
        dem_rp.store(0);
        dem_paused.store(false);
        dem_paused_mode=DM_NONE;
        iq_only_rp.store(0);
        // audio ring
        ar_wp.store(0);
        ar_rp.store(0);
        // audio recording
        sqr_state=SQR_IDLE;
        sqr_tail_remain=0;
        // iq recording
        iq_sqr_state=SQR_IDLE;
        iq_sqr_tail_remain=0;
        iq_rec_force_all.store(false);
        // squelch
        sq_threshold.store(-50.0f);
        sq_sig.store(-120.0f);
        sq_nf.store(-120.0f);
        sq_gate.store(false);
        sq_calibrated.store(false);
        sq_manual.store(false);
        sq_cached_peak=-120.0f; sq_scan_s=0; sq_scan_e=0;
        sq_calib_cnt=0;
        memset(sq_calib_buf, 0, sizeof(sq_calib_buf));
        sq_gate_hold=0;
        dec_gate.store(true); dec_gate_until_ms.store(0);   // 디코더 게이트는 열림으로 리셋
        // detect
        det_on.store(false); det_locked.store(false);
        det_s=0; det_e=0; det_hold=0;
        det_ext_cnt=0; det_ext_s=0; det_ext_e=0;
        det_base_reset();
        // drag state
        move_drag=false;
        move_anchor=0;
        move_s0=0; move_e0=0;
        resize_drag=false;
        resize_side=0;
    }

    Channel()=default;
    Channel(const Channel&)=delete;
    Channel& operator=(const Channel&)=delete;
};

// ── DSP helpers ───────────────────────────────────────────────────────────
// Nuttall window: -93dB sidelobe suppression (vs Hann -31dB)
// Pre-compute Nuttall window into float buffer (for VOLK multiply)
static inline void fill_nuttall_window(float* buf, int n){
    const double a0=0.355768, a1=0.487396, a2=0.144232, a3=0.012604;
    for(int i=0;i<n;i++){
        double x=2.0*M_PI*i/(n-1);
        buf[i]=(float)(a0 - a1*cos(x) + a2*cos(2*x) - a3*cos(3*x));
    }
}

static inline uint32_t optimal_iq_sr(uint32_t main_sr, float bw_hz){
    float target=bw_hz*2.8f; if(target<10000) target=10000;
    uint32_t decim=(uint32_t)(main_sr/target); if(decim<1) decim=1;
    return main_sr/decim;
}

// ── ring 소비 워커의 lag 리미터 임계 ──────────────────────────────────────
// 기본 80 ms. "워커가 정말 못 따라간다" 를 판정하는 값이라 평소엔 이걸로 충분하다.
//
// 단 캡처가 버스트로 공급하는 백엔드에선 버스트 하나가 이 값을 그냥 넘는다.
// KrakenSDR 이 그렇다 — heimdall 이 1,048,576 샘플(2.4 MSPS 에서 437 ms)을 한 번에
// ring 에 넣으므로, 80 ms 기준이면 프레임이 올 때마다 "과부하" 로 오판해 대부분을
// 버린다 (실측: 오디오가 필요량의 5% 인 1.2 KB/s 만 나와 뚝뚝 끊겼다).
// 그래서 버스트 2개분을 담을 수 있게 올리고, ring wrap 을 피하려 용량 절반으로 막는다.
//
// keep 은 리미터가 실제로 발동했을 때 남길 양이다. 버스트 하나는 남겨야 다음
// 프레임이 도착하자마자 또 리미터를 때리지 않는다.
static inline size_t ring_max_lag(uint32_t main_sr, uint32_t burst_samples){
    size_t lag = (size_t)(main_sr * 0.08);
    if(burst_samples){
        const size_t need = (size_t)burst_samples * 2;
        if(lag < need) lag = need;
    }
    if(lag > IQ_RING_CAPACITY/2) lag = IQ_RING_CAPACITY/2;
    return lag;
}
static inline size_t ring_keep_after_lag(uint32_t main_sr, uint32_t burst_samples){
    size_t keep = (size_t)(main_sr * 0.02);
    if(burst_samples && keep < burst_samples) keep = burst_samples;
    return keep;
}

static inline void demod_rates(uint32_t main_sr, float bw_hz,
                                uint32_t& inter_sr, uint32_t& audio_decim, uint32_t& cap_decim){
    float min_inter=bw_hz*3.0f;
    if(min_inter<(float)AUDIO_SR) min_inter=(float)AUDIO_SR;
    uint32_t ad=(uint32_t)ceilf(min_inter/AUDIO_SR); if(ad<1) ad=1;
    uint32_t isr=AUDIO_SR*ad;
    uint32_t cd=main_sr/isr; if(cd<1) cd=1;
    inter_sr=isr; audio_decim=ad; cap_decim=cd;
}