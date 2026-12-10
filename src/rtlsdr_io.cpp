#include "fft_viewer.hpp"
#include "net_server.hpp"
#include "long_waterfall.hpp"
#include <volk/volk.h>
#include <cstring>
#include <cstdio>
#include <cstdlib>
#include <algorithm>
#include <chrono>
#include <thread>
#include <rtl-sdr.h>
#include <fcntl.h>
#include <unistd.h>
#include <mutex>

extern std::mutex g_sdr_dev_mtx;   // hw_detect.cpp — set_gain 과 핸들 close 직렬화
extern std::atomic<uint32_t> g_cap_gen;   // hw_detect.cpp — 버린 캡처 스레드 세대

// RTL-SDR V4 고정 파라미터
static constexpr uint32_t RTL_SAMPLE_RATE = 2560000;  // 2.56 MSPS (3.2M 은 USB/Pi 에서 샘플드롭 잦음)
static constexpr int      RTL_BUF_COUNT   = 32;       // async 버퍼 수
static constexpr int      RTL_BUF_LEN     = 16384;    // 버퍼당 바이트 (8192 IQ샘플)

// ── RTL-SDR 초기화 ────────────────────────────────────────────────────────
bool FFTViewer::initialize_rtlsdr(float cf_mhz){
    uint32_t dev_count = rtlsdr_get_device_count();
    if(dev_count == 0){ fprintf(stderr,"RTL-SDR: no device found\n"); return false; }

    // 디바이스 선택: BEWE_RTL_SERIAL(시리얼) > BEWE_RTL_INDEX(인덱스) > 0(기본).
    // 멀티 동글 환경(예: DGS-4)에서 특정 동글을 시리얼로 고정. 단일 동글은 기본 0.
    //
    // BEWE_RTL_SERIAL=none|off|- 은 "이 기지에서 RTL 을 절대 열지 마라"는 뜻이다.
    // KrakenSDR 이 꽂힌 기지에서 필요하다 — 동글 5개는 heimdall DAQ 소유라
    // BEWE 가 하나라도 집으면 방탐 체인이 통째로 못 뜬다.
    int dev_idx = 0;
    if(const char* s = getenv("BEWE_RTL_SERIAL")){
        if(strcmp(s,"none")==0 || strcmp(s,"off")==0 || strcmp(s,"-")==0){
            bewe_log_push(2,"RTL-SDR: disabled by BEWE_RTL_SERIAL=%s\n", s);
            rtl_set_owned_serial(nullptr);
            return false;
        }
        int gi = rtlsdr_get_index_by_serial(s);
        if(gi < 0){
            // 예전엔 여기서 idx 0 으로 조용히 폴백했다. 고정이 고정이 아니었고,
            // 동글이 여러 개면 "아무거나 하나"를 집는 결과가 됐다 — 실제로 이게
            // heimdall DAQ 의 동글을 강탈해 DAQ 기동 실패를 일으켰다.
            // 명시 지정이 안 맞으면 아무것도 열지 않는다.
            bewe_log_push(2,"RTL-SDR: serial '%s' not found among %u device(s) - "
                            "refusing to open an arbitrary one\n", s, dev_count);
            rtl_set_owned_serial(nullptr);
            return false;
        }
        dev_idx = gi;
        bewe_log_push(0,"RTL-SDR: serial '%s' -> idx %d\n", s, gi);
    } else if(const char* xi = getenv("BEWE_RTL_INDEX")){
        dev_idx = atoi(xi);
        bewe_log_push(0,"RTL-SDR: idx %d (env)\n", dev_idx);
    }
    // 지역에서 열고 락 안에서 대입 — 버린 캡처 스레드가 종료 시 락 아래 dev_rtl 을
    // 자기 핸들과 비교·정리한다 (bladerf_io.cpp initialize_bladerf 와 같은 이유).
    rtlsdr_dev_t* nd = nullptr;
    int r = rtlsdr_open(&nd, dev_idx);
    if(r < 0){
        fprintf(stderr,"RTL-SDR: open failed idx %d (%d)\n", dev_idx, r);
        rtl_set_owned_serial(nullptr);
        return false;
    }
    { std::lock_guard<std::mutex> lk(g_sdr_dev_mtx); dev_rtl = nd; }
    // 실패 경로: 락 아래 닫고 null (set_gain 과 직렬화)
    auto fail_close = [&](){
        std::lock_guard<std::mutex> lk(g_sdr_dev_mtx);
        if(dev_rtl == nd) dev_rtl = nullptr;
        rtlsdr_close(nd);
    };

    // 실제로 연 동글의 EEPROM 시리얼을 기록한다. USB 리셋/파워사이클이 이걸로
    // 대상을 좁힌다 — 없으면 후보가 2개 이상일 때 리셋 자체를 거부한다.
    // (동글 5개짜리 KrakenSDR 환경에서 "첫 번째"를 잡으면 남의 DAQ 가 죽는다.)
    {
        char mfr[256]={}, prod[256]={}, ser[256]={};
        if(rtlsdr_get_device_usb_strings((uint32_t)dev_idx, mfr, prod, ser) == 0 && ser[0]){
            rtl_set_owned_serial(ser);
            bewe_log_push(0,"RTL-SDR: idx %d serial '%s' (USB reset scoped to it)\n", dev_idx, ser);
        } else {
            rtl_set_owned_serial(nullptr);
            bewe_log_push(2,"RTL-SDR: idx %d serial unreadable - USB reset will refuse "
                            "if more than one 0bda:2838 is present\n", dev_idx);
        }
    }

    // 샘플레이트 설정
    r = rtlsdr_set_sample_rate(dev_rtl, RTL_SAMPLE_RATE);
    if(r < 0){ fprintf(stderr,"RTL-SDR: set_sample_rate failed\n"); fail_close(); return false; }
    uint32_t actual_sr = rtlsdr_get_sample_rate(dev_rtl);

    // Direct Sampling: HF (<24MHz) 시 Q-branch 자동 전환
    if(cf_mhz < 24.0f){
        rtlsdr_set_direct_sampling(dev_rtl, 2);  // Q-branch
        bewe_log_push(0,"RTL-SDR: Direct Sampling ON (Q-branch) for HF\n");
    } else {
        rtlsdr_set_direct_sampling(dev_rtl, 0);  // 일반 모드
    }

    // 주파수 설정
    r = rtlsdr_set_center_freq(dev_rtl, (uint32_t)(cf_mhz * 1e6));
    if(r < 0){ fprintf(stderr,"RTL-SDR: set_center_freq failed\n"); fail_close(); return false; }

    // 튜너 BW 자동 (0 = 샘플레이트 기준 자동)
    rtlsdr_set_tuner_bandwidth(dev_rtl, 0);

    // 수동 게인 모드, 39.6 dB
    rtlsdr_set_tuner_gain_mode(dev_rtl, 1);
    rtlsdr_set_tuner_gain(dev_rtl, RTLSDR_RX_GAIN_TENTHS);

    // RTL AGC 끄기 (Manual Gain Control만 사용)
    rtlsdr_set_agc_mode(dev_rtl, 0);

    // 버퍼 초기화
    rtlsdr_reset_buffer(dev_rtl);

    hw = make_rtlsdr_config(actual_sr);
    // 재초기화에서는 운용자 gain 을 지킨다 (bladerf_io.cpp 와 동일 이유).
    if(gain_db <= 0.f) gain_db = hw.gain_default;

    bewe_log_push(0,"RTL-SDR: %.2f MHz  %.3f MSPS  gain %.1f dB\n",
           cf_mhz, actual_sr/1e6, RTLSDR_RX_GAIN_TENTHS/10.0);

    // FFT 헤더
    std::memcpy(header.magic,"FFTD",4);
    fft_input_size = fft_size / FFT_PAD_FACTOR;
    header.version=1; header.fft_size=fft_size; header.sample_rate=actual_sr;
    header.center_frequency=(uint64_t)(cf_mhz*1e6);
    live_cf_hz.store((uint64_t)(cf_mhz*1e6), std::memory_order_release);
    time_average=hw.compute_time_average(fft_input_size);
    header.time_average=time_average; header.num_ffts=0;
    // 양자화 창은 재접속에서 살린다. 기본값으로 되돌리면 HIST 가 한 번 갈리고,
    // 2초 뒤 오토스케일이 같은 값을 다시 잡으며 또 갈린다 (실측 2026-08-13 DGS-2:
    // USB 타임아웃 65회 -> 파일 108조각). 첫 기동에서만 기본값을 넣는다.
    if(!quant_window_valid){ header.power_min=-100; header.power_max=0; }
    fft_data.resize((size_t)FFT_HISTORY_ROWS*fft_size);
    current_spectrum.resize(fft_size,-100.0f);

    display_power_min=-100; display_power_max=0;
    if(fft_plan){ bewe_fftw_destroy(fft_plan); fft_plan=nullptr; }
    if(fft_in)  { fftwf_free(fft_in);  fft_in=nullptr; }
    if(fft_out) { fftwf_free(fft_out); fft_out=nullptr; }
    fft_in =fftwf_alloc_complex(fft_size);
    fft_out=fftwf_alloc_complex(fft_size);
    memset(fft_in, 0, fft_size*sizeof(fftwf_complex));
    fft_plan=bewe_fft_plan(fft_size,fft_in,fft_out,FFTW_FORWARD,/*learn=*/true);
    memset(fft_in, 0, fft_size*sizeof(fftwf_complex));
    // Pre-compute Nuttall window + VOLK mag_sq buffer
    if(win_buf) free(win_buf);
    win_buf=(float*)volk_malloc(fft_input_size*sizeof(float), volk_get_alignment());
    fill_nuttall_window(win_buf, fft_input_size);
    if(mag_sq_buf) volk_free(mag_sq_buf);
    mag_sq_buf=(float*)volk_malloc(fft_size*sizeof(float), volk_get_alignment());
    ring.resize(IQ_RING_CAPACITY*2,0);
    autoscale_req.store(true, std::memory_order_relaxed); // SDR (재)시작 시 자동 autoscale
    return true;
}

// ── 공통 주파수 변경 (BladeRF/RTL-SDR/Pluto) ──────────────────────────────
// 전 기종 캡처 스레드에 위임한다. 예전엔 RTL/BladeRF 만 호출 스레드에서 LO 를 직접
// 때렸는데, 그러면 파이프에 남은 옛 LO 의 IQ 와 튜너 트랜지언트가 그대로 FFT 로 흘러가
// autoscale 이 엉뚱한 스펙트럼을 평균낸다. 캡처루프의 freq_req 경로는 settling sleep +
// 링버퍼 flush + warmup 재시작 + rotate + autoscale 리셋을 모두 갖추고 있으므로 그쪽으로
// 통일한다. (autoscale_req 를 여기서 또 세우면 이중 트리거라 세우지 않는다.)
void FFTViewer::set_frequency(float cf_mhz, bool wait){
    pending_cf.store(cf_mhz, std::memory_order_relaxed);
    freq_req.store(true, std::memory_order_release);
    if(!wait) return;
    // 캡처 스레드가 freq_req 를 내릴 때까지 대기 (settling sleep 포함해도 100ms 안쪽).
    // 캡처 스레드가 죽었거나 멈춰 있으면 영영 안 내려가므로 상한을 둔다.
    for(int i=0; i<200 && freq_req.load(std::memory_order_acquire); i++)
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
}

// ── RTL-SDR 캡처 루프 ─────────────────────────────────────────────────────
// RTL-SDR은 uint8 IQ, center=127.5
// 동기 read 방식 사용 (async보다 지연 제어 쉬움)
void FFTViewer::capture_and_process_rtl(){
    CapLifeGuard cap_life(&cap_exited);
    // 이 스레드의 핸들과 세대 — 버려진 뒤 새로 열린 핸들은 닫지 않는다 (bladerf_io.cpp 참조).
    const uint32_t my_gen = g_cap_gen.load(std::memory_order_relaxed);
    rtlsdr_dev_t* const my_rtl = dev_rtl;
    // 현재 핸들이 내 것일 때만 닫는다. 다르면 손대지 않고 내 핸들은 누수시킨다.
    auto rtl_teardown = [&](){
        std::lock_guard<std::mutex> lk(g_sdr_dev_mtx);
        if(dev_rtl && dev_rtl == my_rtl){ rtlsdr_close(dev_rtl); dev_rtl = nullptr; }
    };
    static constexpr int RX_MIN = 8192; // 최소 RX 청크 (USB 오버헤드 최소화)
    int rx_chunk = std::max(fft_input_size, RX_MIN);
    size_t    n_bytes = (size_t)rx_chunk * 2;
    uint8_t*  raw     = new uint8_t[n_bytes];
    int16_t*  iq16    = new int16_t[rx_chunk * 2];
    int rx_pos  = 0; // raw/iq16 내 현재 읽기 위치 (샘플 단위)
    int rx_avail = 0;

    std::vector<float> pacc(fft_size, 0.0f);
    int   fcnt      = 0;
    static constexpr int WARMUP_FFTS = 15;
    int   warmup_cnt = 0;
    // FFT 서브샘플링: waterfall 행당 최대 MAX_ROW_FFTS개 윈도우만 FFT (bladerf_io 참조)
    static constexpr int MAX_ROW_FFTS = 32;
    int   win_skip   = 0;
    float iq_scale   = hw.iq_scale;   // 127.5f

    float iq_offset  = hw.iq_offset;  // 127.5f

    // sdr_stream_error 를 루프 조건에 포함: watchdog 등 외부에서 에러를 세팅했을 때
    // 캡처 스레드가 스스로 빠져나와야 재연결 경로의 cap.join() 이 영구 블록되지 않는다.
    while(is_running && !sdr_stream_error.load(std::memory_order_relaxed)
          && g_cap_gen.load(std::memory_order_relaxed) == my_gen){
        if(capture_pause.load(std::memory_order_relaxed)){
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            rx_avail=0; rx_pos=0;
            continue;
        }

        // FFT size 변경 — off-lock 재할당 + atomic swap (broadcast race 방지)
        if(fft_size_change_req){
            fft_size_change_req=false; int ns=pending_fft_size;
            int new_input = ns;
            int new_fft_sz = ns * FFT_PAD_FACTOR;
            // ① Off-lock: capture 전용 FFTW/VOLK 자원 재구성
            bewe_fftw_destroy(fft_plan); fftwf_free(fft_in); fftwf_free(fft_out);
            fft_in =fftwf_alloc_complex(new_fft_sz);
            fft_out=fftwf_alloc_complex(new_fft_sz);
            memset(fft_in, 0, new_fft_sz*sizeof(fftwf_complex));
            fft_plan=bewe_fft_plan(new_fft_sz,fft_in,fft_out,FFTW_FORWARD,/*learn=*/false);
            memset(fft_in, 0, new_fft_sz*sizeof(fftwf_complex));
            if(win_buf) volk_free(win_buf);
            win_buf=(float*)volk_malloc(new_input*sizeof(float), volk_get_alignment());
            fill_nuttall_window(win_buf, new_input);
            if(mag_sq_buf) volk_free(mag_sq_buf);
            mag_sq_buf=(float*)volk_malloc(new_fft_sz*sizeof(float), volk_get_alignment());
            rx_chunk = std::max(new_input, RX_MIN);
            n_bytes = (size_t)rx_chunk * 2;
            delete[] raw;  raw  = new uint8_t[n_bytes];
            delete[] iq16; iq16 = new int16_t[rx_chunk*2];
            rx_pos=0; rx_avail=0;
            pacc.assign(new_fft_sz,0.0f); fcnt=0;
            // ② 원자적 스왑: fft_size와 fft_data 동시 교체
            {std::lock_guard<std::mutex> lk(data_mtx);
             fft_input_size=new_input;
             fft_size=new_fft_sz;
             time_average=hw.compute_time_average(fft_input_size);
             header.fft_size=fft_size;
             fft_data.assign((size_t)FFT_HISTORY_ROWS*fft_size,0);
             current_spectrum.assign(fft_size,-80.0f);
             total_ffts=0; current_fft_idx=0; cached_sp_idx=-1;}
            texture_needs_recreate=true;
            LongWaterfall::request_rotate();
            continue;
        }

        // 샘플레이트 변경
        if(sr_change_req){
            sr_change_req=false;
            uint32_t new_sr = (uint32_t)(pending_sr_msps * 1e6f);

            // TM IQ 리셋: on/off 여부 관계없이 기존 롤링 파일 삭제 후 재생성
            bool tm_was_on = tm_iq_on.load(std::memory_order_relaxed);
            if(tm_was_on) tm_iq_on.store(false);
            tm_iq_close(); // fd 닫기 + 상태 초기화
            // 기존 SR 롤링 파일 삭제 (SR 불일치 방지)
            {
                std::string tm_dir = BEWEPaths::time_temp_dir();
                char old_path[256];
                snprintf(old_path, sizeof(old_path), "%s/iq_rolling_%uMSPS.wav",
                         tm_dir.c_str(), header.sample_rate/1000000);
                if(access(old_path, F_OK)==0){ remove(old_path); }
            }

            rtlsdr_set_sample_rate(dev_rtl, new_sr);
            rtlsdr_set_tuner_bandwidth(dev_rtl, 0); // 0 = SR 기준 자동 BW
            rtlsdr_reset_buffer(dev_rtl);
            uint32_t actual_sr = rtlsdr_get_sample_rate(dev_rtl);

            // RX 버퍼 크기 재계산 (rx_chunk * 2 bytes)
            rx_chunk = std::max(fft_input_size, RX_MIN);
            n_bytes = (size_t)rx_chunk * 2;
            delete[] raw;  raw  = new uint8_t[n_bytes];
            delete[] iq16; iq16 = new int16_t[rx_chunk*2];
            rx_pos=0; rx_avail=0;

            hw = make_rtlsdr_config(actual_sr);
            iq_scale  = hw.iq_scale;
            time_average = hw.compute_time_average(fft_input_size);

            {std::lock_guard<std::mutex> lk(data_mtx);
             header.sample_rate = actual_sr;
             header.time_average = time_average;
             fft_data.assign((size_t)FFT_HISTORY_ROWS*fft_size,0);
             current_spectrum.assign(fft_size,-80.0f);
             total_ffts=0; current_fft_idx=0; cached_sp_idx=-1;}
            LongWaterfall::request_rotate();   // SR changed → new file
            {std::lock_guard<std::mutex> lk(wf_events_mtx);
             wf_events.clear(); last_tagged_sec=-1;}

            pacc.assign(fft_size,0.0f); fcnt=0; warmup_cnt=0;
            texture_needs_recreate=true;
            // SR 변경 > 신호 크기 스케일이 달라질 수 있어 오토스케일 재트리거
            autoscale_accum.clear(); autoscale_init=false; autoscale_active=true;
            autoscale_wp=0; autoscale_buf_full=false;
            sq_recalib_req.store(true, std::memory_order_relaxed);  // 노이즈플로어 변동 → 자동 스컬치 재캘리브
            // TM IQ가 켜져 있었으면 새 SR로 롤링 파일 재시작
            if(tm_was_on){
                tm_iq_open();
                // open 거부(디스크 예산 초과) 시 OFF 유지
                if(tm_iq_file_ready) tm_iq_on.store(true);
            }
            dem_restart_needed.store(true); // demod가 새 SR로 재초기화되도록
            bewe_log_push(0,"SR > %.3f MSPS\n", actual_sr/1e6f);
            // SR 변경으로 가시 대역폭이 달라짐 → 범위 재평가 (Holding/Active 전환)
            update_dem_by_freq(header.center_frequency/1e6f);
            continue;
        }

        // 주파수 변경 - set 후 한 사이클 쉬고 read_sync 재개 (RTL-SDR v4 USB 안정화)
        if(freq_req.load(std::memory_order_acquire) && !freq_prog){
            freq_prog=true;
            const float cf = pending_cf.load(std::memory_order_relaxed);
            // Direct Sampling 자동 전환
            if(cf < 24.0f)
                rtlsdr_set_direct_sampling(dev_rtl, 2);
            else
                rtlsdr_set_direct_sampling(dev_rtl, 0);
            rtlsdr_set_center_freq(dev_rtl, (uint32_t)(cf*1e6));
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            rx_pos=0; rx_avail=0;
            {std::lock_guard<std::mutex> lk(data_mtx);
             header.center_frequency=(uint64_t)(cf*1e6);}
            live_cf_hz.store((uint64_t)(cf*1e6), std::memory_order_release);
            LongWaterfall::request_rotate();
            bewe_log_push(0,"Freq > %.2f MHz\n", cf);
            autoscale_accum.clear(); autoscale_init=false; autoscale_active=true;
            autoscale_wp=0; autoscale_buf_full=false;
            autoscale_req.store(false, std::memory_order_relaxed);  // 방금 리셋했으니 중복 트리거 소거
            sq_recalib_req.store(true, std::memory_order_relaxed);  // 노이즈플로어 변동 → 자동 스컬치 재캘리브
            warmup_cnt=0;
            update_dem_by_freq(cf);
            freq_req.store(false, std::memory_order_relaxed); freq_prog=false;
            continue; // read_sync 호출을 다음 사이클로 미룸
        }

        // ── RX: 고정 청크(min 8192)로 읽기 > USB 오버헤드 최소화 ──────────
        if(rx_avail == 0){
            int n_read = 0;
            int r = rtlsdr_read_sync(dev_rtl, raw, (int)n_bytes, &n_read);
            if(g_cap_gen.load(std::memory_order_relaxed) != my_gen) break;   // 버려짐 — 아무것도 만지지 않는다
            if(r < 0 || n_read < (int)n_bytes){
                fprintf(stderr,"RTL-SDR RX: r=%d n_read=%d - SDR disconnected\n", r, n_read);
                sdr_stream_error.store(true);
                // 디바이스 닫고 루프 종료 > ui는 sdr_stream_error 빨간불 표시
                rtl_teardown();
                break;
            }
            // IQ Ring write: 전체 청크
            // 채널 IQ 단독 녹음(iq_only_worker, 위성 예약)도 ring 을 직접 탭한다 — 빠져
            // 있으면 복조·모듈이 없는 기지에서 녹음이 0 프레임으로 지워진다 (DGS-2 2026-10-02).
            bool need_ring = rec_on.load(std::memory_order_relaxed);
            if(!need_ring) for(int i=0;i<MAX_CHANNELS;i++) if(channels[i].dem_run.load() || channels[i].iq_only_run.load()){need_ring=true;break;}
            // 모듈 워커(AIS/BTLE/ADSB/WiFi/AMC)는 복조 모드와 무관하게 ring 을 직접 탭한다.
            // 이 줄이 없으면 mode=NONE 채널에서 디코더를 켜도 ring 이 안 차서 워커가
            // lag==0 으로 영원히 대기한다 (BladeRF/Kraken 엔 이미 있었고 여기만 빠져 있었다).
            if(!need_ring) need_ring = mod_wants_ring.load(std::memory_order_relaxed);
            bool need_tm = tm_iq_on.load(std::memory_order_relaxed) && (warmup_cnt>=WARMUP_FFTS);
            if(need_ring || need_tm){
                // uint8 > int16 변환 (ring/TM IQ 소비자만 씀 — FFT 는 raw 직접 읽음)
                for(int i=0; i<rx_chunk*2; i++){
                    iq16[i] = (int16_t)((int)raw[i] - 128) << 4;
                }
                size_t wp=ring_wp.load(std::memory_order_relaxed);
                size_t n=(size_t)rx_chunk, cap=IQ_RING_CAPACITY;
                if(wp+n<=cap) memcpy(&ring[wp*2],iq16,n*2*sizeof(int16_t));
                else{
                    size_t p1=cap-wp, p2=n-p1;
                    memcpy(&ring[wp*2],iq16,p1*2*sizeof(int16_t));
                    memcpy(&ring[0],iq16+p1*2,p2*2*sizeof(int16_t));
                }
                ring_wp.store((wp+n)&IQ_RING_MASK, std::memory_order_release);
                if(need_tm) tm_iq_write(iq16,(int)n);
            }
            rx_pos=0; rx_avail=rx_chunk;
        }

        // ── FFT: 버퍼에서 fft_input_size씩 처리 ─────────────────────────
        if(rx_avail < fft_input_size){ rx_avail=0; rx_pos=0; continue; }

        if(!render_visible.load(std::memory_order_relaxed)){
            rx_pos+=fft_input_size; rx_avail-=fft_input_size;
            std::fill(pacc.begin(),pacc.end(),0.0f); fcnt=0;
            continue;
        }
        if(!spectrum_pause.load(std::memory_order_relaxed)){
            const int fft_stride = time_average>MAX_ROW_FFTS
                                 ? (time_average+MAX_ROW_FFTS-1)/MAX_ROW_FFTS : 1;
            if(++win_skip < fft_stride){
                rx_pos+=fft_input_size; rx_avail-=fft_input_size;
                continue;
            }
            win_skip=0;
            const uint8_t* rp = raw + rx_pos*2;
            for(int i=0;i<fft_input_size;i++){
                fft_in[i][0] = ((float)rp[i*2  ] - iq_offset) / iq_scale;
                fft_in[i][1] = ((float)rp[i*2+1] - iq_offset) / iq_scale;
            }
            // Nuttall window via VOLK SIMD
            volk_32fc_32f_multiply_32fc((lv_32fc_t*)fft_in, (lv_32fc_t*)fft_in,
                                        win_buf, fft_input_size);
            // pad region은 init/resize 시 한 번만 0 초기화
            fftwf_execute(fft_plan);
            {
                volk_32fc_magnitude_squared_32f(mag_sq_buf, (lv_32fc_t*)fft_out, fft_size);
                const float scale=NUTTALL_WINDOW_CORRECTION/((float)fft_input_size*(float)fft_input_size);
                for(int i=0;i<fft_size;i++){
                    pacc[i] += mag_sq_buf[i]*scale + 1e-10f;
                }
            }
            pacc[0]=(pacc[1]+pacc[fft_size-1])*0.5f; fcnt++;
            if(fcnt>=(time_average+fft_stride-1)/fft_stride){
                if(warmup_cnt < WARMUP_FFTS){
                    warmup_cnt++;
                    std::fill(pacc.begin(),pacc.end(),0.0f); fcnt=0;
                    rx_pos+=fft_input_size; rx_avail-=fft_input_size;
                    continue;
                }
                commit_fft_row(pacc, fcnt);   // 공용 커밋 (bladerf_io.cpp — 4백엔드 단일 정본)
                std::fill(pacc.begin(),pacc.end(),0.0f); fcnt=0;
            }
        } // end !spectrum_pause
        rx_pos+=fft_input_size; rx_avail-=fft_input_size;
    }
    delete[] raw;
    delete[] iq16;
    rtl_teardown();
}