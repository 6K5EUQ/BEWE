#include "fft_viewer.hpp"
#include "bewe_paths.hpp"
#include "login.hpp"
#include "kst_time.hpp"
#include "sigmf.hpp"
#include <unistd.h>
#include <sys/stat.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <vector>
#include <algorithm>
#include <thread>
#include <chrono>

// ─────────────────────────────────────────────────────────────────────────────
// Kaiser FIR LPF 생성
// cutoff_norm: 정규화 컷오프 (0~0.5, 0.5=Nyquist)
// beta: Kaiser 윈도우 파라미터 (6=~44dB, 8=~58dB, 10=~74dB stopband)
// ─────────────────────────────────────────────────────────────────────────────
static std::vector<float> make_kaiser_lpf(int ntaps, double cutoff_norm, double beta)
{
    // Modified Bessel function I0
    auto I0 = [](double x) -> double {
        double sum = 1.0, term = 1.0;
        for(int k = 1; k <= 30; k++){
            term *= (x/2.0/k) * (x/2.0/k);
            sum += term;
            if(term < 1e-12 * sum) break;
        }
        return sum;
    };

    int M = ntaps - 1;
    double I0b = I0(beta);
    std::vector<float> h(ntaps);
    double sum = 0.0;
    for(int n = 0; n < ntaps; n++){
        double nd = n - M/2.0;
        // Sinc (LPF ideal)
        double sinc = (nd == 0.0) ? 2.0*cutoff_norm
                                  : sin(2.0*M_PI*cutoff_norm*nd) / (M_PI*nd);
        // Kaiser window
        double r = 2.0*n/M - 1.0;
        double w = I0(beta * sqrt(std::max(0.0, 1.0 - r*r))) / I0b;
        h[n] = (float)(sinc * w);
        sum += h[n];
    }
    // 정규화
    for(auto& v : h) v /= (float)sum;
    return h;
}

// 영역 추출 IQ 는 raw int16 stereo(.sigmf-data)로 저장. 헤더 없음.
// 메타(cf/시각/SR)는 호출부의 write_default_info_file 가 .sigmf-meta 로 작성.

// ─────────────────────────────────────────────────────────────────────────────
// 파일명 생성
// Active mission: <station>_IQ_<code>_<YYYY>_<freq>MHz_<HHMMSS>-<HHMMSS>.sigmf-data → mission_iq_dir
// Otherwise:      <station>_IQ_<MonDD_YYYY>_<freq>MHz_<HHMMSS>-<HHMMSS>.sigmf-data → record_iq_dir
// ─────────────────────────────────────────────────────────────────────────────
static void make_filename(char* out, size_t sz,
                          float cf_mhz,
                          time_t t_start, time_t t_end,
                          int mission_year, const char* mission_code,
                          const char* mission_station,
                          const char* host_station)
{
    if(t_start <= 0) t_start = time(nullptr);
    if(t_end   <= 0) t_end   = time(nullptr);
    struct tm ts; KST::to_tm(t_start, ts);
    struct tm te; KST::to_tm(t_end, te);
    char hms_s[8]; strftime(hms_s, sizeof(hms_s), "%H%M%S", &ts);
    char hms_e[8]; strftime(hms_e, sizeof(hms_e), "%H%M%S", &te);

    bool have_mission = (mission_year > 0) && mission_code && mission_code[0];
    if(have_mission){
        std::string st = (mission_station && mission_station[0]) ? mission_station : "_unknown_";
        // sanitize for filename
        std::string st_fn = st;
        for(auto& c : st_fn){
            unsigned char u = (unsigned char)c;
            bool ok = (u>='0'&&u<='9') || (u>='A'&&u<='Z') || (u>='a'&&u<='z')
                   || c=='-' || c=='_' || c=='.';
            if(!ok) c = '_';
        }
        snprintf(out, sz, "%s/%s_IQ_%s_%04d_%.3fMHz_%s-%s.sigmf-data",
                 BEWEPaths::mission_iq_dir(st, mission_year, mission_code).c_str(),
                 st_fn.c_str(), mission_code, mission_year,
                 (double)cf_mhz, hms_s, hms_e);
    } else {
        // 노미션: 미션 활성 포맷과 동일하되 <code>_<year> 자리에 날짜.
        //   <station>_IQ_<MonDD_YYYY>_<freq>MHz_<HHMMSS>-<HHMMSS>.sigmf-data
        std::string st = (host_station && host_station[0]) ? host_station : "host";
        std::string st_fn = st;
        for(auto& c : st_fn){
            unsigned char u = (unsigned char)c;
            bool ok = (u>='0'&&u<='9') || (u>='A'&&u<='Z') || (u>='a'&&u<='z')
                   || c=='-' || c=='_' || c=='.';
            if(!ok) c = '_';
        }
        char dts[20]; strftime(dts, sizeof(dts), "%b%d_%Y", &ts);
        snprintf(out, sz, "%s/%s_IQ_%s_%.3fMHz_%s-%s.sigmf-data",
                 BEWEPaths::record_iq_dir().c_str(),
                 st_fn.c_str(), dts, (double)cf_mhz, hms_s, hms_e);
    }
}

// ─────────────────────────────────────────────────────────────────────────────
// 영역 IQ 추출 및 WAV 저장
//
// 알고리즘:
//   1. fft 행 인덱스 → 롤링 파일 샘플 오프셋 변환
//   2. 롤링 파일에서 원시 IQ (61.44 MSPS int16) 읽기
//   3. 주파수 mix-down: e^(-j2π*offset*n/sr) 곱셈
//   4. 박스필터 + 데시메이션 → 출력 샘플레이트 ≈ bw_hz
//   5. WAV 저장
// ─────────────────────────────────────────────────────────────────────────────
std::string FFTViewer::do_region_save_work(){
    // 요청 파라미터 스냅샷 — 시작(주파수)과 끝(파일명/메타)이 같은 요청 값을 쓴다.
    const RegionSel rg = region;
    // 롤링 파일 상태 스냅샷 + fd 복제 (tm_iq_oc_mtx 단독, 안에서 다른 락 안 잡음).
    // SR 변경의 tm_iq_close() 가 원본 fd 를 닫거나 같은 번호로 새 파일을 열어도
    // 복제 fd 는 추출이 끝날 때까지 이 파일(같은 SR)을 가리킨다.
    uint32_t sr; int64_t max_total, snap_write; int iq_fd = -1;
    {
        std::lock_guard<std::mutex> oc(tm_iq_oc_mtx);
        sr         = header.sample_rate;     // 61440000
        max_total  = tm_iq_total_samples;
        snap_write = tm_iq_write_sample;
        if(tm_iq_file_ready && tm_iq_fd >= 0 && max_total > 0) iq_fd = dup(tm_iq_fd);
        if(iq_fd < 0){
            bewe_log_push(0,"[region_save] FAIL: IQ ring not ready (ready=%d fd=%d total=%lld)\n",
                          (int)tm_iq_file_ready, tm_iq_fd, (long long)max_total);
            return "";
        }
    }
    struct FdClose { int fd; ~FdClose(){ close(fd); } } iq_fd_close{iq_fd};

    // ── 주파수 계산 ───────────────────────────────────────────────────────
    float cf_abs_mhz=(rg.freq_lo+rg.freq_hi)*0.5f;
    float bw_mhz    = rg.freq_hi - rg.freq_lo;
    float bw_khz    = bw_mhz * 1000.0f;
    float tune_mhz  = (float)(header.center_frequency/1e6);
    float offset_hz = (cf_abs_mhz - tune_mhz) * 1e6f; // mix-down 오프셋

    // 데시메이션 비율: sr / bw_hz (정수)
    uint32_t bw_hz = (uint32_t)(bw_mhz * 1e6f);
    if(bw_hz < 1000) bw_hz = 1000;
    int decim = (int)SigMF::exact_decim(sr, (uint32_t)std::max(1, (int)((float)sr / (float)bw_hz)));
    uint32_t out_sr = sr / decim;

    // Kaiser FIR LPF (데시메이션 비율에 따라 탭 수·beta 결정)
    // 컷오프: 0.45/decim (Nyquist의 90% → alias 억압 충분)
    // 탭 수: 최소 31, 데시메이션이 클수록 더 많은 탭 필요
    std::vector<float> fir_taps;
    std::vector<float> fir_state; // 지연 라인
    if(decim > 1){
        int ntaps = std::max(31, decim * 8 + 1);
        if(ntaps % 2 == 0) ntaps++;              // 홀수 탭 유지
        ntaps = std::min(ntaps, 1023);           // 상한 제한
        // exact_decim 이 약수를 고르면 out_sr 가 선택 폭보다 넓을 수 있다 — 통과대역은 선택 폭까지만.
        double cutoff_norm = std::min(0.45 / decim, 0.5 * (double)bw_hz / (double)sr);
        double beta = 8.0;                       // ~58dB stopband
        fir_taps  = make_kaiser_lpf(ntaps, cutoff_norm, beta);
        fir_state.assign((ntaps - 1) * 2, 0.0f); // 지연 라인 초기화 (I,Q 쌍)
    }

    // ── fft 행 인덱스 → 롤링 파일 샘플 위치 직접 참조 ──────────────────
    // row_write_pos[fi % MAX_FFTS_MEMORY] = 그 행이 끝나는 IQ 샘플 위치
    // time_t 기반 변환(초단위 오차)을 제거하고 row_write_pos 직접 사용
    if(snap_write <= 0){
        bewe_log_push(0,"[region_save] FAIL: tm_iq not started (write_sample=0)\n");
        return "";
    }

    // fft_top = 영역 위쪽(더 최근), fft_bot = 아래쪽(더 오래됨)
    // row_write_pos[top] = top 행 끝 IQ 샘플 위치 → samp_end 기준
    // row_write_pos[bot] = bot 행 끝 IQ 샘플 위치 → samp_start 기준
    const int64_t snap_now_ms = (int64_t)std::chrono::duration_cast<std::chrono::milliseconds>(
                                    std::chrono::system_clock::now().time_since_epoch()).count();
    int64_t max_cap    = max_total;

    auto row_to_samp = [&](int fft_idx) -> int64_t {
        int slot = fft_idx % MAX_FFTS_MEMORY;
        int64_t pos = row_write_pos[slot];
        // row_write_pos가 0이면 아직 기록 안 됨 → snap_write 기반 fallback
        if(pos <= 0) return -1;
        return pos;
    };

    int64_t samp_start = -1, samp_end = -1;

    if(rg.samp_start > 0 && rg.samp_end > 0){
        // HOST IQ 좌표 직접 지정 (JOIN이 row_write_pos 기반으로 계산) → 지연 0
        samp_start = rg.samp_start;
        samp_end   = rg.samp_end;
    } else if(rg.time_start_ms > 0 && rg.time_end_ms > 0){
        // 절대 wall_time_ms → 샘플 위치 (JOIN 요청 시 가장 정확, ms 정밀도)
        samp_start = snap_write - (snap_now_ms - rg.time_start_ms) * (int64_t)sr / 1000LL;
        samp_end   = snap_write - (snap_now_ms - rg.time_end_ms)   * (int64_t)sr / 1000LL;
    } else {
        // row_write_pos 기반 (HOST 자체 요청)
        samp_end   = row_to_samp(rg.fft_top);
        samp_start = row_to_samp(rg.fft_bot);
        if(samp_end < 0 || samp_start < 0){
            // row_wall_ms 사용 (ms 정밀도 fallback)
            auto ts2samp_ms = [&](int64_t ts_ms) -> int64_t {
                return snap_write - (snap_now_ms - ts_ms) * (int64_t)sr / 1000LL;
            };
            if(samp_start < 0) samp_start = (rg.time_start_ms > 0) ? ts2samp_ms(rg.time_start_ms) : -1;
            if(samp_end   < 0) samp_end   = (rg.time_end_ms > 0) ? ts2samp_ms(rg.time_end_ms) : -1;
        }
    }

    if(samp_start > samp_end) std::swap(samp_start, samp_end);

    // 롤링 파일 유효 범위 클램프
    int64_t valid_start = (snap_write >= max_cap) ? snap_write - max_cap : 0;
    samp_start = std::max(samp_start, valid_start);
    samp_end   = std::min(samp_end,   snap_write);
    // 비동기 writer: enqueue 카운터(snap_write)보다 디스크 기록이 뒤처질 수 있음 —
    // 아직 파일에 없는 구간(이전 pass 잔재)을 읽지 않도록 flushed 워터마크로 상한.
    { int64_t flushed = tm_iq_flushed_sample.load(std::memory_order_acquire);
      if(flushed > 0) samp_end = std::min(samp_end, flushed); }

    bewe_log_push(0,"[region_save] samp_start=%lld samp_end=%lld snap_write=%lld valid_start=%lld max_total=%lld sr=%u decim=%d\n",
                   (long long)samp_start,(long long)samp_end,
                   (long long)snap_write,(long long)valid_start,
                   (long long)max_total, sr, decim);
    bewe_log_push(0,"[region_save] n_in=%lld n_out=%lld sec=%.1f fft_top=%d fft_bot=%d\n",
                   (long long)(samp_end-samp_start), (long long)((samp_end-samp_start)/decim),
                   (double)(samp_end-samp_start)/(double)sr,
                   rg.fft_top, rg.fft_bot);
    if(samp_end <= samp_start){
        bewe_log_push(0,"[region_save] FAIL: no valid IQ data in range\n");
        return "";
    }

    int64_t n_in = samp_end - samp_start;
    int64_t n_out = n_in / decim;
    if(n_out < 1){ return ""; }

    // ── 출력 파일 열기 ─────────────────────────────────────────────────────
    // 미션 활성이면 missions/<station>/<year>/<code>/iq/ 디렉토리 체인 mkdir.
    std::string st_for_mission = mission_station_name[0] ? mission_station_name : "_unknown_";
    if(mission_year > 0 && mission_code[0]){
        mkdir(BEWEPaths::missions_root().c_str(), 0755);
        mkdir(BEWEPaths::mission_station_dir(st_for_mission).c_str(), 0755);
        mkdir(BEWEPaths::mission_year_dir(st_for_mission, mission_year).c_str(), 0755);
        mkdir(BEWEPaths::mission_dir(st_for_mission, mission_year, mission_code).c_str(), 0755);
        mkdir(BEWEPaths::mission_iq_dir(st_for_mission, mission_year, mission_code).c_str(), 0755);
    } else {
        mkdir(BEWEPaths::record_dir().c_str(), 0755);
        mkdir(BEWEPaths::record_iq_dir().c_str(), 0755);
    }
    char outpath[512];
    make_filename(outpath, sizeof(outpath),
                  cf_abs_mhz,
                  rg.time_start_ms / 1000, rg.time_end_ms / 1000,
                  mission_year, mission_code, mission_station_name,
                  station_name.c_str());
    FILE* wf = fopen(outpath, "wb");
    if(!wf){
        bewe_log_push(0,"[region_save] FAIL: fopen failed: %s\n", outpath);
        return "";
    }
    // raw IQ(.sigmf-data): 헤더 없이 데이터부터 기록. 메타는 아래 write_default_info_file.

    // ── 청크 단위 읽기 + mix-down + decimate + 저장 ───────────────────────
    const int CHUNK = 65536; // 샘플 단위
    std::vector<int16_t> in_buf(CHUNK * 2);
    std::vector<int16_t> out_buf;
    out_buf.reserve(CHUNK / decim * 2 + 4);

    double phase = 0.0;
    double phase_inc = -2.0 * M_PI * (double)offset_hz / (double)sr;
    // 복소 회전자 mix-down — 샘플당 sincos 제거 (61.44MSPS 에서 지배 비용).
    // double 회전자 + 4096 샘플마다 위상 기준 재정규화 → 누적오차가 청감/스펙트럼
    // 아래(-260dB 수준)로 유지된다. (비트동일 아님 — 오프라인 저장 경로 한정)
    double rot_c = 1.0, rot_s = 0.0, cur_c = 1.0, cur_s = 0.0;
    sincos(phase_inc, &rot_s, &rot_c);
    sincos(phase,     &cur_s, &cur_c);
    int renorm_cnt = 0;

    int64_t actual_out = 0;
    int64_t pos = samp_start;

    // FIR 지연 라인 인덱스 및 입력 카운터 (데시메이션용)
    int fir_ntaps   = fir_taps.empty() ? 0 : (int)fir_taps.size();
    int fir_dly_pos = 0;  // 순환 버퍼 인덱스
    int decim_cnt   = 0;  // 데시메이션 카운터

    while(pos < samp_end){
        int64_t file_pos = pos % max_total;
        int     to_read  = (int)std::min((int64_t)CHUNK, samp_end - pos);
        // 파일 끝 넘어가면 두 번 읽기
        int64_t avail = max_total - file_pos;
        int     r1 = (int)std::min((int64_t)to_read, avail);
        int     r2 = to_read - r1;

        static constexpr off_t WAV_HDR_SIZE = 44;
        off_t off1 = WAV_HDR_SIZE + file_pos*2*(off_t)sizeof(int16_t);
        const ssize_t b1 = (ssize_t)r1*2*(ssize_t)sizeof(int16_t);
        const ssize_t b2 = (ssize_t)r2*2*(ssize_t)sizeof(int16_t);
        if(pread(iq_fd, in_buf.data(), (size_t)b1, off1) != b1 ||
           (r2 > 0 && pread(iq_fd, in_buf.data()+r1*2, (size_t)b2, WAV_HDR_SIZE) != b2)){
            bewe_log_push(0,"[region_save] FAIL: IQ ring read failed at %lld (%s)\n",
                          (long long)pos, strerror(errno));
            fclose(wf); unlink(outpath);
            return "";
        }

        out_buf.clear();
        for(int i=0; i<to_read; i++){
            float si = in_buf[i*2  ] / 32768.0f;
            float sq = in_buf[i*2+1] / 32768.0f;

            // Mix-down — 회전자 곱 1회 (sincos 는 4096 샘플마다 재정규화 시에만)
            float cp = (float)cur_c;
            float sp = (float)cur_s;
            float mi = si*cp - sq*sp;
            float mq = si*sp + sq*cp;
            phase += phase_inc;
            if(phase >  M_PI) phase -= 2.0*M_PI;
            if(phase < -M_PI) phase += 2.0*M_PI;
            double nc = cur_c*rot_c - cur_s*rot_s;
            double ns = cur_c*rot_s + cur_s*rot_c;
            cur_c = nc; cur_s = ns;
            if(++renorm_cnt >= 4096){ renorm_cnt = 0; sincos(phase, &cur_s, &cur_c); }

            if(decim <= 1){
                // 데시메이션 없음 → 그대로 출력
                int16_t wi = (int16_t)(std::max(-1.0f,std::min(1.0f,mi))*32767.0f);
                int16_t wq = (int16_t)(std::max(-1.0f,std::min(1.0f,mq))*32767.0f);
                out_buf.push_back(wi);
                out_buf.push_back(wq);
                actual_out++;
            } else {
                // Kaiser FIR LPF → 데시메이션
                // 지연 라인에 새 복소수 샘플 삽입 (I와 Q 각각 별도 처리, 같은 지연 라인 공유 불가)
                // → 지연 라인을 복소수(I,Q 쌍)로 관리
                // fir_state: [I0,Q0, I1,Q1, ...] 크기 = (ntaps-1)*2
                int dly_idx = fir_dly_pos * 2;
                fir_state[dly_idx    ] = mi;
                fir_state[dly_idx + 1] = mq;
                if(++fir_dly_pos >= fir_ntaps - 1) fir_dly_pos = 0;   // 샘플당 modulo 제거 (결과 동일)

                decim_cnt++;
                if(decim_cnt >= decim){
                    decim_cnt = 0;
                    // FIR 합성: 현재 샘플 포함 ntaps개
                    float oi = mi * fir_taps[0];
                    float oq = mq * fir_taps[0];
                    int dly_sz = fir_ntaps - 1;
                    int j = fir_dly_pos - 1;  // 방금 삽입한 샘플 위치 (감소-and-wrap, modulo 제거)
                    if(j < 0) j += dly_sz;
                    for(int t = 1; t < fir_ntaps; t++){
                        if(--j < 0) j += dly_sz;
                        int idx = j * 2;
                        oi += fir_state[idx    ] * fir_taps[t];
                        oq += fir_state[idx + 1] * fir_taps[t];
                    }
                    int16_t wi = (int16_t)(std::max(-1.0f,std::min(1.0f,oi))*32767.0f);
                    int16_t wq = (int16_t)(std::max(-1.0f,std::min(1.0f,oq))*32767.0f);
                    out_buf.push_back(wi);
                    out_buf.push_back(wq);
                    actual_out++;
                }
            }
        }
        if(!out_buf.empty())
            fwrite(out_buf.data(), sizeof(int16_t), out_buf.size(), wf);

        pos += to_read;
    }

    fclose(wf);

    bewe_log_push(0,"Region IQ saved: %s  (%.1f sec  %.0f kHz SR)\n",
           outpath, (double)actual_out/out_sr, (double)out_sr/1000.0);

    // file_xfers에 추가
    {
        std::lock_guard<std::mutex> lk(file_xfer_mtx);
        bool updated=false;
        for(auto& xf : file_xfers){
            if(!xf.finished){
                xf.filename  = (strrchr(outpath,'/')?strrchr(outpath,'/')+1:outpath);
                xf.local_path= outpath;
                xf.finished  = true;
                updated=true; break;
            }
        }
        if(!updated){
            FileXfer xf{};
            xf.filename   = (strrchr(outpath,'/')?strrchr(outpath,'/')+1:outpath);
            xf.local_path = outpath;
            xf.finished   = true;
            file_xfers.push_back(xf);
        }
    }
    // rec_entries에 완료 항목 추가 (SA 모드 아닌 경우만)
    if(!sa_mode){
        std::lock_guard<std::mutex> lk(rec_entries_mtx);
        const char* bn = strrchr(outpath,'/');
        RecEntry e{};
        e.path     = outpath;
        e.filename = bn ? bn+1 : outpath;
        e.finished = true;
        e.is_audio = false;
        e.is_region= false;
        e.t_start  = std::chrono::steady_clock::now();
        rec_entries.push_back(e);
    }

    // .info 자동 생성 (SA 모드 아닐 때만 — SA는 분석 임시 파일)
    if(!sa_mode){
        double duration_sec = (out_sr > 0) ? (double)n_out / (double)out_sr : 0.0;
        write_default_info_file(outpath, recorder_name(),
                                cf_abs_mhz, (double)bw_khz, duration_sec,
                                "", login_get_id(), station_name.c_str(),
                                rg.time_start_ms / 1000LL, out_sr);
    }

    // SA 모드: 저장 완료 후 SA 워터폴 계산 시작
    if(sa_mode){
        sa_mode = false;
        sa_temp_path = outpath;
        sa_start(outpath);
    } else {
        region.active = false;
    }
    return outpath;
}