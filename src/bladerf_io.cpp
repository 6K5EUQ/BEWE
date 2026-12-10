#include "fft_viewer.hpp"
#include <thread>
#include "net_server.hpp"
#include "long_waterfall.hpp"
#include <volk/volk.h>
#include <cstring>
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cerrno>
#include <string>
#include <mutex>
#include <dirent.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <linux/usbdevice_fs.h>

extern std::mutex g_sdr_dev_mtx;   // hw_detect.cpp — set_gain 과 핸들 close 직렬화
extern std::atomic<uint32_t> g_cap_gen;   // hw_detect.cpp — 버린 캡처 스레드 세대

// ── BEWE 가 소유한 RTL 동글 시리얼 ────────────────────────────────────────
// 왜 필요한가: 0bda:2838 은 KrakenSDR 환경에서 5개가 동시에 꽂혀 있다. 예전
// 구현은 "첫 번째 매칭"을 리셋했는데, 그건 BEWE 가 연 동글이라는 보장이 전혀
// 없다 — 실제로 열거 순서·sysfs 경로 순서·시리얼 순서가 전부 불일치한다.
// heimdall DAQ 가 돌고 있으면 남의 동글을 뽑는 셈이 되어 방탐이 통째로 죽는다.
static std::string g_owned_rtl_serial;
static std::mutex  g_owned_rtl_mtx;

void rtl_set_owned_serial(const char* s){
    std::lock_guard<std::mutex> lk(g_owned_rtl_mtx);
    g_owned_rtl_serial = (s && *s) ? s : "";
}
const char* rtl_owned_serial(){
    // 반환 포인터는 다음 set 까지만 유효하다. 호출부는 즉시 쓰고 버린다.
    std::lock_guard<std::mutex> lk(g_owned_rtl_mtx);
    static thread_local std::string snap;
    snap = g_owned_rtl_serial;
    return snap.c_str();
}

// ── sysfs USB 장치 조회 ──────────────────────────────────────────────────
// /dev/bus/usb 노드는 descriptor 에 시리얼 "인덱스"만 담고 문자열은 없다.
// sysfs 는 serial 을 텍스트 파일로 주므로 시리얼 스코프에는 이쪽만 쓸 수 있다.
static bool read_sysfs_line(const char* path, char* out, size_t n){
    FILE* f = fopen(path, "r");
    if(!f) return false;
    bool ok = fgets(out, (int)n, f) != nullptr;
    fclose(f);
    if(!ok) return false;
    out[strcspn(out, "\r\n")] = 0;
    return true;
}

struct UsbDevRef {
    char dir[288]  = {};   // /sys/bus/usb/devices/<X-Y>  (base 20 + '/' + d_name 255 + NUL)
    char node[64]  = {};   // /dev/bus/usb/NNN/MMM
    char serial[64]= {};
};

// vid/pid 로 후보를 모은다 (인터페이스 노드·루트허브 제외). 최대 max 개.
static int usb_find_by_vidpid(uint16_t vid, uint16_t pid, UsbDevRef* out, int max){
    const char* base = "/sys/bus/usb/devices";
    DIR* d = opendir(base);
    if(!d) return 0;
    int n = 0;
    struct dirent* e;
    while(n < max && (e = readdir(d))){
        if(e->d_name[0] == '.') continue;
        if(strchr(e->d_name, ':') || strncmp(e->d_name, "usb", 3) == 0) continue;
        char p[512], buf[64];
        snprintf(p, sizeof(p), "%s/%s/idVendor", base, e->d_name);
        if(!read_sysfs_line(p, buf, sizeof(buf)) || (uint16_t)strtoul(buf,nullptr,16) != vid) continue;
        snprintf(p, sizeof(p), "%s/%s/idProduct", base, e->d_name);
        if(!read_sysfs_line(p, buf, sizeof(buf)) || (uint16_t)strtoul(buf,nullptr,16) != pid) continue;

        UsbDevRef& r = out[n];
        snprintf(r.dir, sizeof(r.dir), "%s/%s", base, e->d_name);
        snprintf(p, sizeof(p), "%s/serial", r.dir);
        if(!read_sysfs_line(p, r.serial, sizeof(r.serial))) r.serial[0] = 0;
        int bus = 0, dev = 0;
        snprintf(p, sizeof(p), "%s/busnum", r.dir);
        if(read_sysfs_line(p, buf, sizeof(buf))) bus = atoi(buf);
        snprintf(p, sizeof(p), "%s/devnum", r.dir);
        if(read_sysfs_line(p, buf, sizeof(buf))) dev = atoi(buf);
        if(bus <= 0 || dev <= 0) continue;
        snprintf(r.node, sizeof(r.node), "/dev/bus/usb/%03d/%03d", bus, dev);
        n++;
    }
    closedir(d);
    return n;
}

// 후보 중 "건드려도 되는 것" 하나를 고른다.
//   1) 소유 시리얼이 있으면 그것만.
//   2) 없고 후보가 정확히 1개면 그것 (모호하지 않음).
//   3) 없고 후보가 여러 개면 거부 — 동전 던지기로 남의 장비를 리셋하지 않는다.
// 반환: 인덱스, 또는 -1(거부/없음).
static int usb_pick_owned(const UsbDevRef* c, int n, uint16_t vid, uint16_t pid,
                          const char* label, const char* tag){
    if(n == 0){
        bewe_log_push(2,"[%s] %s (%04x:%04x) not found in sysfs\n", tag, label, vid, pid);
        return -1;
    }
    const bool is_rtl = (vid == 0x0bda && pid == 0x2838);
    const char* own = is_rtl ? rtl_owned_serial() : "";
    if(own && *own){
        for(int i=0;i<n;i++) if(strcmp(c[i].serial, own) == 0) return i;
        bewe_log_push(2,"[%s] owned %s serial '%s' is gone (%d present) - refusing\n",
                      tag, label, own, n);
        return -1;
    }
    if(n == 1) return 0;
    bewe_log_push(2,"[%s] %d x %s present and BEWE owns none of them - refusing.\n"
                    "      Resetting an arbitrary one would kill someone else's device\n"
                    "      (e.g. a running heimdall DAQ). Set BEWE_RTL_SERIAL.\n",
                  tag, n, label);
    return -1;
}

// ── USB 소프트 리셋 (USBDEVFS_RESET ioctl) ───────────────────────────────
// 효과: 물리적으로 뽑았다 꽂는 것과 동일 (드라이버 unbind>reenumerate)
// sudo 불필요 - udev rule로 plugdev 그룹에 rw 권한 부여됨
bool usb_reset_vidpid(uint16_t want_vid, uint16_t want_pid, const char* label){
    UsbDevRef cand[16];
    int n = usb_find_by_vidpid(want_vid, want_pid, cand, 16);
    int i = usb_pick_owned(cand, n, want_vid, want_pid, label, "USBreset");
    if(i < 0) return false;

    bewe_log_push(0,"[USBreset] %s at %s (serial '%s') - issuing USBDEVFS_RESET\n",
                  label, cand[i].node, cand[i].serial);
    int fd = open(cand[i].node, O_WRONLY);
    if(fd < 0){
        bewe_log_push(2,"[USBreset] open %s failed: %s\n", cand[i].node, strerror(errno));
        return false;
    }
    int rc = ioctl(fd, USBDEVFS_RESET, nullptr);
    close(fd);
    if(rc != 0){
        bewe_log_push(2,"[USBreset] ioctl USBDEVFS_RESET failed: %s\n", strerror(errno));
        return false;
    }
    bewe_log_push(0,"[USBreset] reset OK\n");
    return true;
}


// ── USB 딥 파워사이클 (/powercycle) ──────────────────────────────────────
// bladerf_usb_reset() 의 USBDEVFS_RESET 은 /dev/bus/usb 노드를 열어 ioctl 을 쏘는
// 방식이라 장치가 응답해야 성립한다. NIOS II 링크가 죽으면 ("Failed to receive
// NIOS II response: Operation timed out") 그 리셋조차 장치에 안 닿아 /chassis 1
// reset 을 몇 번 쳐도 복구되지 않는다.
//
// 여기서는 장치를 우회해 커널에게 시킨다. sysfs 의 authorized 에 0 을 쓰면 커널이
// 드라이버를 unbind 하고 장치를 사실상 죽인다. 1 을 쓰면 재열거(re-enumerate) —
// 케이블을 뽑았다 꽂는 것과 같은 경로다. 드론 탑재라 사람이 못 뽑는 기지에서
// 이게 유일한 상위 복구 수단이다.
//
// 장치 선택은 usb_reset_vidpid 와 동일한 규칙을 쓴다 (usb_pick_owned).
// 이쪽이 더 위험하다 — authorized 0 은 드라이버를 떼어내고, 재승인에 실패하면
// 장치가 아예 안 보이는 상태로 남는다. 남의 동글에 이걸 하면 복구가 어렵다.
int usb_deep_powercycle(uint16_t vid, uint16_t pid, int off_ms){
    UsbDevRef cand[16];
    int n = usb_find_by_vidpid(vid, pid, cand, 16);
    int idx = usb_pick_owned(cand, n, vid, pid, "device", "PWRCYCLE");
    if(idx < 0) return 1;

    const char* dev_dir = cand[idx].dir;
    char auth[512];
    snprintf(auth, sizeof(auth), "%s/authorized", dev_dir);
    if(access(auth, W_OK) != 0){
        bewe_log_push(2,"[PWRCYCLE] %s not writable - deploy udev rule "
                        "(assets/udev/99-bewe-usb-powercycle.rules)\n", auth);
        return 2;
    }

    auto write_auth = [&](const char* val)->bool{
        int fd = open(auth, O_WRONLY);
        if(fd < 0) return false;
        ssize_t w = write(fd, val, 1);
        close(fd);
        return w == 1;
    };

    bewe_log_push(0,"[PWRCYCLE] %s: deauthorize (%04x:%04x, serial '%s')\n",
                  dev_dir, vid, pid, cand[idx].serial);
    if(!write_auth("0")){
        bewe_log_push(2,"[PWRCYCLE] write 0 failed: %s\n", strerror(errno));
        return 3;
    }
    // FX3 같은 USB 컨트롤러가 완전히 내려갔다 올라올 시간을 준다. 너무 짧으면
    // 재열거는 되는데 펌웨어가 절반만 올라와 다시 NIOS timeout 이 난다.
    std::this_thread::sleep_for(std::chrono::milliseconds(off_ms));

    bewe_log_push(0,"[PWRCYCLE] reauthorize\n");
    if(!write_auth("1")){
        // 여기서 실패하면 장치가 deauthorized 로 남아 아예 안 보인다. 재시도로
        // 반드시 되살려야 한다 — 실패해도 로그로 남겨 운용자가 알게 한다.
        for(int i = 0; i < 5; i++){
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
            if(write_auth("1")){
                bewe_log_push(0,"[PWRCYCLE] reauthorize OK (retry %d)\n", i+1);
                return 0;
            }
        }
        bewe_log_push(2,"[PWRCYCLE] REAUTHORIZE FAILED - device left deauthorized!\n");
        return 3;
    }
    bewe_log_push(0,"[PWRCYCLE] done - device re-enumerating\n");
    return 0;
}

// ── FPGA 스펙트럼 모드 (BEWE 전용 BladeRF 게이트웨어, ~/FPGA/bladerf) ────────
// 게이트웨어는 rx_mux 5 에서 IQ 대신 스펙트럼 프레임을 SC16 스트림으로 내보낸다:
// 헤더 8워드(마커 2 + {drops,K} + 그룹번호 …) + 16384 bin × 16비트(1024·log2 Σ|X|²),
// FFT-shift 순서(−fs/2 먼저). rx_mux 0 은 순정 IQ 경로 그대로다.
static constexpr uint32_t FPGA_MAGIC0 = 0xB3EFA55Au, FPGA_MAGIC1 = 0x5AA5FE3Cu;
static constexpr int      FPGA_NB = 16384, FPGA_FRAME_WORDS = 8 + FPGA_NB/2;
static constexpr unsigned FPGA_MUX_SHIFT = 8, FPGA_MUX_MASK = 0x7u << FPGA_MUX_SHIFT, FPGA_MUX_SPEC = 5;
// 12비트 풀스케일 복소 톤 1프레임의 |X|² = 2^47.04 (bewe_fft 비트정확 모델) → 이걸 0 dBFS 로 둔다
static constexpr float    FPGA_FS_LOG2 = 47.04f;

static std::string fpga_rbf_path(const char* env, const char* home_rel){
    const char* e = getenv(env);
    if(e && *e) return e;
    const char* h = getenv("HOME");
    return std::string(h ? h : "") + home_rel;
}
static int fpga_set_mux(struct bladerf* d, unsigned mux){
    uint32_t g = 0;
    int s = bladerf_config_gpio_read(d, &g);
    if(s) return s;
    g = (g & ~FPGA_MUX_MASK) | (mux << FPGA_MUX_SHIFT);
    return bladerf_config_gpio_write(d, g);
}

bool FFTViewer::initialize_bladerf(float cf_mhz, float sr_msps){
    // 대역폭 확장 libbladeRF(bwx) 의 ADC 설정 상한 해제. 순정 libbladeRF 는 이 변수를 안 본다.
    setenv("BWX_ADC_MAX", "61440000", 0);
    if(getenv("BEWE_BLADERF_DEBUG")) bladerf_log_set_verbosity(BLADERF_LOG_LEVEL_DEBUG);
    // 새 핸들은 지역에서 열고 락 안에서 대입한다. 버린 캡처 스레드가 종료하면서
    // g_sdr_dev_mtx 아래 dev_blade 를 자기 핸들과 비교·정리하므로 락 밖 대입은 경합이다.
    struct bladerf* nd = nullptr;
    int s=bladerf_open(&nd,nullptr);
    if(s){ bewe_log("bladerf_open: %s\n",bladerf_strerror(s)); return false; }
    { std::lock_guard<std::mutex> lk(g_sdr_dev_mtx); dev_blade = nd; }
    // 실패 경로: 닫고 반드시 null — 남기면 set_gain UAF, 재연결/종료 경로 이중 close.
    auto fail_close = [&](){
        std::lock_guard<std::mutex> lk(g_sdr_dev_mtx);
        if(dev_blade == nd) dev_blade = nullptr;
        bladerf_close(nd);
    };

    s=bladerf_set_frequency(dev_blade,BLADERF_CHANNEL_RX(0),(uint64_t)(cf_mhz*1e6));
    if(s){ bewe_log("set_freq: %s\n",bladerf_strerror(s)); fail_close(); return false; }

    // 122.88 MSPS 는 OVERSAMPLE + SC8 에서만 열린다. 재연결이 이 SR 로 들어오면 그대로
    // set_sample_rate 하다 "out of range" 로 무한 재시도에 갇혔다 (2026-10-14 DGS-1).
    sc8_mode = (sr_msps*1e6f >= 122880000.f);
    if(sc8_mode){
        s=bladerf_enable_feature(dev_blade,BLADERF_FEATURE_OVERSAMPLE,true);
        if(s){ bewe_log("enable_feature(OVERSAMPLE): %s\n",bladerf_strerror(s)); fail_close(); return false; }
    }
    uint32_t actual=0;
    s=bladerf_set_sample_rate(dev_blade,BLADERF_CHANNEL_RX(0),(uint32_t)(sr_msps*1e6),&actual);
    if(s){ bewe_log("set_sr: %s\n",bladerf_strerror(s)); fail_close(); return false; }

    uint32_t actual_bw=0;
    s=bladerf_set_bandwidth(dev_blade,BLADERF_CHANNEL_RX(0),(uint32_t)(sr_msps*1e6*0.8f),&actual_bw);
    if(s){ bewe_log("set_bw: %s\n",bladerf_strerror(s)); fail_close(); return false; }

    // Manual Gain Control (AGC 비활성화)
    s=bladerf_set_gain_mode(dev_blade,BLADERF_CHANNEL_RX(0),BLADERF_GAIN_MGC);
    if(s) bewe_log("set_gain_mode: %s\n",bladerf_strerror(s));

    s=bladerf_set_gain(dev_blade,BLADERF_CHANNEL_RX(0),BLADERF_RX_GAIN);
    if(s){ bewe_log("set_gain: %s\n",bladerf_strerror(s)); fail_close(); return false; }

    s=bladerf_enable_module(dev_blade,BLADERF_CHANNEL_RX(0),true);
    if(s){ bewe_log("enable: %s\n",bladerf_strerror(s)); fail_close(); return false; }

    s=bladerf_sync_config(dev_blade,BLADERF_RX_X1,sc8_mode?BLADERF_FORMAT_SC8_Q7:BLADERF_FORMAT_SC16_Q11,512,16384,128,5000);
    if(s){ bewe_log("sync: %s\n",bladerf_strerror(s)); fail_close(); return false; }

    bewe_log("BladeRF: %.2f MHz  %.2f MSPS  BW %.2f MHz\n",cf_mhz,actual/1e6f,actual_bw/1e6f);

    hw = make_bladerf_config(actual);
    if(sc8_mode) hw.iq_scale = 128.0f; // SC8_Q7: 7bit > 128
    // 재초기화(chassis 1 / powercycle / 자동 재연결)에서는 운용자가 맞춰 둔 gain 을
    // 지켜야 한다. 무조건 gain_default 로 덮으면 복구 때마다 감도가 조용히 바뀐다
    // (DGS-X 실측: 21.0 dB > 10.0 dB). 최초 오픈일 때만 기본값을 채운다.
    if(gain_db <= 0.f) gain_db = hw.gain_default;
    std::memcpy(header.magic,"FFTD",4);
    fft_input_size = fft_size / FFT_PAD_FACTOR;  // fft_size is already padded in member init
    header.version=1; header.fft_size=fft_size; header.sample_rate=actual;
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
    memset(fft_in, 0, fft_size*sizeof(fftwf_complex));  // zero-pad region
    fft_plan=bewe_fft_plan(fft_size,fft_in,fft_out,FFTW_FORWARD,/*learn=*/true);
    memset(fft_in, 0, fft_size*sizeof(fftwf_complex)); // MEASURE가 입력 파괴 > 재초기화
    // Pre-compute Nuttall window + allocate VOLK mag_sq buffer
    if(win_buf) free(win_buf);
    win_buf=(float*)volk_malloc(fft_input_size*sizeof(float), volk_get_alignment());
    fill_nuttall_window(win_buf, fft_input_size);
    if(mag_sq_buf) volk_free(mag_sq_buf);
    mag_sq_buf=(float*)volk_malloc(fft_size*sizeof(float), volk_get_alignment());
    ring.resize(IQ_RING_CAPACITY*2,0);
    autoscale_req.store(true, std::memory_order_relaxed); // SDR (재)시작 시 자동 autoscale
    return true;
}

void FFTViewer::capture_and_process(){
    CapLifeGuard cap_life(&cap_exited);
    // 이 스레드가 쓰는 핸들(fpga_reopen 이 갈아끼우면 같이 갱신)과 세대. 버려진 뒤
    // sdr_up/재연결이 새 핸들을 열었으면 그건 남의 것이다 — 자기 것만 정리한다.
    const uint32_t my_gen = g_cap_gen.load(std::memory_order_relaxed);
    struct bladerf* my_blade = dev_blade;
    // RX 버퍼: fft_size와 무관하게 최소 32768 샘플 고정 > USB 오버헤드 최소화
    // + sync_rx 호출/캡처 스레드 웨이크업 1/4 (고SR context switch 절감, 지연 +0.8ms@40MSPS)
    static constexpr int RX_MIN = 32768;
    int rx_chunk = std::max(fft_input_size, RX_MIN);
    int16_t* iq_buf=new int16_t[rx_chunk*2];
    // FFT 처리용 오프셋 (rx_chunk 내 슬라이딩)
    int rx_pos = 0; // iq_buf 내 현재 읽기 위치 (샘플 단위)
    int rx_avail = 0; // iq_buf에 유효한 샘플 수

    std::vector<float> pacc(fft_size,0.0f); int fcnt=0;
    // 초기 안정화: 처음 N번 FFT 결과 버림
    static constexpr int WARMUP_FFTS = 30;
    int warmup_cnt = 0;
    // FFT 서브샘플링: waterfall 행당 최대 MAX_ROW_FFTS개 윈도우만 FFT, 나머지 스킵.
    // 행 rate(~18/s)는 유지, 행당 평균 표본 수만 감소 → 고SR 캡처 스레드 CPU 수배 절감.
    static constexpr int MAX_ROW_FFTS = 32;
    int win_skip = 0;

    // ── 스트림 에러 시 장치 정리 (핸들 누수 방지) ────────────────────────
    // 예전엔 dev_blade 를 nullptr 로 만들기만 하고 bladerf_close() 를 안 했다.
    // 그러면 libbladeRF 핸들이 누수돼 USB 장치가 이 프로세스에 claim 된 채 남고,
    // 재연결 경로의 `if(dev_blade){ bladerf_close(...) }` 는 이미 nullptr 이라 안 돌며,
    // hw_detect 의 bladerf_get_device_list() 가 0 을 반환 → "No SDR device found" 를
    // 프로세스 재시작 전까지 무한 반복한다 (2026-07-12 DGS-5 실장애: 일시적 RX 에러
    // 하나가 64분 영구 장애로 굳음). 반드시 닫고 나간다.
    // 현재 핸들이 이 스레드 것일 때만 닫는다. 다르면(버려진 사이 새 핸들이 열림)
    // 손대지 않고 자기 핸들은 누수시킨다 — 재열거된 장치의 옛 핸들이라 정리 가치가 없고,
    // 닫는 도중 새 핸들 쪽 장치 상태를 건드릴 위험만 있다.
    auto blade_teardown = [&](){
        std::lock_guard<std::mutex> lk(g_sdr_dev_mtx);
        if(dev_blade && dev_blade == my_blade){
            bladerf_enable_module(dev_blade, BLADERF_CHANNEL_RX(0), false);
            bladerf_close(dev_blade);
            dev_blade = nullptr;
            sdr_temp_c.store(0, std::memory_order_relaxed);
        }
        my_blade = nullptr;
    };
    // sync_rx 연속 타임아웃 상한 (3s x 3 = 9s). FFT-stall watchdog(10s)보다 먼저 스스로 감지.
    static constexpr int RX_TIMEOUT_MAX = 3;
    int rx_timeouts = 0;

    // ── FPGA 스펙트럼 모드 ────────────────────────────────────────────────
    // 재연결로 새 캡처 스레드가 뜨면 항상 IQ 모드에서 시작한다 (장치 쪽 mux 도 0 으로).
    fpga_mode = false;
    fpga_state.store(0, std::memory_order_relaxed);
    if(dev_blade) fpga_set_mux(dev_blade, 0);
    std::vector<uint32_t> fpga_buf(32768), fpga_fr(FPGA_FRAME_WORDS);
    std::vector<float> fpga_bin(FPGA_NB);
    int fpga_fill = -1, fpga_acc_n = 0, fpga_skip = 0;
    uint32_t fpga_prev = 0;

    // FPGA 를 다시 올린 뒤에는 같은 핸들을 계속 쓰면 RFIC 보정이 타임아웃난다
    // (실측 2026-10-14: set_sample_rate → "Calibration TIMEOUT (0x16, 0x80)" 후 장치가
    // 'Insufficient initialization' 으로 굳음). 단독 시험처럼 닫고 새로 연다.
    auto fpga_reopen = [&]() -> bool {
        {
            std::lock_guard<std::mutex> lk(g_sdr_dev_mtx);
            bladerf_close(dev_blade);
            dev_blade = nullptr;
            my_blade = nullptr;
        }
        struct bladerf* d = nullptr;
        int s = bladerf_open(&d, nullptr);
        if(s){ bewe_log("[FPGA] reopen failed: %s\n", bladerf_strerror(s)); return false; }
        { std::lock_guard<std::mutex> lk(g_sdr_dev_mtx); dev_blade = d; my_blade = d; }
        return true;
    };
    // 기존 IQ 설정으로 되돌린다 — 포맷/OVERSAMPLE/SR/BW/sync 는 아래 SR 변경 경로가 다시 잡는다.
    auto fpga_reinit_iq = [&](){
        bladerf_enable_feature(dev_blade, BLADERF_FEATURE_OVERSAMPLE, false);
        sc8_mode = false;
        bladerf_set_gain_mode(dev_blade, BLADERF_CHANNEL_RX(0), BLADERF_GAIN_MGC);
        bladerf_set_frequency(dev_blade, BLADERF_CHANNEL_RX(0), header.center_frequency);
        pending_sr_msps = header.sample_rate / 1e6f;
        sr_change_req = true;
    };
    auto fpga_leave = [&](){
        fpga_state.store(2, std::memory_order_relaxed);
        fpga_set_mux(dev_blade, 0);
        bladerf_enable_module(dev_blade, BLADERF_CHANNEL_RX(0), false);
        const std::string rbf = fpga_rbf_path("BEWE_FPGA_STOCK_RBF",
                                              "/FPGA/bladerf/backup/stock_flash/stock_hostedxA9.rbf");
        if(access(rbf.c_str(), R_OK) == 0){
            int s = bladerf_load_fpga(dev_blade, rbf.c_str());
            bewe_log("[FPGA] stock image %s: %s\n", rbf.c_str(), s ? bladerf_strerror(s) : "loaded");
            if(!fpga_reopen()){
                fpga_mode = false;
                fpga_state.store(0, std::memory_order_relaxed);
                sdr_stream_error.store(true);   // 재연결 경로가 장치를 다시 잡는다
                return;
            }
        } else {
            // mux 0 이 순정 IQ 경로라 이미지를 못 바꿔도 IQ 는 정상 동작한다.
            bewe_log("[FPGA] stock image %s not found - keeping BEWE gateware (mux 0 = stock IQ)\n", rbf.c_str());
        }
        fpga_mode = false;
        fpga_reinit_iq();
        fpga_state.store(0, std::memory_order_relaxed);
        bewe_log("[FPGA] spectrum mode off\n");
    };
    auto fpga_enter = [&](){
        const std::string rbf = fpga_rbf_path("BEWE_FPGA_SPEC_RBF",
                                              "/FPGA/bladerf/firmware/timing_fix_v3_GOOD/hosted.rbf");
        fpga_state.store(2, std::memory_order_relaxed);
        bladerf_enable_module(dev_blade, BLADERF_CHANNEL_RX(0), false);
        int s = bladerf_load_fpga(dev_blade, rbf.c_str());
        if(s){
            bewe_log("[FPGA] load %s failed: %s\n", rbf.c_str(), bladerf_strerror(s));
            fpga_reinit_iq();
            fpga_state.store(0, std::memory_order_relaxed);
            return;
        }
        if(!fpga_reopen()){
            fpga_state.store(0, std::memory_order_relaxed);
            sdr_stream_error.store(true);
            return;
        }
        // 새로 연 핸들은 RFIC 가 초기값이라 전부 다시 잡는다.
        // 순서: SC16 sync 를 OVERSAMPLE 보다 먼저 (2025.10 은 OVERSAMPLE 이 켜진 뒤의 SC16 을 거부).
        const uint32_t sr = header.sample_rate;
        bladerf_set_frequency(dev_blade, BLADERF_CHANNEL_RX(0), header.center_frequency);
        // 스펙트럼 스트림은 ~1.6 MB/s 라 버퍼 하나(16384 샘플)가 차는 데 ~40 ms 걸린다. IQ 처럼
        // 전송 128개를 걸어두면 마지막 전송이 5 s 를 넘겨 'Transfer timed out' 이 쏟아진다.
        s = bladerf_sync_config(dev_blade, BLADERF_RX_X1, BLADERF_FORMAT_SC16_Q11, 32, 16384, 16, 5000);
        const bool os = sr >= 122880000;
        if(!s) s = bladerf_enable_feature(dev_blade, BLADERF_FEATURE_OVERSAMPLE, os);
        uint32_t asr = 0, abw = 0;
        if(!s) s = bladerf_set_sample_rate(dev_blade, BLADERF_CHANNEL_RX(0), sr, &asr);
        if(!s) bladerf_set_bandwidth(dev_blade, BLADERF_CHANNEL_RX(0), (uint32_t)(asr*0.8f), &abw);
        bladerf_set_gain_mode(dev_blade, BLADERF_CHANNEL_RX(0), BLADERF_GAIN_MGC);
        set_gain(gain_db);
        if(!s) s = fpga_set_mux(dev_blade, FPGA_MUX_SPEC);
        if(!s) s = bladerf_enable_module(dev_blade, BLADERF_CHANNEL_RX(0), true);
        if(s){
            bewe_log("[FPGA] configure failed: %s - back to IQ\n", bladerf_strerror(s));
            fpga_mode = true;   // fpga_leave 가 정리하도록
            fpga_leave();
            return;
        }
        fpga_mode = true; sc8_mode = false;
        fpga_fill = -1; fpga_prev = 0; fpga_acc_n = 0; fpga_skip = 2;   // 첫 그룹은 시작 과도라 버린다
        std::fill(pacc.begin(), pacc.end(), 0.0f); fcnt = 0;
        rx_avail = 0; rx_pos = 0;
        autoscale_req.store(true, std::memory_order_relaxed);
        LongWaterfall::request_rotate();
        fpga_state.store(1, std::memory_order_relaxed);
        bewe_log("[FPGA] spectrum mode on: %s, %.2f MS/s (oversample=%d) BW %.2f MHz\n",
                 rbf.c_str(), asr/1e6f, (int)os, abw/1e6f);
    };
    // 스펙트럼 프레임 1개 → 현재 fft_size 로 재표본해 pacc 에 누적, IQ 모드와 같은 행 속도로 커밋
    auto fpga_frame = [&](){
        if(fpga_skip > 0){ fpga_skip--; return; }
        if(!render_visible.load(std::memory_order_relaxed) ||
           spectrum_pause.load(std::memory_order_relaxed)) return;
        const int K = std::max(1u, fpga_fr[3] & 0xffffu);
        const float inv = 1.0f / ((float)K * exp2f(FPGA_FS_LOG2));
        // payload 워드 j = {bin(2j+1), bin(2j)}, FFT-shift 순서 → natural 순서(DC 가 0번)로
        for(int p = 0; p < FPGA_NB; p++){
            const uint32_t w = fpga_fr[8 + (p >> 1)];
            const uint32_t val = (p & 1) ? (w >> 16) : (w & 0xffffu);
            fpga_bin[(p + FPGA_NB/2) & (FPGA_NB-1)] = exp2f(val / 1024.0f) * inv + 1e-10f;
        }
        const int M = fft_size;
        if(M <= FPGA_NB){
            for(int t = 0; t < M; t++){
                const int a = (int)((int64_t)t*FPGA_NB/M), b = (int)((int64_t)(t+1)*FPGA_NB/M);
                float sum = 0.f;
                for(int k = a; k < b; k++) sum += fpga_bin[k];
                pacc[t] += sum / (float)(b - a);
            }
        } else {
            for(int t = 0; t < M; t++) pacc[t] += fpga_bin[(int64_t)t*FPGA_NB/M];
        }
        fpga_acc_n++;
        const float fps     = header.sample_rate / ((float)FPGA_NB * K);
        const float rows_ps = header.sample_rate / ((float)fft_input_size * std::max(1, time_average));
        const int   need    = std::max(1, (int)lrintf(fps / std::max(1.0f, rows_ps)));
        if(fpga_acc_n >= need){
            pacc[0] = (pacc[1] + pacc[M-1]) * 0.5f;
            commit_fft_row(pacc, fpga_acc_n);
            std::fill(pacc.begin(), pacc.end(), 0.0f);
            fpga_acc_n = 0;
        }
    };
    // 온도는 장치를 소유한 이 스레드에서만 읽는다 (fft_viewer.hpp 의 sdr_temp_c 주석 참조).
    auto temp_last = std::chrono::steady_clock::now() - std::chrono::seconds(2);

    // sdr_stream_error 를 루프 조건에 포함: watchdog 등 외부에서 에러를 세팅했을 때
    // 캡처 스레드가 스스로 빠져나와야 cap.join() 이 걸리지 않는다 (안 그러면 재연결
    // 스레드가 join 에서 영구 블록 → USB reset/재초기화가 아예 실행되지 않음).
    while(is_running && !sdr_stream_error.load(std::memory_order_relaxed)
          && g_cap_gen.load(std::memory_order_relaxed) == my_gen){
        // ── RFIC 온도 발행 (2s) ───────────────────────────────────────────
        // 하트비트가 부르던 것을 여기로 옮겼다. 제어 전송이 sync_rx 와 같은 스레드에서
        // 직렬화되므로 스트리밍 중 동시 접근도 사라진다.
        {
            auto now_t = std::chrono::steady_clock::now();
            if(std::chrono::duration<float>(now_t - temp_last).count() >= 2.0f){
                temp_last = now_t;
                float _t = 0.f;
                if(bladerf_get_rfic_temperature(dev_blade, &_t) == 0)
                    sdr_temp_c.store((uint8_t)std::min(255.f, std::max(0.f, _t)),
                                     std::memory_order_relaxed);
            }
        }

        // ── Pause (타임머신 모드) ─────────────────────────────────────────
        if(capture_pause.load(std::memory_order_relaxed)){
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            rx_avail=0; rx_pos=0;
            continue;
        }

        // ── FPGA 스펙트럼 모드 전환 (/fpga on|off) — 장치를 소유한 이 스레드에서만 ──
        {
            const int freq_fpga = fpga_req.exchange(-1, std::memory_order_acq_rel);
            if(freq_fpga == 1 && !fpga_mode)      fpga_enter();
            else if(freq_fpga == 0 && fpga_mode)  fpga_leave();
        }
        if(!dev_blade || sdr_stream_error.load(std::memory_order_relaxed)) break;
        // FPGA 모드에선 SR 을 바꾸지 않는다 (아래 SR 경로는 IQ 포맷을 다시 잡는다).
        if(fpga_mode && sr_change_req){
            sr_change_req = false;
            bewe_log("[FPGA] sample-rate change ignored in FPGA spectrum mode\n");
        }

        // ── FFT size change — off-lock 재할당 + atomic swap (broadcast race 방지)
        if(fft_size_change_req){
            fft_size_change_req=false; int ns=pending_fft_size;
            int new_input = ns;
            int new_fft_sz = ns * FFT_PAD_FACTOR;
            // demod 스레드 일시 정지: ring 접근 충돌 방지
            size_t cur_wp = ring_wp.load(std::memory_order_relaxed);
            for(int ci=0;ci<MAX_CHANNELS;ci++)
                channels[ci].dem_rp.store(cur_wp, std::memory_order_release);
            std::this_thread::sleep_for(std::chrono::milliseconds(10));

            // ① Off-lock: capture 전용 FFTW/VOLK 자원 재구성
            bewe_fftw_destroy(fft_plan); fftwf_free(fft_in); fftwf_free(fft_out);
            fft_in =fftwf_alloc_complex(new_fft_sz);
            fft_out=fftwf_alloc_complex(new_fft_sz);
            memset(fft_in, 0, new_fft_sz*sizeof(fftwf_complex));
            fft_plan=bewe_fft_plan(new_fft_sz,fft_in,fft_out,FFTW_FORWARD,/*learn=*/false);
            memset(fft_in, 0, new_fft_sz*sizeof(fftwf_complex)); // MEASURE가 입력 파괴 > 재초기화
            if(win_buf) volk_free(win_buf);
            win_buf=(float*)volk_malloc(new_input*sizeof(float), volk_get_alignment());
            fill_nuttall_window(win_buf, new_input);
            if(mag_sq_buf) volk_free(mag_sq_buf);
            mag_sq_buf=(float*)volk_malloc(new_fft_sz*sizeof(float), volk_get_alignment());
            rx_chunk = std::max(new_input, RX_MIN);
            delete[] iq_buf; iq_buf=new int16_t[rx_chunk*2];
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
            LongWaterfall::request_rotate();   // fft_size changed → new file
            continue;
        }

        // ── Sample rate change ────────────────────────────────────────────
        if(sr_change_req){
            sr_change_req=false;
            uint32_t new_sr = (uint32_t)(pending_sr_msps * 1e6f);

            // TM IQ 리셋: on/off 여부 관계없이 기존 롤링 파일 삭제 후 재생성
            bool tm_was_on = tm_iq_on.load(std::memory_order_relaxed);
            if(tm_was_on) tm_iq_on.store(false);
            tm_iq_close(); // fd 닫기 + 상태 초기화 (이미 closed면 no-op)
            // 기존 SR 롤링 파일 삭제 (SR 불일치 방지)
            {
                std::string tm_dir = BEWEPaths::time_temp_dir();
                char old_path[256];
                snprintf(old_path, sizeof(old_path), "%s/iq_rolling_%uMSPS.wav",
                         tm_dir.c_str(), header.sample_rate/1000000);
                if(access(old_path, F_OK)==0){ remove(old_path); }
            }

            // 122.88M 이상 > SC8_Q7 (8bit) + OVERSAMPLE, 그 외 > SC16_Q11 (16bit)
            bool was_sc8 = sc8_mode;
            sc8_mode = (new_sr >= 122880000);
            bladerf_enable_module(dev_blade,BLADERF_CHANNEL_RX(0),false);

            // OVERSAMPLE 피쳐: SC8 진입 시 enable, 복귀 시 disable
            if(sc8_mode != was_sc8){
                int fe = bladerf_enable_feature(dev_blade, BLADERF_FEATURE_OVERSAMPLE, sc8_mode);
                if(fe) bewe_log("enable_feature(OVERSAMPLE,%d): %s\n", sc8_mode, bladerf_strerror(fe));
            }

            uint32_t actual_sr=0, actual_bw=0;
            int sr_err = bladerf_set_sample_rate(dev_blade,BLADERF_CHANNEL_RX(0),new_sr,&actual_sr);
            if(sr_err){
                bewe_log("set_sr(%u): %s\n", new_sr, bladerf_strerror(sr_err));
                // 실패 시 libbladeRF 는 actual 을 안 쓴다 (0) → 이전 SR/포맷으로 되돌린다
                if(sc8_mode != was_sc8){
                    sc8_mode = was_sc8;
                    bladerf_enable_feature(dev_blade, BLADERF_FEATURE_OVERSAMPLE, sc8_mode);
                }
                actual_sr = 0;
                if(bladerf_set_sample_rate(dev_blade,BLADERF_CHANNEL_RX(0),header.sample_rate,&actual_sr) || !actual_sr){
                    sdr_stream_error.store(true);   // 재연결 경로가 장치를 다시 잡는다
                    break;
                }
            }
            bladerf_format fmt = sc8_mode ? BLADERF_FORMAT_SC8_Q7 : BLADERF_FORMAT_SC16_Q11;

            // BW: 최대한 열기 (AD9361이 지원하는 범위로 자동 클램프됨)
            uint32_t req_bw = (uint32_t)(actual_sr*0.8f);
            int bw_err = bladerf_set_bandwidth(dev_blade,BLADERF_CHANNEL_RX(0),req_bw,&actual_bw);
            if(bw_err) bewe_log("set_bw(%u): %s\n", req_bw, bladerf_strerror(bw_err));

            bladerf_enable_module(dev_blade,BLADERF_CHANNEL_RX(0),true);
            int sc_err = bladerf_sync_config(dev_blade,BLADERF_RX_X1,fmt,512,16384,128,5000);
            if(sc_err) bewe_log("sync_config(fmt=%d): %s\n", (int)fmt, bladerf_strerror(sc_err));

            bewe_log("SC8=%d req=%u actual_sr=%u actual_bw=%u\n", sc8_mode, new_sr, actual_sr, actual_bw);

            // HW 파라미터 갱신
            hw = make_bladerf_config(actual_sr);
            if(sc8_mode) hw.iq_scale = 128.0f; // SC8_Q7: 7bit > 128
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

            rx_chunk = std::max(fft_input_size, RX_MIN);
            delete[] iq_buf; iq_buf = new int16_t[rx_chunk*2];
            rx_pos=0; rx_avail=0;
            pacc.assign(fft_size,0.0f); fcnt=0; warmup_cnt=0;
            texture_needs_recreate=true;
            // SR 변경 > 신호 크기 스케일이 달라질 수 있어 오토스케일 재트리거
            autoscale_accum.clear(); autoscale_init=false; autoscale_active=true;
            autoscale_wp=0; autoscale_buf_full=false;
            sq_recalib_req.store(true, std::memory_order_relaxed);  // 노이즈플로어 변동 → 자동 스컬치 재캘리브
            // TM IQ: SC8 모드(122.88M)에서는 롤링 IQ 비활성화
            if(tm_was_on && !sc8_mode){
                tm_iq_open();
                // open 거부(디스크 예산 초과) 시 OFF 유지
                if(tm_iq_file_ready) tm_iq_on.store(true);
            }
            // SR 변경 후 게인 재적용 (BladeRF가 SR 변경 시 게인을 리셋할 수 있음)
            set_gain(gain_db);
            dem_restart_needed.store(true); // demod가 새 SR로 재초기화되도록
            bewe_log("SR > %.2f MSPS  BW > %.2f MHz\n", actual_sr/1e6f, actual_bw/1e6f);
            // SR 변경으로 가시 대역폭이 달라짐 → 범위 재평가 (Holding/Active 전환)
            update_dem_by_freq(header.center_frequency/1e6f);
            continue;
        }

        // ── Frequency change ──────────────────────────────────────────────
        if(freq_req.load(std::memory_order_acquire)&&!freq_prog){
            freq_prog=true;
            const float cf = pending_cf.load(std::memory_order_relaxed);
            int s=bladerf_set_frequency(dev_blade,BLADERF_CHANNEL_RX(0),(uint64_t)(cf*1e6));
            if(!s){
                {std::lock_guard<std::mutex> lk(data_mtx);
                 header.center_frequency=(uint64_t)(cf*1e6);}
                live_cf_hz.store((uint64_t)(cf*1e6), std::memory_order_release);
                LongWaterfall::request_rotate();   // CF changed → new file
                bewe_log("Freq > %.2f MHz\n",cf);
                autoscale_accum.clear(); autoscale_init=false; autoscale_active=true;
                autoscale_wp=0; autoscale_buf_full=false;
                autoscale_req.store(false, std::memory_order_relaxed);  // 방금 리셋했으니 중복 트리거 소거
                sq_recalib_req.store(true, std::memory_order_relaxed);  // 노이즈플로어 변동 → 자동 스컬치 재캘리브
                warmup_cnt=0;
                update_dem_by_freq(cf);
            }
            freq_req.store(false, std::memory_order_relaxed); freq_prog=false;
        }

        // ── FPGA 스펙트럼 모드 RX: 프레임 스트림 파싱 (IQ ring / 채널은 쓰지 않는다) ──
        if(fpga_mode){
            int status = bladerf_sync_rx(dev_blade, fpga_buf.data(), (unsigned)fpga_buf.size(), nullptr, 3000);
            if(g_cap_gen.load(std::memory_order_relaxed) != my_gen) break;   // 버려짐 — 아무것도 만지지 않는다
            if(status){
                if(status == BLADERF_ERR_TIMEOUT && ++rx_timeouts < RX_TIMEOUT_MAX) continue;
                bewe_log("[FPGA] RX error: %s - reconnecting\n", bladerf_strerror(status));
                blade_teardown();
                sdr_stream_error.store(true);
                break;
            }
            rx_timeouts = 0;
            for(uint32_t w : fpga_buf){
                if(fpga_fill < 0){
                    if(fpga_prev == FPGA_MAGIC0 && w == FPGA_MAGIC1){
                        fpga_fr[0] = FPGA_MAGIC0; fpga_fr[1] = FPGA_MAGIC1; fpga_fill = 2;
                    }
                } else {
                    fpga_fr[fpga_fill++] = w;
                    if(fpga_fill == FPGA_FRAME_WORDS){ fpga_fill = -1; fpga_frame(); }
                }
                fpga_prev = w;
            }
            continue;
        }

        // ── RX: 고정 청크(min 8192)로 읽기 > fft_size 무관 일정 throughput ──
        if(rx_avail == 0){
            int status=bladerf_sync_rx(dev_blade,iq_buf,rx_chunk,nullptr,3000);
            if(g_cap_gen.load(std::memory_order_relaxed) != my_gen) break;   // 버려짐 — 아무것도 만지지 않는다
            if(status){
                if(status==BLADERF_ERR_TIMEOUT){
                    // is_fpga_configured: 1=정상, 0=미구성, <0=조회 실패(장치 이상).
                    // 예전 코드는 `!bladerf_is_fpga_configured(...)` 라 음수(조회 실패)를
                    // 0(=거짓) 이 아닌 참으로 봐서 "정상" 으로 오판 → 타임아웃 루프에 갇힘.
                    int fc = dev_blade ? bladerf_is_fpga_configured(dev_blade) : 0;
                    if(fc <= 0){
                        fprintf(stderr,"BladeRF: device lost during timeout (fpga=%d)\n", fc);
                        bewe_log("BladeRF: device lost (fpga=%d)\n", fc);
                        blade_teardown();
                        sdr_stream_error.store(true);
                        break;
                    }
                    // 연속 타임아웃 = 스트림 사망. 예전엔 여기서 무한히 10ms sleep 만 돌아
                    // CPU ~0% 로 조용히 멎은 채 sdr_stream_error 도 안 세워 재연결이 영영
                    // 트리거되지 않았다 (silent death).
                    if(++rx_timeouts >= RX_TIMEOUT_MAX){
                        fprintf(stderr,"BladeRF: RX stalled (%d consecutive timeouts) - reconnecting\n",
                                rx_timeouts);
                        bewe_log("BladeRF: RX stalled (%dx timeout) - reconnecting\n", rx_timeouts);
                        blade_teardown();
                        sdr_stream_error.store(true);
                        break;
                    }
                    std::this_thread::sleep_for(std::chrono::milliseconds(10));
                    continue;
                }
                bewe_log("RX error: %s\n",bladerf_strerror(status));
                fprintf(stderr,"BladeRF: fatal RX error (%d) - SDR disconnected\n", status);
                blade_teardown();
                sdr_stream_error.store(true);
                break;
            }
            rx_timeouts = 0;   // 정상 수신 → 연속 타임아웃 카운터 리셋
            // SC8_Q7: int8 샘플을 int16으로 확장 (뒤에서부터 > in-place 안전)
            if(sc8_mode){
                int8_t* i8 = (int8_t*)iq_buf;
                for(int k = rx_chunk*2 - 1; k >= 0; k--)
                    iq_buf[k] = (int16_t)i8[k];
            }
            // IQ Ring write: 전체 청크를 한 번에 ring에 추가
            bool need_ring=rec_on.load(std::memory_order_relaxed)
                          ||mod_wants_ring.load(std::memory_order_relaxed); // 광대역 모듈(WiFi)이 full-rate ring 요청
            if(!need_ring) for(int i=0;i<MAX_CHANNELS;i++){
                if(channels[i].dem_run.load() || channels[i].iq_only_run.load()){need_ring=true;break;}
            }
            bool need_tm=!sc8_mode&&tm_iq_on.load(std::memory_order_relaxed)&&(warmup_cnt>=WARMUP_FFTS);
            if(need_ring||need_tm){
                size_t wp=ring_wp.load(std::memory_order_relaxed);
                size_t n=(size_t)rx_chunk, cap=IQ_RING_CAPACITY;
                if(wp+n<=cap) memcpy(&ring[wp*2],iq_buf,n*2*sizeof(int16_t));
                else{
                    size_t p1=cap-wp, p2=n-p1;
                    memcpy(&ring[wp*2],iq_buf,p1*2*sizeof(int16_t));
                    memcpy(&ring[0],iq_buf+p1*2,p2*2*sizeof(int16_t));
                }
                ring_wp.store((wp+n)&IQ_RING_MASK,std::memory_order_release);
                if(need_tm) tm_iq_write(iq_buf,(int)n);
            }
            rx_pos=0; rx_avail=rx_chunk;
        }

        // ── FFT: 버퍼에서 fft_input_size씩 처리 ─────────────────────────
        // 남은 샘플이 fft_input_size 미만이면 다음 RX로
        if(rx_avail < fft_input_size){ rx_avail=0; rx_pos=0; continue; }

        const int16_t* iq = iq_buf + rx_pos*2;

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
            // Fill input samples (first fft_input_size), rest stays zero (zero-padding)
            // 역수 곱 — Pluto/Kraken 백엔드와 동일하게 샘플당 나눗셈 제거
            const float inv_scale = 1.0f/hw.iq_scale;
            for(int i=0;i<fft_input_size;i++){
                fft_in[i][0]=iq[i*2]*inv_scale;
                fft_in[i][1]=iq[i*2+1]*inv_scale;
            }
            // Nuttall window via VOLK SIMD (complex × real element-wise)
            volk_32fc_32f_multiply_32fc((lv_32fc_t*)fft_in, (lv_32fc_t*)fft_in,
                                        win_buf, fft_input_size);
            // pad region은 init/resize 시 한 번만 0 초기화 (out-of-place FFT > fft_in 불변)
            fftwf_execute(fft_plan);
            {
                // VOLK magnitude squared: |X[k]|² for all bins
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
    delete[] iq_buf;
    blade_teardown();
}
// ── 캡처 공용: 누적 파워(pacc,fcnt) → dB 행 커밋 ─────────────────────────
// 4개 SDR 백엔드(rtlsdr/bladerf/pluto/kraken)에 바이트동일하게 복붙돼 있던 블록의
// 단일 정본. dB 변환(VOLK) + autoscale + 행 북키핑 + 방송 신호까지.
// data_mtx 는 이 안에서 잡는다 — 기존 각 백엔드와 동일한 락 범위.
void FFTViewer::commit_fft_row(const std::vector<float>& pacc, int fcnt){
    int fi=total_ffts%FFT_HISTORY_ROWS;
    float* rowp=fft_data.data()+fi*fft_size;
    // 오토스케일 확정은 표본 복사 + nth_element 라 data_mtx 밖에서 한다 (accum 은 캡처 스레드 소유).
    size_t as_fin_n=0; bool as_deadline=false;
    {std::lock_guard<std::mutex> lk(data_mtx);
     // current_spectrum은 UI 스레드 전용 > 캡처 쓰기 금지 (race 유발)
     // dB 변환: 10*log10(pacc/fcnt) = 3.0103*log2(pacc) - 10*log10(fcnt).
     // 스칼라 log10f 루프(bin 당 1회) → VOLK SIMD log2 로 교체 (NEON/AVX).
     // pacc 는 항상 >=1e-10 (누적 시 +1e-10f) 이라 -inf 없음. 오차 <1e-3 dB.
     {
         volk_32f_log2_32f(rowp, pacc.data(), (unsigned int)fft_size);
         volk_32f_s32f_multiply_32f(rowp, rowp, 3.01029996f, (unsigned int)fft_size);
         const float row_off = 10.0f*log10f((float)fcnt);
         for(int i=0;i<fft_size;i++) rowp[i] -= row_off;
     }
     // 비-캡처 스레드 요청 처리 (set_frequency/init) — 여기서만 autoscale 상태 변경 (레이스 X)
     if(autoscale_req.exchange(false)){
         autoscale_accum.clear(); autoscale_init=false; autoscale_active=true;
         autoscale_wp=0; autoscale_buf_full=false;
         sq_recalib_req.store(true, std::memory_order_relaxed);  // 노이즈플로어 변동 → 자동 스컬치 재캘리브
     }
     if(autoscale_active){
         auto now_as=std::chrono::steady_clock::now();
         if(autoscale_start==std::chrono::steady_clock::time_point{})
             autoscale_start=now_as;   // 데드라인 기준 — 재트리거로 되감지 않는다
         if(!autoscale_init){
             size_t cap=(size_t)fft_size*100;
             if(autoscale_accum.size()!=cap) autoscale_accum.assign(cap,0.0f);
             autoscale_wp=0; autoscale_buf_full=false;
             autoscale_last=now_as;
             autoscale_init=true;
         }
         size_t cap=autoscale_accum.size();
         for(int i=1;i<fft_size;i++){
             autoscale_accum[autoscale_wp]=rowp[i];
             if(++autoscale_wp>=cap){ autoscale_wp=0; autoscale_buf_full=true; }
         }
         float el=std::chrono::duration<float>(now_as-autoscale_last).count();
         float el_total=std::chrono::duration<float>(now_as-autoscale_start).count();
         bool  deadline=el_total>=AUTOSCALE_DEADLINE_S;   // 재트리거 폭주 시 강제 확정
         if((el>=1.0f||deadline)&&(autoscale_buf_full||autoscale_wp>0)){
             as_fin_n=autoscale_buf_full?cap:autoscale_wp;
             as_deadline=deadline;
             autoscale_active=false; autoscale_init=false;
             autoscale_wp=0; autoscale_buf_full=false;
             autoscale_start=std::chrono::steady_clock::time_point{};
         }
     }
     else {
         // 10초마다 천장 초과 감시. 양자화는 [power_min..power_max] 밖을 잘라 버리므로
         // (net_server.cpp broadcast_fft), 창을 잡은 뒤 더 강한 신호가 나타나면 그 초과분은
         // 전송 단계에서 사라진다. JOIN 에도 같은 주기의 감시가 있지만 그쪽이 보는 값은
         // 이미 255 에 눌린 뒤라 초과 사실 자체를 못 본다 — 잘림을 감지할 수 있는 건
         // float 행을 쥐고 있는 여기뿐이다.
         //
         // 바닥(노이즈플로어가 내려가 동적범위를 낭비하는 경우)은 보지 않는다. 그건 대비만
         // 손해고 정보는 안 잃는데, 재조정마다 HIST 파일이 갈리기 때문이다.
         auto now_c = std::chrono::steady_clock::now();
         if(autoscale_ceil_last == std::chrono::steady_clock::time_point{})
             autoscale_ceil_last = now_c;
         if(std::chrono::duration<float>(now_c - autoscale_ceil_last).count() >= 10.0f){
             autoscale_ceil_last = now_c;
             float mx = -1e30f;
             for(int i=1;i<fft_size;i++) if(rowp[i] > mx) mx = rowp[i];
             if(mx > header.power_max){
                 bewe_log_push(0,"[autoscale] peak %.1f > pmax %.1f - re-fitting\n",
                               mx, header.power_max);
                 autoscale_accum.clear(); autoscale_init=false; autoscale_active=true;
                 autoscale_wp=0; autoscale_buf_full=false;
             }
         }
     }
     total_ffts++; current_fft_idx=total_ffts-1;
     header.num_ffts=std::min(total_ffts,FFT_HISTORY_ROWS);
     row_write_pos[current_fft_idx%MAX_FFTS_MEMORY]=tm_iq_write_sample;
     row_wall_ms[current_fft_idx%MAX_FFTS_MEMORY]=(int64_t)(std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::system_clock::now().time_since_epoch()).count());
     if(tm_iq_on.load(std::memory_order_relaxed))
         tm_mark_rows(current_fft_idx%MAX_FFTS_MEMORY);
     else
         iq_row_avail[current_fft_idx%MAX_FFTS_MEMORY]=false;
     tm_add_time_tag(current_fft_idx);
     net_bcast_seq.fetch_add(1, std::memory_order_release);
     net_bcast_cv.notify_one();
    }
    if(as_fin_n){
        const size_t n=as_fin_n;
        std::vector<float> tmp(autoscale_accum.begin(),
                               autoscale_accum.begin()+(ptrdiff_t)n);
        size_t idx_lo=(size_t)(n*0.15f);
        std::nth_element(tmp.begin(),tmp.begin()+(ptrdiff_t)idx_lo,tmp.end());
        float noise=tmp[idx_lo];
        float peak=*std::max_element(tmp.begin(),tmp.end());
        // 창 하한의 기준이 되는 관측 최솟값. nth_element 가 idx_lo 앞을
        // 이미 그보다 작은 것들로 갈라놨으므로 거기서만 찾으면 된다.
        // 스퍼 하나에 창이 끌려가지 않게 하위 0.5% 분위수를 쓴다.
        size_t idx_min=(size_t)(n*0.005f);
        std::nth_element(tmp.begin(),tmp.begin()+(ptrdiff_t)idx_min,
                         tmp.begin()+(ptrdiff_t)idx_lo);
        float lo_db=tmp[idx_min];
        {std::lock_guard<std::mutex> lk(data_mtx);
         autoscale_db_window(noise,peak,lo_db,display_power_min,display_power_max);
         header.power_min=display_power_min;
         header.power_max=display_power_max;
         // 이제 진짜 창이 잡혔다 — 재접속이 이걸 기본값으로 되돌리지 않게 한다.
         quant_window_valid = true;
         cached_sp_idx=-1;}
        bewe_log_push(0,"[autoscale]%s noise=%.1f peak=%.1f lo=%.1f → pmin=%.1f pmax=%.1f\n",
            as_deadline?" (deadline)":"", noise, peak, lo_db,
            display_power_min, display_power_max);
    }
}
