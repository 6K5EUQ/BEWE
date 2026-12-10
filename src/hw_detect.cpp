#include "fft_viewer.hpp"
#include <libbladeRF.h>
#include <rtl-sdr.h>
#include <iio.h>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <string>
#include <mutex>

// SDR 장치 핸들(dev_blade/dev_rtl/pluto_*) 닫기·재열기와 set_gain(네트워크/메인 스레드)을
// 직렬화한다. 핸들을 닫거나 바꾸는 쪽은 close+null(또는 새 핸들 대입) 구간만 이 락을 잡고,
// 락을 쥔 채 set_gain 을 부르지 않는다 (leaf 락 — 안에서 다른 락을 잡지 않음).
std::mutex g_sdr_dev_mtx;

// 캡처 스레드 세대. HOST 가 갇힌 캡처 스레드를 detach(버림)할 때 1 올린다.
// 각 캡처 루프는 시작 시 값을 들고 있다가 달라지면 아무것도 만지지 않고 빠진다 —
// 버린 스레드가 깨어나 새 캡처의 plan/핸들을 쓰거나 sdr_stream_error 를 세우지 않게.
std::atomic<uint32_t> g_cap_gen{0};

// 전역 강제 선택자 (main --sdr / cli_host SDR 전환에서 설정). 빈 문자열 = 자동 감지.
// "bladerf" / "rtlsdr" / "pluto" / "kraken" 중 하나.
std::string g_sdr_force;


// 상태표시 전용 저빈도 presence 체크 (/rx stop 대기 중 수초 간격 호출됨).
// scan_available_sdrs() 의 Pluto usb: 폴백은 미검출 시 libiio 가 stderr 에 에러를 찍어
// 반복 호출 시 로그 스팸이 된다 — 여기선 그 폴백을 빼고 조용한 scan-context 검사만 한다.
// (실제 /rx start 초기화는 이 함수를 안 쓰고 기존 initialize()/scan_available_sdrs() 그대로.)
bool scan_sdr_present_quiet(){
    struct bladerf_devinfo* blade_list = nullptr;
    int n_blade = bladerf_get_device_list(&blade_list);
    if(blade_list) bladerf_free_device_list(blade_list);
    if(n_blade > 0) return true;

    if(rtlsdr_get_device_count() > 0) return true;

    struct iio_scan_context* sc = iio_create_scan_context(nullptr, 0);
    bool found = false;
    if(sc){
        struct iio_context_info** info = nullptr;
        ssize_t n = iio_scan_context_get_info_list(sc, &info);
        for(ssize_t i = 0; i < n; i++){
            const char* desc = iio_context_info_get_description(info[i]);
            if(desc && (strstr(desc, "PlutoSDR") || strstr(desc, "ADALM"))){ found = true; break; }
        }
        if(info) iio_context_info_list_free(info);
        iio_scan_context_destroy(sc);
    }
    return found;
}

static bool detect_pluto(){
    struct iio_scan_context* sc = iio_create_scan_context(nullptr, 0);
    if(!sc) return false;
    struct iio_context_info** info = nullptr;
    ssize_t n = iio_scan_context_get_info_list(sc, &info);
    bool found = false;
    for(ssize_t i = 0; i < n; i++){
        const char* desc = iio_context_info_get_description(info[i]);
        if(desc && (strstr(desc, "PlutoSDR") || strstr(desc, "ADALM"))){
            found = true; break;
        }
    }
    if(info) iio_context_info_list_free(info);
    iio_scan_context_destroy(sc);
    // 스캔이 못 잡는 경우 대비: USB/네트워크 컨텍스트 시도
    if(!found){
        struct iio_context* c = iio_create_context_from_uri("usb:");
        if(c){ iio_context_destroy(c); found = true; }
    }
    return found;
}

// ── HW 자동 감지 후 초기화 ────────────────────────────────────────────────
// g_sdr_force가 설정되면 그 장치만 시도. 아니면 우선순위: BladeRF > Pluto > RTL-SDR
bool FFTViewer::initialize(float cf_mhz, float sr_msps){
    // KrakenSDR 은 자동 감지 대상이 아니다. 명시 지정일 때만, 그리고 다른
    // 프로브보다 먼저 처리한다 — 여기서 리턴해야 rtlsdr_get_device_count() 가
    // 동글 5개를 열거하지도, detect_pluto() 가 "usb:" 폴백을 돌지도 않는다.
    // (BEWE 가 heimdall 의 동글을 건드릴 여지를 구조적으로 없앤다.)
    if(g_sdr_force == "kraken"){
        bewe_log_push(0,"HW: KrakenSDR / heimdall DAQ (forced)\n");
        return initialize_kraken(cf_mhz);
    }

    // 강제 선택자 처리 — 지정된 백엔드만 프로브한다 (다른 장치를 건드리지도,
    // 감지 지연을 만들지도 않는다)
    if(g_sdr_force == "pluto"){
        if(!detect_pluto()){ fprintf(stderr,"SDR: Pluto 지정되었으나 감지 안 됨\n"); return false; }
        bewe_log_push(0,"HW: ADALM-Pluto (강제 선택)\n");
        return initialize_pluto(cf_mhz, sr_msps > 0 ? sr_msps : 3.2f);
    }
    if(g_sdr_force == "bladerf"){
        struct bladerf_devinfo* bl = nullptr;
        int nb = bladerf_get_device_list(&bl);
        if(bl) bladerf_free_device_list(bl);
        if(nb <= 0){ fprintf(stderr,"SDR: BladeRF 지정되었으나 감지 안 됨\n"); return false; }
        bewe_log_push(0,"HW: BladeRF (강제 선택)\n");
        return initialize_bladerf(cf_mhz, sr_msps > 0 ? sr_msps : 61.44f);
    }
    if(g_sdr_force == "rtlsdr"){
        if(rtlsdr_get_device_count() == 0){ fprintf(stderr,"SDR: RTL-SDR 지정되었으나 감지 안 됨\n"); return false; }
        bewe_log_push(0,"HW: RTL-SDR (강제 선택)\n");
        return initialize_rtlsdr(cf_mhz);
    }

    // ── 자동 감지 (강제 선택 없음) ──────────────────────────────────────
    // BladeRF 감지
    struct bladerf_devinfo* blade_list = nullptr;
    int n_blade = bladerf_get_device_list(&blade_list);
    bool has_blade = (n_blade > 0);
    if(blade_list) bladerf_free_device_list(blade_list);

    // RTL-SDR 감지
    uint32_t n_rtl = rtlsdr_get_device_count();
    bool has_rtl = (n_rtl > 0);

    // Pluto 감지
    bool has_pluto = detect_pluto();

    if(!has_blade && !has_rtl && !has_pluto){
        fprintf(stderr,"No SDR device found (BladeRF/RTL-SDR/Pluto)\n");
        return false;
    }

    // 우선순위: BladeRF > Pluto > RTL-SDR
    if(has_blade){
        bewe_log_push(0,"HW: BladeRF detected%s%s\n",
            has_pluto ? " (Pluto also present)" : "",
            has_rtl   ? " (RTL-SDR also present)" : "");
        return initialize_bladerf(cf_mhz, sr_msps > 0 ? sr_msps : 61.44f);
    }
    if(has_pluto){
        bewe_log_push(0,"HW: ADALM-Pluto detected%s\n",
            has_rtl ? " (RTL-SDR also present)" : "");
        return initialize_pluto(cf_mhz, sr_msps > 0 ? sr_msps : 3.2f);
    }
    bewe_log_push(0,"HW: RTL-SDR detected\n");
    return initialize_rtlsdr(cf_mhz);
}

// ── 게인 설정 (공통) ──────────────────────────────────────────────────────
void FFTViewer::set_gain(float db){
    if(db < hw.gain_min) db = hw.gain_min;
    if(db > hw.gain_max) db = hw.gain_max;

    if(hw.type == HWType::BLADERF){
        int gain_int = (int)(db + 0.5f);
        // FPGA 모드 전환 중엔 캡처 스레드가 핸들을 닫았다 다시 연다 (bladerf_io.cpp)
        std::lock_guard<std::mutex> lk(g_sdr_dev_mtx);
        if(dev_blade) bladerf_set_gain(dev_blade, BLADERF_CHANNEL_RX(0), gain_int);
    } else if(hw.type == HWType::RTLSDR){
        int snapped = HWConfig::rtl_snap_gain(db);
        std::lock_guard<std::mutex> lk(g_sdr_dev_mtx);
        if(dev_rtl) rtlsdr_set_tuner_gain(dev_rtl, snapped);
    } else if(hw.type == HWType::KRAKEN){
        // 게인 소유자는 heimdall DAQ 다 (5소자 동시). 파워스펙트럼 위 게인 위젯도
        // 이 공통 경로로 들어오므로 DF 쪽과 같은 몸을 쓴다 — RTL 이산 스텝으로
        // 스냅해 전 소자에 같은 값을 넣는다 (채널마다 다르면 위상 기준이 깨진다).
        char kerr[128] = {};
        if(!df_set_gain_index(HWConfig::rtl_gain_index((int)(db * 10.f + 0.5f)),
                              kerr, sizeof kerr))
            bewe_log_push(2, "[Kraken] gain set failed: %s\n", kerr);
    } else if(hw.type == HWType::PLUTO){
        std::lock_guard<std::mutex> lk(g_sdr_dev_mtx);
        auto* phy = (struct iio_device*)pluto_phy_dev;
        if(!phy) return;
        struct iio_channel* v0 = iio_device_find_channel(phy, "voltage0", false);
        if(!v0) return;
        iio_channel_attr_write(v0, "gain_control_mode", "manual");
        iio_channel_attr_write_longlong(v0, "hardwaregain", (long long)(db + 0.5f));
    }
}
