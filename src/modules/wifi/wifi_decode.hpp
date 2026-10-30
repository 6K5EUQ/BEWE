#pragma once
// ── WiFi 채널 에너지/버스트 측정 (진단 레코드) ─────────────────────────────
// 입력 = DDC 후 채널 baseband 복소 샘플 (~20 MSPS). 출력 = snapshot().
// 비콘 디코드는 wifi_ofdm.hpp / wifi_dsss.hpp.
#include "wifi_meta.hpp"
#include <cmath>

namespace wifi_mod {

struct WifiDecoder {
    // 측정 상태
    float    peak  = 0.f;
    float    fast  = 0.f, slow = 1e-9f;
    bool     in_burst = false;
    int      bursts = 0;
    uint32_t out_sr = 0;

    void reset(uint32_t osr){
        peak=0; fast=0; slow=1e-9f; in_burst=false; bursts=0; out_sr=osr;
    }
    // 채널 baseband 복소 샘플 1개 (정규화됨, |x|~1 풀스케일)
    inline void feed(float i, float q){
        float p = i*i + q*q;
        if(p > peak) peak = p;
        // 빠른/느린 envelope → 버스트(에너지 상승) 카운트
        fast += 0.05f*(p - fast);
        slow += 0.0005f*(p - slow);
        bool hi = fast > slow*4.0f + 1e-9f;
        if(hi && !in_burst){ in_burst=true; bursts++; }
        else if(!hi && in_burst){ in_burst=false; }
    }
    // 진단 레코드 1개 스냅샷 + 누적 리셋 (호출자가 t_ms/freq/ch 채움)
    WifiRecord snapshot(){
        WifiRecord m{};
        m.peak_dbfs   = peak>0 ? 10.f*log10f(peak) : -120.f;
        m.burst_count = bursts;
        m.out_sr      = out_sr;
        peak=0; bursts=0;
        return m;
    }
};

} // namespace wifi_mod
