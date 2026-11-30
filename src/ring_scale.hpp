#pragma once
#include "hw_config.hpp"
// IQ ring(int16 interleaved) 의 실제 풀스케일 = 녹음기·타임머신이 쓰는 정규화 기준.
// hw.iq_scale 은 FFT 경로가 읽는 원시 샘플 기준이라 ring 에 <<4 로 넣는 백엔드와 어긋난다:
//   RTL-SDR  ring = (raw-128)<<4  → ±2048   (iq_scale 127.5 — 16배 어긋남)
//   Pluto    ring = si<<4 (12bit) → ±32768  (iq_scale 2048  — 16배 어긋남)
//   BladeRF  SC16_Q11 ±2048 (SC8 ±128) / Kraken ±2048 → iq_scale 과 일치
// 복조·모듈·스퀠치는 hw.iq_scale 기준으로 보정돼 있으므로 건드리지 않는다 — 녹음 전용.
inline float ring_full_scale(const HWConfig& hw){
    switch(hw.type){
        case HWType::RTLSDR: return 2048.f;
        case HWType::PLUTO:  return 32768.f;
        default:             return hw.iq_scale;
    }
}
