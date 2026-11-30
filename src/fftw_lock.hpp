#pragma once
// FFTW 플래너(plan 생성·파괴)는 스레드 안전하지 않다 — execute 만 안전.
// 프로세스 전체가 이 뮤텍스 하나로 plan 생성/파괴를 직렬화한다
// (bewe_fft_plan, symrate, SA/EID/DF/위성/모듈 디코더 공통).
// inline 함수의 static 지역변수라 모든 TU 가 같은 인스턴스를 쓴다.
#include <fftw3.h>
#include <mutex>

inline std::mutex& bewe_fftw_mutex(){ static std::mutex m; return m; }

// plan 생성식을 잠근 채 평가: p = bewe_fftw_locked([&]{ return fftwf_plan_dft_1d(...); });
template<class F> inline auto bewe_fftw_locked(F&& f){
    std::lock_guard<std::mutex> lk(bewe_fftw_mutex());
    return f();
}
inline void bewe_fftw_destroy(fftwf_plan p){
    if(!p) return;
    std::lock_guard<std::mutex> lk(bewe_fftw_mutex());
    fftwf_destroy_plan(p);
}
