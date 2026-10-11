// ── DMR 음성 디코드: dsd-fme 디코더 스레드 (워커 쪽 DsdProc / 스레드 쪽 bewe_dsd_* 훅) ──
#include "config.hpp"
#include "dmr_dsd.hpp"
#include <chrono>
#include <pthread.h>

#ifdef BEWE_HOST_BUILD
#include "bewe_dsd.h"
#endif

extern void bewe_log_push(int col, const char* fmt, ...);

namespace dmr_mod {

static int64_t mono_ms(){
    return (int64_t)std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

static const size_t IN_CAP = 48000 * 4;   // 4 s 넘게 밀리면 오래된 입력부터 버림

#ifdef BEWE_HOST_BUILD
// ─────────────────────────── 디코더 스레드 ───────────────────────────
static thread_local DsdShared*           tl_sh  = nullptr;
static thread_local std::vector<int16_t> tl_buf;
static thread_local size_t               tl_pos = 0;

extern "C" int bewe_dsd_read_sample(short* out){
    if(tl_pos >= tl_buf.size()){
        tl_buf.clear(); tl_pos = 0;
        std::unique_lock<std::mutex> lk(tl_sh->m);
        tl_sh->cv.wait(lk, []{ return tl_sh->stop || !tl_sh->in.empty(); });
        if(tl_sh->stop) return 0;                     // 입력 끝 → dsd 종료 경로
        tl_buf.swap(tl_sh->in);
    }
    *out = tl_buf[tl_pos++];
    return 1;
}

extern "C" void bewe_dsd_voice(int slot, const float* pcm, int errs2, int muted){
    DsdVoiceRec r{};
    r.slot = (uint8_t)(slot & 1);
    r.errs2 = (uint8_t)(errs2 < 0 ? 0 : errs2 > 255 ? 255 : errs2);
    r.muted = muted ? 1 : 0;
    for(int i = 0; i < 160; i++){
        float v = pcm[i];
        r.pcm[i] = (int16_t)(v > 32767.f ? 32767 : v < -32768.f ? -32768 : v);
    }
    std::lock_guard<std::mutex> lk(tl_sh->m);
    tl_sh->out.push_back(r);
}

static void decoder_main(std::shared_ptr<DsdShared> sh){
    pthread_setname_np(pthread_self(), "dmr-dsd");
    tl_sh = sh.get(); tl_buf.clear(); tl_pos = 0;
    bewe_dsd_run();
    std::lock_guard<std::mutex> lk(sh->m);
    sh->done = true;
}
#endif

// ─────────────────────────── 워커 쪽 ───────────────────────────
bool DsdProc::start(){
    stop();
    last_spawn_ms_ = mono_ms();
    tx_.clear(); rx_.clear(); ph_ = 0.0; prev_ = 0.f;
#ifdef BEWE_HOST_BUILD
    sh_ = std::make_shared<DsdShared>();
    th_ = std::thread(decoder_main, sh_);
    return true;
#else
    return false;
#endif
}

void DsdProc::stop(){
    if(sh_){
        { std::lock_guard<std::mutex> lk(sh_->m); sh_->stop = true; sh_->in.clear(); }
        sh_->cv.notify_all();
    }
    if(th_.joinable()) th_.join();
    sh_.reset();
}

void DsdProc::push(float x){
    if(!sh_) return;
    auto put = [&](float v){
        float s = v * (32767.f / 3.14159265f);
        tx_.push_back((int16_t)(s > 32767.f ? 32767 : s < -32768.f ? -32768 : s));
    };
    if(step_ == 1.0){ put(x); return; }
    while(ph_ < 1.0){ put(prev_ + (x - prev_) * (float)ph_); ph_ += step_; }
    ph_ -= 1.0; prev_ = x;
}

void DsdProc::pump(const std::function<void(const DsdVoiceRec&)>& on_rec){
    if(!sh_) return;
    bool done;
    {
        std::lock_guard<std::mutex> lk(sh_->m);
        if(!tx_.empty()){
            sh_->in.insert(sh_->in.end(), tx_.begin(), tx_.end());
            if(sh_->in.size() > IN_CAP) sh_->in.erase(sh_->in.begin(), sh_->in.end() - (long)IN_CAP);
        }
        rx_.swap(sh_->out);
        done = sh_->done;
    }
    if(!tx_.empty()){ tx_.clear(); sh_->cv.notify_one(); }
    for(const DsdVoiceRec& r : rx_) on_rec(r);
    rx_.clear();
    if(done && mono_ms() - last_spawn_ms_ > 2000){       // 디코더 스레드 종료 → 재기동 (2 s 간격 제한)
        bewe_log_push(0, "DMR dsd: decoder thread restart\n");
        start();
    }
}

} // namespace dmr_mod
