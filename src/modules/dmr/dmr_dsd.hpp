#pragma once
// ── DMR 음성: 벤더링된 dsd-fme(libs/dsdfme) 를 채널마다 디코더 스레드 1개로 구동 ──────
// dsd-fme 는 블로킹 루프라 워커와 분리된 스레드에서 돈다. 상태는 스레드별이라 채널끼리 독립.
//   워커 → 디코더: FM 판별기 출력 48 kHz s16 (원시, dsd 가 자체 RRC 적용)
//   디코더 → 워커: DsdVoiceRec (AMBE 1프레임 = 20 ms 합성 PCM)
#include <cstdint>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

namespace dmr_mod {

struct DsdVoiceRec {
    uint8_t slot;        // 0 = TS1(또는 심플렉스), 1 = TS2
    uint8_t errs2;       // AMBE FEC 오류수 (255 포화)
    uint8_t muted;       // 암호화 → dsd 가 묵음 처리한 프레임
    uint8_t rsv;
    int16_t pcm[160];    // 8 kHz
};

// 워커 ↔ 디코더 스레드 공유 큐
struct DsdShared {
    std::mutex m;
    std::condition_variable cv;
    std::vector<int16_t>     in;    // 디코더가 아직 안 가져간 입력
    std::vector<DsdVoiceRec> out;   // 워커가 아직 안 가져간 음성 프레임
    bool stop = false;              // 워커 → 디코더: 입력 끝
    bool done = false;              // 디코더 → 워커: 스레드 종료
};

class DsdProc {
public:
    ~DsdProc(){ stop(); }
    void configure(double in_sr){ step_ = in_sr/48000.0; }
    bool start();
    void stop();
    void push(float disc_rad);   // 판별기 출력(rad) 1샘플
    // 입력 넘기기 + 음성 프레임 전달. 디코더 스레드가 끝나 있으면 재기동.
    void pump(const std::function<void(const DsdVoiceRec&)>& on_rec);
private:
    std::shared_ptr<DsdShared> sh_;
    std::thread th_;
    double step_ = 1.0, ph_ = 0.0;      // in_sr → 48 kHz 선형보간
    float  prev_ = 0.f;
    std::vector<int16_t> tx_;
    std::vector<DsdVoiceRec> rx_;
    int64_t last_spawn_ms_ = 0;
};

} // namespace dmr_mod
