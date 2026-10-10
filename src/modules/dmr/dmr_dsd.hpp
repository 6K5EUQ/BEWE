#pragma once
// ── DMR 음성: 벤더링된 dsd-fme(libs/dsdfme) 를 자식 프로세스로 구동 ──────────────
// dsd-fme 는 전역 상태·exit()·블로킹 루프를 쓰므로 채널마다 `BEWE --dmr-dsd` 자식 1개.
//   부모 → 자식: FM 판별기 출력 48 kHz s16 (원시, dsd 가 자체 RRC 적용)
//   자식 → 부모: DsdVoiceRec (AMBE 1프레임 = 20 ms 합성 PCM)
#include <cstdint>
#include <vector>
#include <functional>
#include <sys/types.h>

namespace dmr_mod {

struct DsdVoiceRec {
    uint8_t slot;        // 0 = TS1(또는 심플렉스), 1 = TS2
    uint8_t errs2;       // AMBE FEC 오류수 (255 포화)
    uint8_t muted;       // 암호화 → dsd 가 묵음 처리한 프레임
    uint8_t rsv;
    int16_t pcm[160];    // 8 kHz
};
static_assert(sizeof(DsdVoiceRec) == 324, "DsdVoiceRec wire size");

// 자식 진입점 (main.cpp 의 --dmr-dsd). stdin/stdout = 부모 소켓. 반환 = 종료코드.
int dsd_child_main();

class DsdProc {
public:
    ~DsdProc(){ stop(); }
    void configure(double in_sr){ step_ = in_sr/48000.0; }
    bool start();
    void stop();
    void push(float disc_rad);   // 판별기 출력(rad) 1샘플
    // 송신 큐 비우기 + 수신 레코드 전달. 자식이 죽었으면 재기동.
    void pump(const std::function<void(const DsdVoiceRec&)>& on_rec);
private:
    pid_t pid_ = -1;
    int   fd_  = -1;
    double step_ = 1.0, ph_ = 0.0;      // in_sr → 48 kHz 선형보간
    float  prev_ = 0.f;
    std::vector<uint8_t> tx_, rx_;
    int64_t last_spawn_ms_ = 0;
};

} // namespace dmr_mod
