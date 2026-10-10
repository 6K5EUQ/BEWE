// ── DMR 음성 디코드: dsd-fme 자식 프로세스 (부모 DsdProc / 자식 dsd_child_main) ──
#include "config.hpp"
#include "dmr_dsd.hpp"
#include <cerrno>
#include <cmath>
#include <cstring>
#include <chrono>
#include <spawn.h>
#include <fcntl.h>
#include <unistd.h>
#include <signal.h>
#include <sys/socket.h>
#include <sys/syscall.h>
#include <sys/wait.h>

#ifdef BEWE_HOST_BUILD
#include "bewe_dsd.h"
#endif

extern char** environ;
extern void bewe_log_push(int col, const char* fmt, ...);

namespace dmr_mod {

static int64_t mono_ms(){
    return (int64_t)std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

#ifdef BEWE_HOST_BUILD
// ─────────────────────────── 자식 ───────────────────────────
static uint8_t g_ibuf[65536];
static size_t  g_ipos = 0, g_ilen = 0;

extern "C" int bewe_dsd_read_sample(short* out){
    if(g_ilen - g_ipos < 2){
        size_t rem = g_ilen - g_ipos;
        memmove(g_ibuf, g_ibuf + g_ipos, rem);
        g_ipos = 0; g_ilen = rem;
        while(g_ilen < 2){
            ssize_t r = read(0, g_ibuf + g_ilen, sizeof(g_ibuf) - g_ilen);
            if(r < 0 && errno == EINTR) continue;
            if(r <= 0) return 0;                       // 부모 종료 → 디코드 루프 끝
            g_ilen += (size_t)r;
        }
    }
    memcpy(out, g_ibuf + g_ipos, 2); g_ipos += 2;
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
    const uint8_t* p = (const uint8_t*)&r; size_t left = sizeof(r);
    while(left){
        ssize_t w = write(1, p, left);
        if(w < 0 && errno == EINTR) continue;
        if(w <= 0) _exit(0);                           // 부모 소켓 닫힘
        p += w; left -= (size_t)w;
    }
}

extern "C" void bewe_dsd_exit(void){ _exit(0); }     // BEWE 전역 소멸자 실행 안 함

int dsd_child_main(){
    // 부모에서 상속된 fd(소켓·SDR 등) 정리 — 0/1/2 만 남김
#ifdef SYS_close_range
    if(syscall(SYS_close_range, 3u, ~0u, 0u) != 0)
#endif
    { long mx = sysconf(_SC_OPEN_MAX); for(long fd = 3; fd < (mx > 0 ? mx : 1024); fd++) close((int)fd); }
    signal(SIGINT, SIG_IGN);                           // Ctrl+C 는 부모가 처리 후 소켓 닫음
    bewe_dsd_run();
    return 0;
}
#else
int dsd_child_main(){ return 1; }
#endif

// ─────────────────────────── 부모 ───────────────────────────
bool DsdProc::start(){
    stop();
    last_spawn_ms_ = mono_ms();
    int sv[2];
    if(socketpair(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0, sv) != 0){
        bewe_log_push(0, "DMR dsd: socketpair failed: %s\n", strerror(errno));
        return false;
    }

    posix_spawn_file_actions_t fa;
    posix_spawn_file_actions_init(&fa);
    posix_spawn_file_actions_adddup2(&fa, sv[1], 0);
    posix_spawn_file_actions_adddup2(&fa, sv[1], 1);
    posix_spawn_file_actions_addopen(&fa, 2, "/dev/null", O_WRONLY, 0);
    // 경로 대신 /proc/self/exe — 재빌드로 실행파일이 교체돼도(재시작 전) 현재 이미지로 기동
    char* argv[] = { (char*)"BEWE", (char*)"--dmr-dsd", nullptr };
    pid_t pid = -1;
    int rc = posix_spawn(&pid, "/proc/self/exe", &fa, nullptr, argv, environ);
    posix_spawn_file_actions_destroy(&fa);
    close(sv[1]);
    if(rc != 0){
        close(sv[0]);
        bewe_log_push(0, "DMR dsd: spawn failed: %s\n", strerror(rc));
        return false;
    }
    fcntl(sv[0], F_SETFL, fcntl(sv[0], F_GETFL) | O_NONBLOCK);
    pid_ = pid; fd_ = sv[0];
    tx_.clear(); rx_.clear(); ph_ = 0.0; prev_ = 0.f;
    return true;
}

void DsdProc::stop(){
    if(fd_ >= 0){ close(fd_); fd_ = -1; }             // 자식 stdin EOF → 스스로 종료
    if(pid_ > 0){
        for(int i = 0; i < 50; i++){                   // 최대 0.5 s 대기 후 강제 종료
            pid_t r = waitpid(pid_, nullptr, WNOHANG);
            if(r == pid_ || (r < 0 && errno == ECHILD)) { pid_ = -1; break; }
            usleep(10000);
        }
        if(pid_ > 0){ kill(pid_, SIGKILL); waitpid(pid_, nullptr, 0); pid_ = -1; }
    }
}

void DsdProc::push(float x){
    if(fd_ < 0) return;
    auto put = [&](float v){
        float s = v * (32767.f / 3.14159265f);
        int16_t q = (int16_t)(s > 32767.f ? 32767 : s < -32768.f ? -32768 : s);
        tx_.push_back((uint8_t)(q & 0xff)); tx_.push_back((uint8_t)((uint16_t)q >> 8));
    };
    if(step_ == 1.0){ put(x); return; }
    while(ph_ < 1.0){ put(prev_ + (x - prev_) * (float)ph_); ph_ += step_; }
    ph_ -= 1.0; prev_ = x;
}

void DsdProc::pump(const std::function<void(const DsdVoiceRec&)>& on_rec){
    bool dead = (fd_ < 0);
    if(!dead && !tx_.empty()){
        size_t off = 0;
        while(off < tx_.size()){
            ssize_t w = send(fd_, tx_.data() + off, tx_.size() - off, MSG_DONTWAIT | MSG_NOSIGNAL);
            if(w > 0){ off += (size_t)w; continue; }
            if(w < 0 && errno == EINTR) continue;
            if(w < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) break;
            dead = true; break;
        }
        tx_.erase(tx_.begin(), tx_.begin() + (long)off);
        const size_t CAP = 48000 * 2 * 4;              // 4 s 넘게 밀리면 오래된 것부터 버림
        if(tx_.size() > CAP){ size_t drop = (tx_.size() - CAP) & ~(size_t)1; tx_.erase(tx_.begin(), tx_.begin() + (long)drop); }
    }
    while(!dead){
        uint8_t b[8192];
        ssize_t r = recv(fd_, b, sizeof(b), MSG_DONTWAIT);
        if(r > 0){ rx_.insert(rx_.end(), b, b + r); continue; }
        if(r < 0 && errno == EINTR) continue;
        if(r < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) break;
        dead = true;
    }
    size_t off = 0;
    while(rx_.size() - off >= sizeof(DsdVoiceRec)){
        DsdVoiceRec rec; memcpy(&rec, rx_.data() + off, sizeof(rec)); off += sizeof(rec);
        on_rec(rec);
    }
    rx_.erase(rx_.begin(), rx_.begin() + (long)off);
    if(dead && mono_ms() - last_spawn_ms_ > 2000){      // 자식 사망 → 재기동 (2 s 간격 제한)
        bewe_log_push(0, "DMR dsd: decoder process restart\n");
        start();
    }
}

} // namespace dmr_mod
