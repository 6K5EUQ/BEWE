#pragma once
#include <string>
#include <sys/types.h>

// LOCAL 기지 — 이 PC 의 SDR 을 이 PC 에서만 쓰는 기지. Central 에 등록되지 않는다.
// 실행 주체는 CLI 빌드 (`BEWE --local`) 하나뿐이고, GUI 는 그것을 띄우고 루프백으로 붙는다.
//
// 런타임 디렉터리 (dir()): $XDG_RUNTIME_DIR/bewe-local, 없으면 /tmp/bewe-local-<uid>
//   lock  기지 프로세스가 flock 을 쥐고 있다 (살아 있는지의 유일한 판정 기준)
//   info  key=value 줄 (pid, port, sdr, cf_mhz, sr_msps, clients). port 는 서버가 뜬 뒤에 채워진다
//   cmd   명령 FIFO — 한 줄 쓰면 기지가 즉시 실행 (stdin 대신)
//   log   기지 로그 (기동할 때마다 새로 쓴다. 종료 후에도 남는다)
namespace LocalStation {

struct Info {
    bool        running = false;
    pid_t       pid     = 0;
    int         port    = 0;      // 127.0.0.1 포트 (0 = 아직 서버 기동 전)
    int         clients = 0;
    float       cf_mhz  = 0.f;
    float       sr_msps = 0.f;
    std::string sdr;              // "RTL-SDR" / "BladeRF" / ... / "none"
};

std::string dir();
std::string path(const char* name);

// 살아 있는 기지를 찾는다. 죽은 기지가 남긴 파일은 여기서 치운다.
Info query();

// ── 기지(CLI) 쪽 ──────────────────────────────────────────────────────────
bool acquire();                 // 잠금 획득. 이미 다른 기지가 떠 있으면 false
void publish(const Info& i);    // info 를 원자적으로 갱신
bool redirect_stdin_to_fifo();  // cmd FIFO 를 만들어 stdin 으로 바꿔 끼운다
void release();                 // info / cmd 제거 + 잠금 해제

// ── 제어 쪽 (CLI --local-stop, GUI) ───────────────────────────────────────
// SIGTERM 후 내려갈 때까지 기다린다. 0 = 멈춤(또는 원래 없음), 1 = 시간 초과
int   stop(int timeout_ms);
// 127.0.0.1:port 로 TCP 접속한 fd (NetClient::connect_fd 에 넘긴다). 실패 -1.
int   connect_loopback(int port);
// CLI 바이너리를 --local 로 띄운다 (parent 가 죽으면 같이 내려간다).
// 실패하면 -1 이고 err 에 짧은 사유.
pid_t spawn(pid_t parent, std::string& err);

} // namespace LocalStation
