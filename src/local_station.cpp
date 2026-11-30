#include "local_station.hpp"
#include <spawn.h>
#include <signal.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <chrono>
#include <thread>
#include <vector>

extern char** environ;

namespace LocalStation {

static int g_lock_fd = -1;

std::string dir(){
    const char* xdg = getenv("XDG_RUNTIME_DIR");
    if(xdg && xdg[0]) return std::string(xdg) + "/bewe-local";
    return "/tmp/bewe-local-" + std::to_string((unsigned)getuid());
}
std::string path(const char* name){ return dir() + "/" + name; }

static void remove_runtime_files(){
    unlink(path("info").c_str());
    unlink(path("info.tmp").c_str());
    unlink(path("cmd").c_str());
}

Info query(){
    Info out;
    int fd = open(path("lock").c_str(), O_RDONLY | O_CLOEXEC);
    if(fd < 0) return out;
    if(flock(fd, LOCK_SH | LOCK_NB) == 0){
        // 잠금을 쥔 프로세스가 없다 = 기지는 죽었다. 남은 파일은 다음 acquire() 가 치운다.
        flock(fd, LOCK_UN);
        close(fd);
        return out;
    }
    close(fd);
    out.running = true;
    FILE* f = fopen(path("info").c_str(), "r");
    if(!f) return out;      // 막 뜨는 중 — 아직 info 를 쓰기 전
    char line[256];
    while(fgets(line, sizeof(line), f)){
        line[strcspn(line, "\r\n")] = 0;
        char* eq = strchr(line, '=');
        if(!eq) continue;
        *eq = 0;
        const char* k = line; const char* v = eq + 1;
        if(!strcmp(k, "pid"))          out.pid     = (pid_t)atoi(v);
        else if(!strcmp(k, "port"))    out.port    = atoi(v);
        else if(!strcmp(k, "clients")) out.clients = atoi(v);
        else if(!strcmp(k, "cf_mhz"))  out.cf_mhz  = (float)atof(v);
        else if(!strcmp(k, "sr_msps")) out.sr_msps = (float)atof(v);
        else if(!strcmp(k, "sdr"))     out.sdr     = v;
    }
    fclose(f);
    return out;
}

bool acquire(){
    mkdir(dir().c_str(), 0700);
    int fd = open(path("lock").c_str(), O_RDWR | O_CREAT | O_CLOEXEC, 0600);
    if(fd < 0) return false;
    // query() 가 살아 있는지 보려고 잠깐 쥐는 공유 잠금과 겹칠 수 있다 — 잠시 다시 시도한다
    bool got = false;
    for(int i = 0; i < 20 && !got; i++){
        if(flock(fd, LOCK_EX | LOCK_NB) == 0) got = true;
        else std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    if(!got){ close(fd); return false; }
    g_lock_fd = fd;
    remove_runtime_files();     // 죽은 기지의 잔재
    Info i; i.pid = getpid(); i.sdr = "none";
    publish(i);
    return true;
}

void publish(const Info& i){
    std::string tmp = path("info.tmp");
    FILE* f = fopen(tmp.c_str(), "w");
    if(!f) return;
    fprintf(f, "pid=%d\nport=%d\nsdr=%s\ncf_mhz=%.6f\nsr_msps=%.6f\nclients=%d\n",
            (int)i.pid, i.port, i.sdr.c_str(), i.cf_mhz, i.sr_msps, i.clients);
    fclose(f);
    rename(tmp.c_str(), path("info").c_str());
}

bool redirect_stdin_to_fifo(){
    std::string p = path("cmd");
    unlink(p.c_str());
    if(mkfifo(p.c_str(), 0600) != 0) return false;
    // O_RDWR: 쓰는 쪽이 닫아도 EOF 가 되지 않는다 — 다음 명령을 계속 받는다
    int fd = open(p.c_str(), O_RDWR | O_CLOEXEC);
    if(fd < 0) return false;
    if(dup2(fd, STDIN_FILENO) < 0){ close(fd); return false; }
    close(fd);
    // 무버퍼: 두 줄이 한꺼번에 들어와도 poll()+fgets 가 둘째 줄을 stdio 버퍼에 묻어 두지 않는다
    setvbuf(stdin, nullptr, _IONBF, 0);
    return true;
}

void release(){
    if(g_lock_fd < 0) return;
    remove_runtime_files();
    flock(g_lock_fd, LOCK_UN);
    close(g_lock_fd);
    g_lock_fd = -1;
}

int stop(int timeout_ms){
    Info i = query();
    if(!i.running) return 0;
    if(i.pid > 0) kill(i.pid, SIGTERM);
    for(int waited = 0; waited < timeout_ms; waited += 100){
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        if(!query().running) return 0;
    }
    return 1;
}

int connect_loopback(int port){
    int fd = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
    if(fd < 0) return -1;
    sockaddr_in a{};
    a.sin_family      = AF_INET;
    a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    a.sin_port        = htons((uint16_t)port);
    if(::connect(fd, (sockaddr*)&a, sizeof(a)) != 0){ close(fd); return -1; }
    int nd = 1; setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &nd, sizeof(nd));
    timeval tv{3, 0};       // Central 경유 접속(join_room)과 같은 송신 타임아웃. 수신은 무제한
    setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
    return fd;
}

static std::string cli_binary(){
    const char* env = getenv("BEWE_CLI");
    if(env && env[0]) return access(env, X_OK) == 0 ? env : "";
    char buf[4096];
    ssize_t n = readlink("/proc/self/exe", buf, sizeof(buf) - 1);
    if(n <= 0) return "";
    buf[n] = 0;
    std::string exe(buf);
    size_t slash = exe.rfind('/');
    if(slash == std::string::npos) return "";
    std::string cand = exe.substr(0, slash) + "/../build-cli/BEWE";
    return access(cand.c_str(), X_OK) == 0 ? cand : "";
}

pid_t spawn(pid_t parent, std::string& err){
    std::string exe = cli_binary();
    if(exe.empty()){ err = "CLI build not found"; return -1; }

    std::string a_parent = "--local-parent=" + std::to_string((int)parent);
    std::vector<char*> argv;
    argv.push_back(const_cast<char*>(exe.c_str()));
    argv.push_back(const_cast<char*>("--local"));
    argv.push_back(const_cast<char*>(a_parent.c_str()));
    argv.push_back(nullptr);

    // 로그인 토큰은 넘기지 않는다 — LOCAL 기지는 로그인이 없다.
    std::vector<char*> envp;
    for(char** e = environ; *e; e++){
        if(strncmp(*e, "BEWE_AUTO_", 10) == 0) continue;
        envp.push_back(*e);
    }
    envp.push_back(nullptr);

    // 출력은 런타임 디렉터리의 log 파일로 가므로 터미널에는 내보내지 않는다.
    posix_spawn_file_actions_t fa;
    posix_spawn_file_actions_init(&fa);
    posix_spawn_file_actions_addopen(&fa, STDIN_FILENO,  "/dev/null", O_RDONLY, 0);
    posix_spawn_file_actions_addopen(&fa, STDOUT_FILENO, "/dev/null", O_WRONLY, 0);
    posix_spawn_file_actions_addopen(&fa, STDERR_FILENO, "/dev/null", O_WRONLY, 0);
    pid_t pid = -1;
    int rc = posix_spawn(&pid, exe.c_str(), &fa, nullptr, argv.data(), envp.data());
    posix_spawn_file_actions_destroy(&fa);
    if(rc != 0){ err = "LOCAL start failed"; return -1; }
    return pid;
}

} // namespace LocalStation
