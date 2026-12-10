#include "central_server.hpp"
#include "../src/net_protocol.hpp"
#include "../src/json_scan.hpp"
#include "../src/sigmf.hpp"
#include "../src/modules/ais/ais_meta.hpp"   // AisWireMsg — AIS 구독 요약/단일선박 이력 빌더용
#include "info_parse.hpp"
#include "cold_store.hpp"
#include <cstdio>
#include <cstring>
#include <cerrno>
#include <cstdlib>
#include <algorithm>
#include <zlib.h>
#include <zstd.h>        // CHANNEL_SYNC zstd 해제/압축 (v13)
#include <sys/socket.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <arpa/inet.h>
#include <ifaddrs.h>
#include <unistd.h>
#include <sys/stat.h>
#include <sys/statvfs.h>
#include <dirent.h>

// HB 간격 1s. 예전엔 3s 였으나 그 여유(2s)로는 Pi5+SD 환경을 못 버텼다:
// 정각 HIST finalize 마다 도는 zstd 압축(기지당 540MB 읽기+290MB 쓰기, 실측 15~20s)이
// SD 를 포화시켜 아카이브 write 가 막히고, recv 루프가 수초 멎으면서 멀쩡한 HOST 가
// age=4s 로 끊겼다. HOST 는 재연결하며 request_rotate() 를 쳐서(cli_host.cpp) 정각에
// 연 HIST 를 수십 초 만에 닫고, 그 조각이 short-stub 으로 삭제돼 세그먼트가 1~2분
// 늦게 시작했다 (0702-0800, 1401-1500 …). 워치독은 HOST 사망 감지용이지 I/O 지연
// 감지용이 아니므로, 압축 창(2기지 30~40s)을 넉넉히 덮는 값으로 올린다.
static constexpr int HOST_TIMEOUT_SEC  = 20;  // HB 1s 가정 — 20s 미수신 시 dead 처리
static constexpr int HANDSHAKE_TIMEOUT = 10;
static constexpr size_t PIPE_BUF_SZ    = 65536;

// CHANNEL_SYNC raw body 크기 (BEWE 헤더 제외). 이 크기면 raw, 아니면 zstd 압축본 (v13).
static constexpr size_t CH_SYNC_RAW_BODY = (size_t)CH_SYNC_ENTRY_SIZE * MAX_CHANNELS_RELAY;
static bool chsync_zstd_enabled(){ const char* e=getenv("BEWE_CHSYNC_ZSTD"); return !(e && e[0]=='0'); }

// enqueue_host_send: header (central_server.hpp)에 inline 정의 — 다른 TU(central_mission_archive.cpp)도 사용.

// HOST send 큐를 flush (host_mux_loop에서 호출)
// blocking send: CONN_OPEN/CLOSE 같은 제어 패킷은 절대 드롭하면 안 됨
static void flush_host_send_queue(std::shared_ptr<HostRoom>& room){
    {   // idle 빠른 경로: 큐 비어 있으면 deque 생성/파괴 없이 종료
        std::lock_guard<std::mutex> lk(room->host_send_mtx);
        if(room->host_send_queue.empty()) return;
    }
    std::deque<std::vector<uint8_t>> batch;
    {
        std::lock_guard<std::mutex> lk(room->host_send_mtx);
        batch.swap(room->host_send_queue);
    }
    for(auto& pkt : batch){
        if(room->fd < 0 || !room->alive.load()) break;
        size_t sent = 0;
        while(sent < pkt.size()){
            ssize_t r = ::send(room->fd, pkt.data()+sent, pkt.size()-sent, MSG_NOSIGNAL);
            if(r > 0){ sent += r; continue; }
            if(r < 0 && errno == EINTR) continue;
            // 에러 (EPIPE, ETIMEDOUT 등) → 룸 종료
            printf("[Central] flush_host_send: send error errno=%d(%s) room='%s'\n",
                   errno, strerror(errno), room->station_id.c_str());
            room->alive.store(false);
            break;
        }
        if(!room->alive.load()) break;
    }
}

// ── DB subdir 분류 + 자동 rename 헬퍼 ──────────────────────────────────
//   .bewehist 끝남     → "hist"
//   이름에 _DE_ 포함   → "audio"
//   그 외              → "iq"
static const char* db_subdir_for(const char* fn){
    if(!fn || !fn[0]) return "iq";
    size_t n = strlen(fn);
    if(n >= 9 && strcmp(fn + n - 9, ".bewehist") == 0) return "hist";
    if(strstr(fn, "_DE_")) return "audio";
    // 궤도원소 스냅샷 (leo_YYYYMMDD.txt) — HIST 도플러 매칭이 녹화 시점 원소를
    // 요구하는데, 그걸 기지마다 받으면 space-track 요청 제한(계정당)을 서로 잡아먹는다.
    // Central 이 하루 한 번 모아 두고 기존 DB_DOWNLOAD_REQ 경로로 그대로 서빙한다
    // (와이어 프로토콜 무변경).
    // 궤도원소 스냅샷 두 계열:
    //   leo_YYYYMMDD.txt = LEO 페이로드, Starlink 제외 (도플러 매칭 기본)
    //   all_YYYYMMDD.txt = 전 페이로드 + Starlink       (지구본, Starlink 포함 매칭)
    if((strncmp(fn, "leo_", 4) == 0 || strncmp(fn, "all_", 4) == 0)
       && n > 4 && strcmp(fn + n - 4, ".txt") == 0) return "tle";
    // 위성 대표 프레임 (SATFRAME_<norad>.txt) — 기지들이 패스마다 같은 이름으로 덮어쓰고
    // 다음 패스 기지가 받아 비교한다 (와이어 무변경, 기존 DB_SAVE/DB_DOWNLOAD 재사용).
    if(strncmp(fn, "SATFRAME_", 9) == 0) return "satframe";
    return "iq";
}

static void emitter_to_wire(const BeweCentral::Emitter& e, PktEmitterEntry& out);   // 아래 정의

static std::string db_base_dir(){
    const char* home = getenv("HOME");
    return home ? std::string(home) + "/BEWE/DataBase"
                : std::string("/tmp/BEWE/DataBase");
}

// 와이어에서 온 DB 파일명 검증 — 경로 컴포넌트 하나로만 쓰이도록 강제.
// central_mission_archive.cpp 의 path_component_safe() 와 동일 규칙이지만 그쪽은
// anonymous namespace 라 여기서 못 쓴다. DB_* 계열은 미션 계열과 달리 sanitize 가
// 통째로 빠져 있어서 '../../.ssh/id_ed25519' 같은 값이 db_base 에 그대로 붙었다.
static bool db_filename_safe(const char* s){
    if(!s || !s[0]) return false;
    size_t n = strnlen(s, 128);
    if(n == 0 || n >= 128) return false;
    if(strcmp(s, ".") == 0 || strcmp(s, "..") == 0) return false;
    for(size_t i = 0; i < n; i++){
        unsigned char c = (unsigned char)s[i];
        if(c == '/' || c == '\\' || c == 0) return false;
        if(c < 0x20) return false;          // 제어문자 금지
    }
    return true;
}

// mkdirs DataBase/{iq,audio,hist}/ if absent
static void db_ensure_dirs(){
    std::string base = db_base_dir();
    mkdir(base.c_str(), 0755);
    mkdir((base + "/iq").c_str(), 0755);
    mkdir((base + "/audio").c_str(), 0755);
    mkdir((base + "/hist").c_str(), 0755);
    mkdir((base + "/satframe").c_str(), 0755);
}

// 충돌 시 _2, _3 … 자동 부여. 반환: 실제 사용한 basename (입력과 다르면 rename 됨).
// dst_path_out: 최종 절대 경로.
static std::string db_unique_name(const std::string& base, const char* subdir,
                                  const char* filename, std::string& dst_path_out){
    std::string dir = base + "/" + subdir;
    std::string name(filename);
    auto dot = name.rfind('.');
    std::string stem = (dot == std::string::npos) ? name : name.substr(0, dot);
    std::string ext  = (dot == std::string::npos) ? std::string() : name.substr(dot);
    std::string cand = name;
    for(int i = 2; i <= 1000; i++){
        std::string p = dir + "/" + cand;
        if(!cold::exists(p)){          // 압축 보관본(.zst)도 같은 이름으로 친다
            dst_path_out = p;
            return cand;
        }
        char buf[160];
        snprintf(buf, sizeof(buf), "%s_%d%s", stem.c_str(), i, ext.c_str());
        cand = buf;
    }
    // 너무 많아도 그냥 마지막 후보 반환
    dst_path_out = dir + "/" + cand;
    return cand;
}

static const char* mux_type_name(uint8_t t){
    switch(t){
        case 0x00: return "HB";
        case (uint8_t)CentralMuxType::DATA:       return "DATA";
        case (uint8_t)CentralMuxType::CONN_OPEN:  return "CONN_OPEN";
        case (uint8_t)CentralMuxType::CONN_CLOSE: return "CONN_CLOSE";
        case (uint8_t)CentralMuxType::NET_RESET:  return "NET_RESET";
        default: return "UNKNOWN_MUX";
    }
}

int CentralServer::make_listen_sock(int port){
    int fd = socket(AF_INET, SOCK_STREAM, 0);
    if(fd < 0){ perror("socket"); return -1; }
    int opt = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
    sockaddr_in addr{};
    addr.sin_family      = AF_INET;
    addr.sin_addr.s_addr = INADDR_ANY;
    addr.sin_port        = htons((uint16_t)port);
    if(bind(fd, (sockaddr*)&addr, sizeof(addr)) < 0){ perror("bind"); close(fd); return -1; }
    if(listen(fd, 64) < 0){ perror("listen"); close(fd); return -1; }
    printf("[Central] listening on port %d\n", port);
    return fd;
}

bool CentralServer::start(int port){
    // 스케줄 영속화 파일 경로 결정 및 로드
    {
        const char* home = getenv("HOME");
        std::string base = home ? std::string(home)+"/BEWE/DataBase" : "/tmp/BEWE/DataBase";
        mkdir(base.c_str(), 0755);
        db_ensure_dirs();
        schedules_json_path_ = base + "/schedules.json";
        load_schedules_from_json();

        // Mission 영속화
        missions_json_path_ = base + "/missions.json";
        load_missions_from_json();

        // Emitter DB: load existing _emitters/_sightings.
        emitter_db_.load(base);
        printf("[Central] EmitterDb: %zu emitters, %zu sightings loaded\n",
               emitter_db_.emitter_count(), emitter_db_.sighting_count());
    }
    listen_fd_ = make_listen_sock(port);
    if(listen_fd_ < 0) return false;
    running_.store(true);
    accept_thr_   = std::thread(&CentralServer::accept_loop,  this);
    watchdog_thr_ = std::thread(&CentralServer::watchdog_loop, this);
    return true;
}

void CentralServer::stop(){
    running_.store(false);
    if(listen_fd_ >= 0){ shutdown(listen_fd_, SHUT_RDWR); close(listen_fd_); listen_fd_=-1; }
    if(accept_thr_.joinable())   accept_thr_.join();
    if(watchdog_thr_.joinable()) watchdog_thr_.join();
    std::lock_guard<std::mutex> lk(rooms_mtx_);
    for(auto& r : rooms_){
        r->alive.store(false);
        r->close_fd();
        std::lock_guard<std::mutex> jlk(r->joins_mtx);
        for(auto& j : r->joins){
            j->alive.store(false);
            j->close_fd();
            j->stop_send_worker();
        }
    }
    rooms_.clear();
}

void CentralServer::accept_loop(){
    bool fd_warned = false;   // EMFILE/ENFILE 로그는 한 사건에 1회
    while(running_.load()){
        sockaddr_in caddr{}; socklen_t clen = sizeof(caddr);
        int cfd = accept(listen_fd_, (sockaddr*)&caddr, &clen);
        if(cfd < 0){
            // 일시 오류로 accept 스레드가 끝나면 Central 이 영구히 접속을 못 받는다.
            // 종료 중(stop() 이 listen fd 를 닫음)일 때만 빠진다.
            const int e = errno;
            if(!running_.load()) break;
            if(e == EINTR || e == ECONNABORTED || e == EPROTO) continue;
            if(e == EMFILE || e == ENFILE || e == ENOBUFS || e == ENOMEM){
                if(!fd_warned){ printf("[Central] accept: %s — retrying every 1s\n", strerror(e)); fd_warned = true; }
                std::this_thread::sleep_for(std::chrono::seconds(1));
                continue;
            }
            printf("[Central] accept: errno=%d(%s)\n", e, strerror(e));
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            continue;
        }
        fd_warned = false;

        char ip_str[INET_ADDRSTRLEN] = {};
        inet_ntop(AF_INET, &caddr.sin_addr, ip_str, sizeof(ip_str));

        int ka = 1; setsockopt(cfd, SOL_SOCKET, SO_KEEPALIVE, &ka, sizeof(ka));
        int bufsize = 4 * 1024 * 1024;  // 4MB (HOST FFT 스트림 버스트 흡수)
        setsockopt(cfd, SOL_SOCKET, SO_SNDBUF, &bufsize, sizeof(bufsize));
        setsockopt(cfd, SOL_SOCKET, SO_RCVBUF, &bufsize, sizeof(bufsize));
        int nd = 1; setsockopt(cfd, IPPROTO_TCP, TCP_NODELAY, &nd, sizeof(nd));
        // 무음 경로 단절(Wi-Fi/LTE 끊김, RST 없음) 감지: 기본값이면 send 가 ~15분 막히고
        // 그동안 그 JOIN 큐가 Central 메모리에 쌓인다. 미확인 데이터 30초 / 유휴 프로브 10+5x3초.
        {
            int ut = 30000;
            setsockopt(cfd, IPPROTO_TCP, TCP_USER_TIMEOUT, &ut, sizeof(ut));
            int kidle = 10, kintvl = 5, kcnt = 3;
            setsockopt(cfd, IPPROTO_TCP, TCP_KEEPIDLE,  &kidle,  sizeof(kidle));
            setsockopt(cfd, IPPROTO_TCP, TCP_KEEPINTVL, &kintvl, sizeof(kintvl));
            setsockopt(cfd, IPPROTO_TCP, TCP_KEEPCNT,   &kcnt,   sizeof(kcnt));
        }
        std::thread([this, cfd](){ handshake(cfd); }).detach();
    }
}

// ── 핸드셰이크 ────────────────────────────────────────────────────────────
void CentralServer::handshake(int fd){
    timeval tv{HANDSHAKE_TIMEOUT, 0};
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

    CentralPktHdr hdr{};
    std::vector<uint8_t> payload;
    if(!central_recv_pkt(fd, hdr, payload, 65536)){
        printf("[Central] handshake: recv failed fd=%d errno=%d(%s)\n", fd, errno, strerror(errno));
        close(fd); return;
    }

    // recv/send 타임아웃 모두 해제 (host_mux_loop / send_worker에서 블로킹 운용)
    timeval tv0{0,0};
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv0, sizeof(tv0));
    setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv0, sizeof(tv0));

    auto type = static_cast<CentralPktType>(hdr.type);

    if(type == CentralPktType::HOST_OPEN){
        if(payload.size() < sizeof(CentralHostOpen)){ close(fd); return; }
        auto* op = reinterpret_cast<const CentralHostOpen*>(payload.data());

        auto room = std::make_shared<HostRoom>();
        room->fd      = fd;
        room->last_hb = std::chrono::steady_clock::now();
        room->station_id = std::string(op->station_id,
                               strnlen(op->station_id, sizeof(op->station_id)));
        strncpy(room->info.station_id,   op->station_id,   sizeof(room->info.station_id)-1);
        strncpy(room->info.station_name, op->station_name, sizeof(room->info.station_name)-1);
        room->info.lat        = op->lat;
        room->info.lon        = op->lon;
        room->info.host_tier  = op->host_tier;
        room->info.user_count = 0;
        // 중앙 서버: HOST 정보 저장
        strncpy(room->host_name, op->station_name, 31);
        room->host_tier = op->host_tier;

        {
            // 같은 station_id 의 기존 룸은 축출한다 (HOST 재기동 시 정상 경로).
            // 예전엔 rooms_ 에서 빼기만 하고 소켓·JOIN 을 안 닫아서:
            //  · 축출된 룸의 host_mux_loop 가 계속 돌고 watchdog(rooms_ 순회)에도 안 걸림
            //  · 그 룸에 붙어 있던 JOIN 들은 fd 가 열린 채 남아 recv 가 타임아웃만 반환
            //    → JOIN 쪽 connected_ 가 true 로 유지되어 자동 재접속이 안 걸리고
            //      마지막 화면 그대로 멈춘 "좀비 창" 이 됐다.
            // 축출 대상을 먼저 모아 두고, 락을 놓은 뒤 정리한다(락 안에서 close 금지).
            std::vector<std::shared_ptr<HostRoom>> evicted;
            {
                std::lock_guard<std::mutex> lk(rooms_mtx_);
                for(auto& r : rooms_)
                    if(r->station_id == room->station_id) evicted.push_back(r);
                rooms_.erase(std::remove_if(rooms_.begin(), rooms_.end(),
                    [&](const std::shared_ptr<HostRoom>& r){
                        return r->station_id == room->station_id;
                    }), rooms_.end());
                rooms_.push_back(room);
            }
            for(auto& old : evicted){
                printf("[Central] evicting stale room '%s' (fd=%d, joins=%zu)\n",
                       old->station_id.c_str(), old->fd.load(), old->joins.size());
                old->alive.store(false);
                // 깨우기만 — fd close 는 각 소유 스레드(host_mux_loop / join_loop 종료부)가 한 번만.
                old->shutdown_fd();
                std::lock_guard<std::mutex> jlk(old->joins_mtx);
                for(auto& je : old->joins){
                    je->alive.store(false);
                    je->shutdown_fd();
                    je->stop_send_worker();
                }
                old->joins.clear();
            }
        }
        printf("[Central] HOST room '%s' (%s) opened  fd=%d\n",
               room->station_id.c_str(), room->info.station_name, fd);

        // 저장된 예약 리스트가 있으면 HOST에 복원 전송
        {
            std::vector<uint8_t> saved;
            {
                std::lock_guard<std::mutex> jlk(sched_json_mtx_);
                auto it = sched_by_station_.find(room->station_id);
                if(it != sched_by_station_.end()) saved = it->second;
            }
            if(!saved.empty()){
                {
                    std::lock_guard<std::mutex> clk(room->cache_mtx);
                    room->cached_sched_sync = saved;
                }
                enqueue_host_send(room, 0xFFFF, CentralMuxType::DATA,
                                  saved.data(), (uint32_t)saved.size());
                printf("[Central] replayed SCHED_SYNC to HOST '%s' (%zu bytes)\n",
                       room->station_id.c_str(), saved.size());
            }
        }
        // 저장된 미션 스냅샷도 HOST에 복원 전송 (lifecycle replay 트리거)
        {
            std::vector<uint8_t> saved_m;
            {
                std::lock_guard<std::mutex> jlk(missions_json_mtx_);
                auto it = missions_by_station_.find(room->station_id);
                if(it != missions_by_station_.end()) saved_m = it->second;
            }
            if(!saved_m.empty()){
                {
                    std::lock_guard<std::mutex> clk(room->cache_mtx);
                    room->cached_mission_sync = saved_m;
                }
                enqueue_host_send(room, 0xFFFF, CentralMuxType::DATA,
                                  saved_m.data(), (uint32_t)saved_m.size());
                printf("[Central] replayed MISSION_SYNC to HOST '%s' (%zu bytes)\n",
                       room->station_id.c_str(), saved_m.size());
            }
        }
        // HOST 연결 직후 첫 OP_LIST(HOST만) 전송 → HOST UI 초기화
        build_and_broadcast_op_list(room);

        host_mux_loop(room);

    } else if(type == CentralPktType::JOIN_ROOM){
        if(payload.size() < sizeof(CentralJoinRoom)){ close(fd); return; }
        auto* jr = reinterpret_cast<const CentralJoinRoom*>(payload.data());
        std::string sid(jr->station_id, strnlen(jr->station_id, sizeof(jr->station_id)));

        auto room = find_room(sid);
        if(!room){
            CentralError err{}; strncpy(err.msg, "Room not found", 63);
            central_send_pkt(fd, CentralPktType::ERROR, &err, sizeof(err));
            printf("[Central] JOIN rejected: room '%s' not found\n", sid.c_str());
            close(fd); return;
        }

        auto je = std::make_shared<JoinEntry>();
        je->fd = fd;
        // SO_SNDTIMEO 제거: 타임아웃 시 EAGAIN→alive=false로 오연결 끊김 발생
        // send_worker는 per-JOIN 전용 스레드이므로 블로킹이 길어져도 다른 JOIN에 무관
        // TCP 스택이 실제 연결 끊김 시 EPIPE/ECONNRESET으로 정상 감지
        je->start_send_worker();
        {
            std::lock_guard<std::mutex> lk(room->joins_mtx);
            je->conn_id = room->next_conn_id++;
            if(room->next_conn_id == 0xFFFF) room->next_conn_id = 1;
            room->joins.push_back(je);
            room->info.user_count = (uint8_t)room->joins.size();
        }

        // HOST에게 CONN_OPEN 알림 (큐 경유 → host_mux_loop이 flush)
        enqueue_host_send(room, je->conn_id, CentralMuxType::CONN_OPEN, nullptr, 0);

        printf("[Central] JOIN conn_id=%u entered room '%s' (%zu users) fd=%d\n",
               je->conn_id, sid.c_str(), room->joins.size(), fd);

        // 캐시 전송은 AUTH_ACK 통과 후 (dispatch_to_joins에서 처리)
        // JOIN이 AUTH_ACK를 동기 대기하므로 그 전에 다른 패킷을 보내면 안 됨

        join_loop(je, room);

    } else if(type == CentralPktType::LIST_REQ){
        list_poller_loop(fd);  // 첫 응답 후 fd 안 닫고 추가 LIST_REQ 대기 (close는 loop 안에서)
    } else if(type == CentralPktType::LIST_REQ_V2){
        // status-page v2 — single-shot extended LIST then close.
        handle_list_req_v2(fd);
        close(fd);
    } else if(type == CentralPktType::STATION_DETAIL_REQ){
        if(payload.size() >= sizeof(CentralStationDetailReq)){
            auto* dr = reinterpret_cast<const CentralStationDetailReq*>(payload.data());
            handle_station_detail_req(fd, *dr);
        }
        close(fd);
    } else {
        printf("[Central] handshake: unknown type=0x%02x fd=%d\n", hdr.type, fd);
        close(fd);
    }
}

// ── HOST mux 수신 루프: HOST→relay→JOIN ───────────────────────────────────
void CentralServer::host_mux_loop(std::shared_ptr<HostRoom> room){
    std::vector<uint8_t> buf(PIPE_BUF_SZ);
    uint64_t mux_pkts = 0;
    uint64_t hb_count = 0;
    uint64_t fft_count = 0, audio_count = 0;
    uint64_t recv_bytes = 0;
    // 3초 윈도우 카운터 (구간 값)
    uint64_t win_bytes = 0;
    uint64_t win_hb_bytes = 0, win_fft_bytes = 0, win_audio_bytes = 0;
    auto last_stat = std::chrono::steady_clock::now();
    auto start_time = last_stat;
    auto next_stat_chk = last_stat;   // joins 수 확인은 3초에 1회만 (패킷마다 lock 방지)

    printf("[Central] host_mux_loop started room='%s' fd=%d\n",
           room->station_id.c_str(), room->fd.load());

    // HOST 접속 시 DB 목록은 첫 HB 에서 1회 전송 (아래 HB 분기).

    // flush 전용 스레드: recv 블로킹과 분리하여 JOIN→HOST 패킷 지연 제거.
    // cv 통지형 — enqueue_host_send 가 깨운다. 200ms 타임아웃은 alive=false 탈출용.
    std::thread flush_thr([room](){
        std::shared_ptr<HostRoom> r = room;
        while(r->alive.load()){
            {
                std::unique_lock<std::mutex> lk(r->host_send_mtx);
                r->host_send_cv.wait_for(lk, std::chrono::milliseconds(200),
                    [&]{ return !r->host_send_queue.empty() || !r->alive.load(); });
            }
            flush_host_send_queue(r);
        }
    });

    while(room->alive.load()){
        CentralMuxHdr mux{};
        if(!central_recv_all(room->fd, &mux, CENTRAL_MUX_HDR_SIZE)){
            int e = errno;
            if(room->alive.load())
                printf("[Central] host_mux_loop recv FAILED room='%s' errno=%d(%s) pkts=%llu hb=%llu\n",
                       room->station_id.c_str(), e, strerror(e),
                       (unsigned long long)mux_pkts, (unsigned long long)hb_count);
            break;
        }
        recv_bytes += CENTRAL_MUX_HDR_SIZE;

        // 길이 검증은 모든 타입 분기보다 먼저 — HB/HOST_STATE/NET_RESET 도 wire 값으로 할당한다.
        if(mux.len > 4*1024*1024){
            printf("[Central] host_mux_loop OVERSIZED mux: type=%s conn_id=%u len=%u room='%s'\n",
                   mux_type_name(mux.type), mux.conn_id, mux.len, room->station_id.c_str());
            break;
        }

        // 통계 (구간 값): JOIN 이 있으면 3초마다, 없으면 60초마다 (무접속 로그 도배 방지)
        auto now_s = std::chrono::steady_clock::now();
        auto stat_elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now_s - last_stat).count();
        size_t join_count = 0;
        bool stat_due = false;
        if(stat_elapsed >= 3000 && now_s >= next_stat_chk){
            next_stat_chk = now_s + std::chrono::seconds(3);
            std::lock_guard<std::mutex> jlk(room->joins_mtx);
            join_count = room->joins.size();
            stat_due = (join_count > 0 || stat_elapsed >= 60000);
        }
        if(stat_due){
            auto total_sec = std::chrono::duration_cast<std::chrono::seconds>(now_s - start_time).count();
            double win_sec = stat_elapsed / 1000.0;
            printf("[Central] [STATS] room='%s' uptime=%llds | recv: %.1f KB/s | "
                   "hb=%.1f KB/s fft=%.1f KB/s audio=%.1f KB/s | joins=%zu\n",
                   room->station_id.c_str(),
                   (long long)total_sec,
                   (double)win_bytes / win_sec / 1024.0,
                   (double)win_hb_bytes / win_sec / 1024.0,
                   (double)win_fft_bytes / win_sec / 1024.0,
                   (double)win_audio_bytes / win_sec / 1024.0,
                   join_count);
            last_stat = now_s;
            win_bytes = 0;
            win_hb_bytes = win_fft_bytes = win_audio_bytes = 0;
        }

        // ── HB ─────────────────────────────────────────────────────────────
        if(mux.type == 0x00){
            room->last_hb = std::chrono::steady_clock::now();
            // 첫 HB 수신 시 DB 목록 재전송 (HOST mux_loop 안정화 후)
            if(hb_count == 0){
                broadcast_db_list(room);
            }
            hb_count++;
            win_hb_bytes += CENTRAL_MUX_HDR_SIZE + mux.len;
            if(mux.len > 0){
                if(buf.size() < mux.len) buf.resize(mux.len);
                if(!central_recv_all(room->fd, buf.data(), mux.len)){
                    printf("[Central] host_mux_loop HB payload recv failed room='%s'\n",
                           room->station_id.c_str());
                    break;
                }
                recv_bytes += mux.len;
                if(mux.len >= sizeof(CentralHostHb)){
                    auto* hb = reinterpret_cast<const CentralHostHb*>(buf.data());
                    std::lock_guard<std::mutex> jlk(room->joins_mtx);
                    room->info.user_count = hb->user_count;
                }
            }
            continue;
        }

        room->last_hb = std::chrono::steady_clock::now();

        // ── HOST_STATE (status page v2 cache) ──────────────────────────────
        if(mux.type == static_cast<uint8_t>(CentralMuxType::HOST_STATE)){
            if(mux.len > 0){
                if(buf.size() < mux.len) buf.resize(mux.len);
                if(!central_recv_all(room->fd, buf.data(), mux.len)) break;
                recv_bytes += mux.len;
                if(mux.len >= sizeof(CentralHostStateFull)){
                    std::lock_guard<std::mutex> slk(room->state_mtx);
                    memcpy(&room->state, buf.data(), sizeof(CentralHostStateFull));
                    room->has_state = true;
                    // Optional HIST trailer (web status page)
                    if(mux.len >= sizeof(CentralHostStateFull) + sizeof(CentralHostHistInfo)){
                        memcpy(&room->hist_info,
                               buf.data() + sizeof(CentralHostStateFull),
                               sizeof(CentralHostHistInfo));
                        room->has_hist_info = true;
                    } else {
                        // HOST sent a HOST_STATE without HIST trailer → no live recording.
                        room->has_hist_info = false;
                    }
                }
            }
            continue;
        }

        // ── NET_RESET ───────────────────────────────────────────────────────
        if(mux.type == static_cast<uint8_t>(CentralMuxType::NET_RESET)){
            if(mux.len > 0){
                uint8_t flag = 0;
                if(!central_recv_all(room->fd, &flag, 1)) break;
                recv_bytes += 1;
                if(mux.len > 1){
                    if(buf.size() < mux.len - 1) buf.resize(mux.len - 1);
                    if(!central_recv_all(room->fd, buf.data(), mux.len - 1)) break;
                    recv_bytes += mux.len - 1;
                }
                if(flag == 0){
                    room->resetting.store(true);
                    printf("[Central] room '%s' (%s) NET_RESET start\n",
                           room->station_id.c_str(), room->info.station_name);
                } else {
                    room->resetting.store(false);
                    printf("[Central] room '%s' (%s) NET_RESET open\n",
                           room->station_id.c_str(), room->info.station_name);
                }
            }
            continue;
        }

        // ── DATA 수신 (길이는 위에서 검증) ─────────────────────────────────
        if(buf.size() < mux.len) buf.resize(mux.len);
        if(mux.len > 0 && !central_recv_all(room->fd, buf.data(), mux.len)){
            int e = errno;
            printf("[Central] host_mux_loop recv DATA failed room='%s' mux_type=%s len=%u errno=%d(%s)\n",
                   room->station_id.c_str(), mux_type_name(mux.type), mux.len, e, strerror(e));
            break;
        }
        recv_bytes += mux.len;
        win_bytes  += mux.len;
        mux_pkts++;

        auto mux_type = static_cast<CentralMuxType>(mux.type);
        // HOST 가 자기 쪽에서 JOIN 을 끊었다 (drop_client) — 그 JOIN 연결을 닫아 재접속하게 한다.
        // 깨우기만: 정리·HOST 로의 CONN_CLOSE 회신은 그 JOIN 의 join_loop 종료부가 한다
        // (HOST 는 이미 맵에서 뺐으므로 회신은 무시된다). 구 HOST 는 이 방향으로 보내지 않는다.
        if(mux_type == CentralMuxType::CONN_CLOSE){
            std::lock_guard<std::mutex> jlk(room->joins_mtx);
            for(auto& je : room->joins){
                if(je->conn_id != mux.conn_id) continue;
                printf("[Central] HOST closed JOIN conn_id=%u '%s' room='%s'\n",
                       je->conn_id, je->name, room->station_id.c_str());
                je->kill();
                break;
            }
            continue;
        }
        if(mux_type != CentralMuxType::DATA || mux.len == 0) continue;

        // BEWE 타입별 카운트
        if(mux.len >= BEWE_HDR_SIZE){
            uint8_t bt = buf[4];
            if(bt == BEWE_TYPE_FFT)        { fft_count++;   win_fft_bytes   += mux.len; }
            else if(bt == BEWE_TYPE_AUDIO) { audio_count++; win_audio_bytes += mux.len; }
        }

        // BEWE 패킷 중앙 처리: 오디오 필터링, CHANNEL_SYNC 인터셉트
        dispatch_to_joins(room, mux.conn_id, buf.data(), mux.len);
    }

    // flush 스레드 종료 대기
    if(flush_thr.joinable()) flush_thr.join();

    // 룸 닫기
    printf("[Central] host_mux_loop EXIT room='%s' pkts=%llu hb=%llu fft=%llu audio=%llu recv=%.1fMB\n",
           room->station_id.c_str(),
           (unsigned long long)mux_pkts, (unsigned long long)hb_count,
           (unsigned long long)fft_count, (unsigned long long)audio_count,
           (double)recv_bytes / (1024.0*1024.0));

    room->alive.store(false);
    room->close_fd();   // flush_thr 는 위에서 join — 이 fd 를 쓰는 스레드는 더 없다
    // 열린 HIST 스트림·미션 push fd 정리 — 축출/워치독 경로도 fd 를 닫아 여기로 온다.
    archive_close_room(room);
    // 진행 중이던 DB 업로드가 있으면 partial 파일 정리
    if(room->db_fp){
        fclose(room->db_fp); room->db_fp=nullptr;
        if(!room->db_path.empty()){
            unlink(room->db_path.c_str());
            printf("[Central] removed partial DB upload %s on room close\n", room->db_path.c_str());
            room->db_path.clear();
        }
    }
    {
        std::lock_guard<std::mutex> jlk(room->joins_mtx);
        for(auto& je : room->joins){
            je->alive.store(false);
            je->shutdown_fd();          // close 는 그 JOIN 의 join_loop 종료부가 한다
            je->stop_send_worker();
        }
        room->joins.clear();
    }
    {
        std::lock_guard<std::mutex> lk(rooms_mtx_);
        rooms_.erase(std::remove_if(rooms_.begin(), rooms_.end(),
            [&](const std::shared_ptr<HostRoom>& r){ return r.get()==room.get(); }),
            rooms_.end());
    }
    printf("[Central] HOST room '%s' closed\n", room->station_id.c_str());
}

// ── JOIN 수신 루프: JOIN→relay→HOST ───────────────────────────────────────
void CentralServer::join_loop(std::shared_ptr<JoinEntry> je, std::shared_ptr<HostRoom> room){
    std::vector<uint8_t> buf(PIPE_BUF_SZ);
    uint64_t pkt_count = 0;
    const char* disc_reason = "unknown";

    while(je->alive.load() && room->alive.load()){
        // BEWE 패킷 헤더 수신 (9바이트: magic[4]+type[1]+len[4])
        if(!central_recv_all(je->fd, buf.data(), 9)){
            int e = errno;
            if(je->alive.load())
                printf("[Central] join_loop recv hdr failed conn_id=%u errno=%d(%s) pkts=%llu\n",
                       je->conn_id, e, strerror(e), (unsigned long long)pkt_count);
            disc_reason = "recv_hdr_fail";
            break;
        }
        uint32_t bewe_len = *reinterpret_cast<uint32_t*>(buf.data() + 5);
        if(bewe_len > 4*1024*1024){
            printf("[Central] join_loop oversized bewe_len=%u conn_id=%u\n", bewe_len, je->conn_id);
            disc_reason = "oversized";
            break;
        }
        if(buf.size() < 9 + bewe_len) buf.resize(9 + bewe_len);
        if(bewe_len > 0 && !central_recv_all(je->fd, buf.data()+9, bewe_len)){
            int e = errno;
            printf("[Central] join_loop recv data failed conn_id=%u bewe_len=%u errno=%d(%s)\n",
                   je->conn_id, bewe_len, e, strerror(e));
            disc_reason = "recv_data_fail";
            break;
        }

        uint8_t bewe_type = (9 + bewe_len > 4) ? buf[4] : 0xFF;

        // JOIN→HOST: 릴레이가 처리할 명령은 인터셉트
        bool consumed = intercept_join_cmd(je, room, buf.data(), 9 + bewe_len);
        if(consumed) { pkt_count++; continue; }

        // HOST에게 MUX 헤더 + BEWE 패킷 전달 (큐 경유)
        if(!room->alive.load() || room->fd < 0){
            disc_reason = "host_room_closed";
            break;
        }
        enqueue_host_send(room, je->conn_id, CentralMuxType::DATA, buf.data(), 9 + bewe_len);
        pkt_count++;
    }
    printf("[Central] join_loop EXIT conn_id=%u '%s' reason=%s pkts=%llu\n",
           je->conn_id, je->name, disc_reason, (unsigned long long)pkt_count);

    je->alive.store(false);
    je->shutdown_fd();          // send 스레드가 막힌 send 에서 빠져나오게
    je->stop_send_worker();
    je->close_fd();             // send 스레드 join 후 — 이 fd 를 쓰는 스레드는 이 스레드뿐
    // 진행 중이던 JOIN DB 업로드가 있으면 partial 파일 정리 (HOST 경로와 동일)
    if(je->db_fp){
        fclose(je->db_fp); je->db_fp = nullptr;
        if(!je->db_path.empty()){
            unlink(je->db_path.c_str());
            unlink(SigMF::sidecar_path(je->db_path).c_str());
            printf("[Central] removed partial DB upload %s on JOIN close\n", je->db_path.c_str());
            je->db_path.clear();
        }
    }

    // 이 JOIN 이 하다 만 LOCAL Upload push 정리 (xfers 키가 conn_id 별이라 재접속 후엔 다시 안 맞는다).
    // 받은 만큼은 디스크에 남기고 ACK 는 없다 — HOST 연결 종료 경로(archive_close_room)와 같은 규칙.
    {
        std::lock_guard<std::mutex> xlk(room->mission_xfers_mtx);
        for(auto it = room->mission_xfers.begin(); it != room->mission_xfers.end(); ){
            if((it->first >> 8) == je->conn_id){
                if(it->second.fp){ fflush(it->second.fp); fclose(it->second.fp); }
                it = room->mission_xfers.erase(it);
            } else ++it;
        }
    }

    // HOST에게 CONN_CLOSE 알림 (큐 경유)
    if(room->alive.load() && room->fd >= 0)
        enqueue_host_send(room, je->conn_id, CentralMuxType::CONN_CLOSE, nullptr, 0);

    {
        std::lock_guard<std::mutex> jlk(room->joins_mtx);
        room->joins.erase(std::remove_if(room->joins.begin(), room->joins.end(),
            [&](const std::shared_ptr<JoinEntry>& j){ return j.get()==je.get(); }),
            room->joins.end());
        room->info.user_count = (uint8_t)room->joins.size();
        printf("[Central] JOIN conn_id=%u '%s' left room '%s' (%zu users)\n",
               je->conn_id, je->name, room->station_id.c_str(), room->joins.size());
    }
    // OPERATOR_LIST 갱신 (JOIN 나간 후)
    if(room->alive.load() && je->authed)
        build_and_broadcast_op_list(room);
}

// ── BEWE 패킷 중앙 처리: HOST→JOIN 방향 ──────────────────────────────────
void CentralServer::dispatch_to_joins(std::shared_ptr<HostRoom> room,
                                     uint16_t conn_id,
                                     const uint8_t* bewe_pkt, size_t bewe_len){
    if(bewe_len < BEWE_HDR_SIZE) return;
    uint8_t bewe_type = bewe_pkt[4]; // BEWE 패킷 타입

    // ── AUTH_ACK: HOST → JOIN 통과. 릴레이는 op_index 캐시 + 캐시 전송
    if(bewe_type == BEWE_TYPE_AUTH_ACK && bewe_len >= BEWE_HDR_SIZE + 2){
        uint8_t ok = bewe_pkt[BEWE_HDR_SIZE];
        uint8_t op_idx = bewe_pkt[BEWE_HDR_SIZE + 1];
        if(ok && conn_id != 0xFFFF){
            std::shared_ptr<JoinEntry> target;
            {
                std::lock_guard<std::mutex> jlk(room->joins_mtx);
                for(auto& je : room->joins){
                    if(je->conn_id == conn_id){
                        je->op_index = op_idx;
                        je->authed   = true;
                        target = je;
                        printf("[Central] AUTH_ACK ok=%u op=%u '%s' room='%s' conn_id=%u\n",
                               ok, op_idx, je->name, room->station_id.c_str(), conn_id);
                        break;
                    }
                }
            }
            // AUTH_ACK를 먼저 전달한 후, 캐시된 상태 패킷 전송 (모두 ctrl 큐로 → 즉시 전송)
            if(target){
                target->enqueue_ctrl(bewe_pkt, bewe_len);  // AUTH_ACK 먼저
                std::vector<uint8_t> c_hb, c_st, c_ch, c_op;
                {
                    std::lock_guard<std::mutex> clk(room->cache_mtx);
                    c_hb = room->cached_heartbeat;
                    c_st = room->cached_status;
                    c_ch = room->cached_ch_sync;
                    c_op = room->cached_op_list;
                }
                std::vector<uint8_t> c_sched, c_mission;
                {
                    std::lock_guard<std::mutex> clk(room->cache_mtx);
                    c_sched   = room->cached_sched_sync;
                    c_mission = room->cached_mission_sync;
                }
                int cache_count = 0;
                if(!c_hb.empty()){ target->enqueue_ctrl(c_hb.data(), c_hb.size()); cache_count++; }
                if(!c_st.empty()){ target->enqueue_ctrl(c_st.data(), c_st.size()); cache_count++; }
                if(!c_ch.empty()){ target->enqueue_ctrl(c_ch.data(), c_ch.size()); cache_count++; }
                if(!c_op.empty()){ target->enqueue_ctrl(c_op.data(), c_op.size()); cache_count++; }
                if(!c_sched.empty()){ target->enqueue_ctrl(c_sched.data(), c_sched.size()); cache_count++; }
                if(!c_mission.empty()){ target->enqueue_ctrl(c_mission.data(), c_mission.size()); cache_count++; }
                printf("[Central] sent %d cached packets to conn_id=%u\n", cache_count, conn_id);
                // OPERATOR_LIST 갱신 (새 유저 반영)
                build_and_broadcast_op_list(room);
                // DB 목록 전송 — 이 JOIN 에만 (타 JOIN/HOST 는 동일본 이미 보유)
                broadcast_db_list(room, target.get());
                return;
            }
        }
        // ok=0 또는 broadcast → 그대로 전달
    }

    // ── 상태 패킷 캐시 (새 JOIN 접속 시 즉시 전송용) ────────────────
    if(bewe_type == BEWE_TYPE_HEARTBEAT || bewe_type == BEWE_TYPE_STATUS){
        std::lock_guard<std::mutex> clk(room->cache_mtx);
        auto& cache = (bewe_type == BEWE_TYPE_HEARTBEAT) ? room->cached_heartbeat
                                                         : room->cached_status;
        cache.assign(bewe_pkt, bewe_pkt + bewe_len);
    }

    // ── SCHED_SYNC 인터셉트: 최신 스냅샷 캐시 + JSON 영속화 후 그대로 브로드캐스트
    if(bewe_type == BEWE_TYPE_SCHED_SYNC){
        {
            std::lock_guard<std::mutex> clk(room->cache_mtx);
            room->cached_sched_sync.assign(bewe_pkt, bewe_pkt + bewe_len);
        }
        {
            std::lock_guard<std::mutex> jlk(sched_json_mtx_);
            sched_by_station_[room->station_id].assign(bewe_pkt, bewe_pkt + bewe_len);
        }
        save_schedules_to_json();
        // JOIN들에게 그대로 전달 (아래 공통 경로로 fall-through)
    }

    // ── MISSION_SYNC 인터셉트: 같은 패턴, JSON 영속화 + 모든 client 전파
    if(bewe_type == BEWE_TYPE_MISSION_SYNC){
        {
            std::lock_guard<std::mutex> clk(room->cache_mtx);
            room->cached_mission_sync.assign(bewe_pkt, bewe_pkt + bewe_len);
        }
        {
            // 키는 station 이름만 쓴다 (v13.4.1). room->station_id 는
            // "<station>_<login_id>" 라서 같은 기지도 로그인 ID 마다 새 항목이 생겨,
            // 한 기지의 미션이 여러 blob 으로 흩어지고 파일이 무한히 커졌다.
            // 아카이브 디렉터리(missions/<station>/...)와도 이제 기준이 같다.
            std::string key = mission_sync_station_key(room, bewe_pkt, bewe_len);
            std::lock_guard<std::mutex> jlk(missions_json_mtx_);
            missions_by_station_[key].assign(bewe_pkt, bewe_pkt + bewe_len);
        }
        save_missions_to_json();
        // Mission File Archive: active mission shadow 갱신 (LWF tap 경로 결정용)
        update_active_mission_shadow(room, bewe_pkt, bewe_len);
        // fall-through to dispatch_to_joins
    }

    // ── Mission File Archive: HOST→Central PUSH 처리 ──────────────
    if(bewe_type == BEWE_TYPE_MISSION_FILE_PUSH_META){
        handle_mission_file_push_meta(room, bewe_pkt + BEWE_HDR_SIZE,
                                      bewe_len - BEWE_HDR_SIZE);
        return;  // HOST→Central 전용, JOIN에 안 보냄
    }
    if(bewe_type == BEWE_TYPE_MISSION_FILE_PUSH_DATA){
        handle_mission_file_push_data(room, bewe_pkt + BEWE_HDR_SIZE,
                                      bewe_len - BEWE_HDR_SIZE);
        return;
    }
    if(bewe_type == BEWE_TYPE_HIST_STAT_REQ){
        handle_hist_stat_req(room, bewe_pkt + BEWE_HDR_SIZE, bewe_len - BEWE_HDR_SIZE);
        return;  // HOST→Central 전용
    }

    // ── LWF live stream tap: Central archive 전용 (JOIN으로는 relay 안 함) ──
    // JOIN은 미션창에서 archive 파일을 수동 다운로드만 — 실시간 스트림 불필요.
    if(bewe_type == BEWE_TYPE_LWF_LIVE_START &&
       bewe_len >= BEWE_HDR_SIZE + sizeof(PktLwfLiveStart)){
        PktLwfLiveStart ls{};
        memcpy(&ls, bewe_pkt + BEWE_HDR_SIZE, sizeof(ls));
        archive_hist_on_live_start(room, ls);
        return;
    }
    if(bewe_type == BEWE_TYPE_LWF_LIVE_STOP &&
       bewe_len >= BEWE_HDR_SIZE + sizeof(PktLwfLiveStop)){
        const auto* s = reinterpret_cast<const PktLwfLiveStop*>(bewe_pkt + BEWE_HDR_SIZE);
        archive_hist_on_live_stop(room, *s);
        return;
    }

    // ── MODULE_PIPE 인터셉트: 상태 캐시/글로벌 전파 + 데이터 저장/구독자 팬아웃
    if(bewe_type == 0x58){
        handle_host_module_pipe(room, bewe_pkt, bewe_len);
        return;
    }

    // ── CHANNEL_SYNC 인터셉트: 캐시 저장 → audio_mask 재작성 후 broadcast
    // (rebuild_and_broadcast_ch_sync 내부에서 cache_mtx를 잡으므로 여기서 중복 잠금 없이 처리)
    if(bewe_type == BEWE_TYPE_CH_SYNC){
        if(bewe_len < BEWE_HDR_SIZE) return;
        size_t body_len = (size_t)bewe_len - BEWE_HDR_SIZE;
        {
            std::lock_guard<std::mutex> clk(room->cache_mtx);
            if(body_len == CH_SYNC_RAW_BODY){
                room->cached_ch_sync.assign(bewe_pkt, bewe_pkt + bewe_len);   // raw
            } else {
                // v13 zstd 압축본 → raw 로 해제해 캐시 (rebuild/CH_LIST 는 raw 위치기반 그대로).
                std::vector<uint8_t> raw(BEWE_HDR_SIZE + CH_SYNC_RAW_BODY);
                memcpy(raw.data(), bewe_pkt, BEWE_HDR_SIZE);                  // 9B BEWE 헤더 보존
                size_t d = ZSTD_decompress(raw.data() + BEWE_HDR_SIZE, CH_SYNC_RAW_BODY,
                                           bewe_pkt + BEWE_HDR_SIZE, body_len);
                if(ZSTD_isError(d) || d != CH_SYNC_RAW_BODY) return;          // 손상 → drop
                uint32_t rawlen = (uint32_t)CH_SYNC_RAW_BODY;
                memcpy(raw.data() + 5, &rawlen, 4);                          // hdr len 필드 = raw body
                room->cached_ch_sync = std::move(raw);
            }
        }
        // host_mux_loop 경유: HOST에 send하면 데드락 → send_to_host=false
        rebuild_and_broadcast_ch_sync(room, /*send_to_host=*/false);
        return;
    }

    // ── AUDIO_FRAME: 릴레이가 뮤트 테이블 기반으로 필터링 ─────────────
    if(bewe_type == BEWE_TYPE_AUDIO){
        if(bewe_len < BEWE_HDR_SIZE + 1) return;
        uint8_t ch_idx = bewe_pkt[BEWE_HDR_SIZE];
        if(ch_idx >= MAX_CHANNELS_RELAY) return;

        std::lock_guard<std::mutex> jlk(room->joins_mtx);
        JoinEntry::PktBuf ap;   // 첫 타깃에서 1회 생성, 이후 공유
        for(auto& je : room->joins){
            if(!je->alive.load() || je->fd < 0 || !je->authed) continue;
            if(conn_id != 0xFFFF && conn_id != je->conn_id) continue;
            if(!je->recv_audio[ch_idx]) continue;
            if(!ap) ap = JoinEntry::make_pkt(bewe_pkt, bewe_len);
            je->enqueue_audio(ap);
        }
        return;
    }

    // ── CHAT: 전역 브로드캐스트 (모든 방의 JOIN + 다른 방 HOST) ─────────
    // 단 명령 응답(SYSTEM)은 그 명령이 실행된 룸에만 보낸다 — 남의 기지에서 친
    // 명령의 결과가 이 기지 운용자 화면에 뜨면 자기 기지 상태로 오해한다.
    // 사람끼리 주고받는 일반 채팅은 종전대로 전역이다.
    if(bewe_type == BEWE_TYPE_CHAT){
        bool is_sys = false;
        if(bewe_len >= BEWE_HDR_SIZE + sizeof(PktChat)){
            const auto* c = reinterpret_cast<const PktChat*>(bewe_pkt + BEWE_HDR_SIZE);
            is_sys = (strncmp(c->from, "SYSTEM", 6) == 0);
        }
        if(is_sys) broadcast_room_chat(room.get(), nullptr, bewe_pkt, bewe_len);
        else       broadcast_global_chat(bewe_pkt, bewe_len, room.get());
        return;
    }

    // ── DB_SAVE: HOST가 보내도 Central에서 인터셉트하여 저장 ───────────
    if(bewe_type == BEWE_TYPE_DB_SAVE_META || bewe_type == BEWE_TYPE_DB_SAVE_DATA){
        // 룸별로 db_fp/db_path 보관 (host_mux_loop이 룸당 단일 스레드라 mutex 불필요)
        // 이전엔 function-local static을 써서 두 HOST 동시 업로드 시 파일이 섞였음.
        const uint8_t* payload = bewe_pkt + BEWE_HDR_SIZE;
        size_t plen = bewe_len - BEWE_HDR_SIZE;
        if(bewe_type == BEWE_TYPE_DB_SAVE_META && plen >= 128+8+1+32){
            char filename[129]={}; memcpy(filename, payload, 128);
            if(!db_filename_safe(filename)){
                printf("[Central] DB_SAVE_META(HOST) REJECT unsafe filename\n");
                return;
            }
            uint64_t total_bytes=0; memcpy(&total_bytes, payload+128, 8);
            char op_name[33]={}; memcpy(op_name, payload+128+8+1, 32);
            const char* info = (plen>=128+8+1+32+1)?(const char*)(payload+128+8+1+32):"";
            (void)total_bytes;
            db_ensure_dirs();
            std::string db_base = db_base_dir();
            const char* sub = db_subdir_for(filename);
            std::string dst;
            // 위성 대표 프레임은 "최신 1개" 를 같은 이름으로 덮어쓴다 (_2, _3 붙이면 못 찾는다)
            std::string final_name = (strcmp(sub, "satframe") == 0)
                ? (dst = db_base + "/" + sub + "/" + filename, std::string(filename))
                : db_unique_name(db_base, sub, filename, dst);
            printf("[Central] DB_SAVE_META(HOST): '%s' by '%s' → %s/%s\n",
                   filename, op_name, sub, final_name.c_str());
            if(info[0]){ FILE* fi=fopen(SigMF::sidecar_path(dst).c_str(),"w");
                if(fi){fwrite(info,1,strnlen(info,1023),fi);fclose(fi);} }
            if(room->db_fp) fclose(room->db_fp);
            room->db_fp=fopen(dst.c_str(),"wb"); room->db_path=dst;
        } else if(bewe_type == BEWE_TYPE_DB_SAVE_DATA && plen>=6 && room->db_fp){
            uint8_t is_last=payload[1]; uint32_t cb=0; memcpy(&cb,payload+2,4);
            if(plen>=6+cb) fwrite(payload+6,1,cb,room->db_fp);
            if(is_last){fclose(room->db_fp);room->db_fp=nullptr;
                printf("[Central] DB_SAVE complete(HOST): %s\n",room->db_path.c_str());
                // DB_LIST 는 iq/audio/hist 만 싣는다 — tle/satframe 저장은 목록을 안 바꾼다.
                const char* bn = strrchr(room->db_path.c_str(), '/');
                const char* dsub = db_subdir_for(bn ? bn+1 : room->db_path.c_str());
                room->db_path.clear();
                if(strcmp(dsub, "tle") != 0 && strcmp(dsub, "satframe") != 0)
                    broadcast_db_list(room); }
        }
        return; // JOIN에 포워드 안 함
    }

    // ── DB_DOWNLOAD_REQ from HOST: Central에서 파일 읽어 HOST에 전송 ──
    if(bewe_type == BEWE_TYPE_DB_DL_REQ){
        const uint8_t* payload = bewe_pkt + BEWE_HDR_SIZE;
        size_t plen = bewe_len - BEWE_HDR_SIZE;
        if(plen >= 128+32){
            char fn[129]={}; memcpy(fn, payload, 128);
            if(!db_filename_safe(fn)){
                printf("[Central] DB_DL_REQ(HOST) REJECT unsafe filename\n");
                return;
            }
            char op[33]={}; memcpy(op, payload+128, 32);
            std::string db_base = db_base_dir();
            // subdir-aware lookup: 분류된 곳 → fallback 3개 subdir
            const char* primary_sub = db_subdir_for(fn);
            std::string fpath = db_base + "/" + primary_sub + "/" + fn;
            if(!cold::exists(fpath)){
                static const char* subs[3] = {"iq","audio","hist"};
                bool found = false;
                for(int i=0;i<3 && !found;i++){
                    std::string p = db_base + "/" + subs[i] + "/" + fn;
                    if(cold::exists(p)){ fpath = p; found = true; }
                }
            }
            printf("[Central] DB_DOWNLOAD_REQ(HOST): '%s' by '%s' → %s\n", fn, op, fpath.c_str());
            cold::Reader rd;   // 압축 보관본(.zst)이면 풀어서 원본 바이트·크기로 보낸다
            if(rd.open(fpath)){
                uint64_t fsz = rd.size();
                // 1) .info 먼저 전송 (DB_DL_INFO)
                {
                    PktDbDownloadInfo dinfo{};
                    strncpy(dinfo.filename, fn, 127);
                    FILE* fi = fopen(SigMF::sidecar_path(fpath).c_str(), "r");
                    if(fi){ fread(dinfo.info_data, 1, sizeof(dinfo.info_data)-1, fi); fclose(fi); }
                    std::vector<uint8_t> ibewe(9 + sizeof(PktDbDownloadInfo));
                    memcpy(ibewe.data(), "BEWE", 4);
                    ibewe[4] = BEWE_TYPE_DB_DL_INFO;
                    uint32_t ilen = (uint32_t)sizeof(PktDbDownloadInfo);
                    memcpy(ibewe.data()+5, &ilen, 4);
                    memcpy(ibewe.data()+9, &dinfo, sizeof(PktDbDownloadInfo));
                    enqueue_host_send(room, 0xFFFF, CentralMuxType::DATA, ibewe.data(), (uint32_t)ibewe.size());
                }
                // 2) .wav 데이터 청크 전송 (DB_DL_DATA)
                const size_t CHUNK = 64*1024;
                std::vector<uint8_t> buf(sizeof(PktDbDownloadData) + CHUNK);
                bool first = true;
                uint64_t done_b = 0;
                while(true){
                    size_t n = rd.read(buf.data() + sizeof(PktDbDownloadData), CHUNK);
                    done_b += n;
                    bool last = (n == 0 || done_b >= fsz);
                    if(n == 0 && !first) break;
                    auto* d = reinterpret_cast<PktDbDownloadData*>(buf.data());
                    memset(d, 0, sizeof(PktDbDownloadData));
                    strncpy(d->filename, fn, 127);
                    d->total_bytes = fsz;
                    d->chunk_bytes = (uint32_t)n;
                    d->is_first = first ? 1 : 0;
                    d->is_last = (last || n == 0) ? 1 : 0;
                    first = false;
                    size_t pkt_len = sizeof(PktDbDownloadData) + n;
                    std::vector<uint8_t> bewe(9 + pkt_len);
                    memcpy(bewe.data(), "BEWE", 4);
                    bewe[4] = BEWE_TYPE_DB_DL_DATA;
                    uint32_t blen = (uint32_t)pkt_len;
                    memcpy(bewe.data()+5, &blen, 4);
                    memcpy(bewe.data()+9, buf.data(), pkt_len);
                    enqueue_host_send(room, 0xFFFF, CentralMuxType::DATA, bewe.data(), (uint32_t)bewe.size());
                    if(n == 0 || last) break;
                }
                rd.close();
                printf("[Central] DB_DOWNLOAD sent(HOST): '%s' (%.1fMB)\n", fn, fsz/1048576.0);
            }
        }
        return;
    }

    // ── DB_DELETE from HOST ──────────────────────────────────────────────
    if(bewe_type == BEWE_TYPE_DB_DELETE){
        const uint8_t* payload = bewe_pkt + BEWE_HDR_SIZE;
        size_t plen = bewe_len - BEWE_HDR_SIZE;
        if(plen >= 128+32){
            char fn[129]={}; memcpy(fn, payload, 128);
            if(!db_filename_safe(fn)){
                printf("[Central] DB_DELETE(HOST) REJECT unsafe filename\n");
                return;
            }
            char op[33]={}; memcpy(op, payload+128, 32);
            (void)op;
            std::string db_base = db_base_dir();
            // subdir-aware: 분류 → fallback 3개
            const char* primary_sub = db_subdir_for(fn);
            std::string fpath = db_base + "/" + primary_sub + "/" + fn;
            if(!cold::exists(fpath)){
                static const char* subs[3] = {"iq","audio","hist"};
                bool found = false;
                for(int i=0;i<3 && !found;i++){
                    std::string p = db_base + "/" + subs[i] + "/" + fn;
                    if(cold::exists(p)){ fpath = p; found = true; }
                }
            }
            std::string ipath = SigMF::sidecar_path(fpath);
            int r1 = cold::remove(fpath);   // 평문 + 압축 보관본(.zst)
            int r2 = remove(ipath.c_str());
            if(r1 != 0)
                printf("[Central] DB_DELETE(HOST) FAILED: '%s' errno=%d (%s)\n", fpath.c_str(), errno, strerror(errno));
            else
                printf("[Central] DB_DELETE(HOST) OK: '%s'\n", fpath.c_str());
            if(r2 != 0 && errno != ENOENT)
                printf("[Central] DB_DELETE(HOST) .info FAILED: '%s' errno=%d (%s)\n", ipath.c_str(), errno, strerror(errno));
            broadcast_db_list(room);
        }
        return;
    }

    // ── 기타 패킷 (FFT, HEARTBEAT, STATUS 등): 타입에 따라 분류 ─────────
    // FFT: auth 완료된 JOIN에게만, 전용 send_queue (대용량, 드롭 허용)
    // 제어(HEARTBEAT/STATUS/CMD_ACK 등): ctrl_queue (우선 전송, 드롭 없음)
    bool is_fft = (bewe_type == BEWE_TYPE_FFT);
    // 미션 활성이면 FFT 스트림을 그대로 .bewehist 로 기록한다. relay 는 그대로
    // 이어진다 — JOIN 은 FFT 를 받는다.
    if(is_fft) archive_hist_on_fft(room, bewe_pkt, bewe_len);
    // FILE_DATA(0x0D)/FILE_META(0x0E)는 별도 file_queue로 분리해 backpressure 유발.
    // IQ_CHUNK(영역 IQ 파일, 64KB 청크)도 같은 대용량 경로 — ctrl 큐(무제한·최우선)에 실으면
    // 느린 JOIN 앞에서 Central 메모리에 수백 MB 가 쌓이고 그 JOIN 의 오디오/FFT/HB 가 밀린다.
    bool is_iq_chunk = (bewe_type == BEWE_TYPE_IQ_CHUNK);
    bool is_file = (bewe_type == 0x0D || bewe_type == 0x0E || is_iq_chunk);
    bool is_ctrl = (bewe_type == BEWE_TYPE_HEARTBEAT || bewe_type == BEWE_TYPE_STATUS ||
                    bewe_type == BEWE_TYPE_CMD || bewe_type == BEWE_TYPE_OP_LIST ||
                    bewe_type == BEWE_TYPE_AUTH_ACK ||
                    bewe_type == BEWE_TYPE_SCHED_SYNC || // 예약 리스트 동기화
                    bewe_type == 0x31 ||                 // BAND_PLAN_SYNC (드롭 불가, 큰 패킷)
                    bewe_type == 0x35 ||                 // BAND_CAT_SYNC
                    // DF 는 전부 드롭 불가다. 설정은 정본이라 한 번 놓치면 JOIN 이
                    // 하드코딩 기본값을 든 채로 남고, 결과는 사건 그 자체라
                    // 유실되면 그 측정이 통째로 없던 일이 된다. 셋 다 저빈도
                    // 소형 패킷이라 ctrl 큐에 부담이 안 된다.
                    bewe_type == 0x5F ||                 // DF_CONFIG (정본 설정)
                    bewe_type == 0x60 ||                 // DF_RESULT (측정 결과)
                    bewe_type == 0x61 ||                 // DF_STATUS (DAQ 판독, 2s)
                    bewe_type == 0x62);                  // DF_CALIB (캘리브 명령/요약)
    // joins 스냅샷 후 lock 해제 — enqueue_file이 BLOCK 될 수 있어 joins_mtx 잡고 있으면 안 됨
    static thread_local std::vector<std::shared_ptr<JoinEntry>> targets;
    targets.clear();
    {
        std::lock_guard<std::mutex> jlk(room->joins_mtx);
        for(auto& je : room->joins){
            if(!je->alive.load() || je->fd < 0) continue;
            if(conn_id != 0xFFFF && conn_id != je->conn_id) continue;
            if(!je->authed && bewe_type != BEWE_TYPE_AUTH_ACK) continue;
            targets.push_back(je);
        }
    }
    // FILE_DATA payload 첫 바이트 다음(=offset 1)이 is_last. PktFileData: transfer_id[1]+is_last[1]+...
    bool is_file_last = (bewe_type == 0x0D && bewe_len >= BEWE_HDR_SIZE + 2 &&
                         bewe_pkt[BEWE_HDR_SIZE + 1] == 1);
    bool is_file_meta = (bewe_type == 0x0E);

    // 페이로드 1회 생성 — 전 타깃 큐가 같은 버퍼 공유 (JOIN 수만큼 딥카피 제거)
    JoinEntry::PktBuf shared_pkt;
    if(!targets.empty()) shared_pkt = JoinEntry::make_pkt(bewe_pkt, bewe_len);
    // 파일 패킷의 전 타깃 공유 대기 한도 — 죽은 JOIN 여럿이 차례로 막아 룸 워치독을 넘기지 않게.
    const auto file_deadline = std::chrono::steady_clock::now()
                             + std::chrono::seconds(JoinEntry::FILE_PKT_BUDGET_SEC);
    int64_t now_ms = 0;
    if(is_fft || (is_file && !is_iq_chunk))
        now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                     std::chrono::steady_clock::now().time_since_epoch()).count();
    for(auto& je : targets){
        // 다운로드 중 JOIN에는 FFT 보내지 않음 (HB는 ctrl_queue로 계속 감 → LINK 유지)
        // is_last 없이 끝난 전송(0바이트 파일·중도 단축)이 카운터를 남기면 10초 뒤 해제.
        if(is_fft && je->active_file_transfers.load(std::memory_order_relaxed) > 0){
            if(now_ms - je->last_file_ms.load(std::memory_order_relaxed) <= 10000)
                continue;
            je->active_file_transfers.store(0, std::memory_order_relaxed);
        }
        // P 키로 일시정지 요청한 JOIN에는 FFT 스킵 (audio/HB 등은 그대로 흐름)
        if(is_fft && je->fft_paused.load(std::memory_order_relaxed))
            continue;

        if(is_file){
            if(!is_iq_chunk) je->last_file_ms.store(now_ms, std::memory_order_relaxed);
            if(is_file_meta)
                je->active_file_transfers.fetch_add(1, std::memory_order_relaxed);
            je->enqueue_file(shared_pkt, file_deadline);   // 한도 초과 시 BLOCK → HOST까지 backpressure
            if(is_file_last){
                int prev = je->active_file_transfers.fetch_sub(1, std::memory_order_relaxed);
                if(prev <= 0) je->active_file_transfers.store(0, std::memory_order_relaxed); // saturate
            }
        }
        else if(is_ctrl)
            je->enqueue_ctrl(shared_pkt);
        else
            je->enqueue_data(shared_pkt);
    }
    targets.clear();   // shared_ptr 즉시 해제 (수명 유지하면 JoinEntry 파괴 지연)
}

// ── JOIN→HOST 방향: 릴레이 인터셉트 ──────────────────────────────────────
bool CentralServer::intercept_join_cmd(std::shared_ptr<JoinEntry> je,
                                      std::shared_ptr<HostRoom> room,
                                      const uint8_t* bewe_pkt, size_t bewe_len){
    if(bewe_len < BEWE_HDR_SIZE) return false;
    uint8_t bewe_type = bewe_pkt[4];

    // ── 인증 게이트 ──────────────────────────────────────────────────
    // AUTH_REQ 만 인증 전에 통과한다 (그게 인증을 시작하는 패킷이므로).
    // 그 외 전부는 authed 이후에만. 이전에는 MODULE_PIPE(:1190) 하나만
    // je->authed 를 봤고 DB_DELETE / MISSION_DELETE / DL_REQ / RENAME 은
    // 무인증으로 실행됐다 — HIST 는 Central 이 유일본이라(HOST 는 업로드 후
    // 로컬 삭제) 전 함대 관측기록을 비가역 파괴할 수 있었다.
    // consumed(true) 로 처리해 HOST 에도 포워드하지 않는다.
    if(!je->authed && bewe_type != BEWE_TYPE_AUTH_REQ){
        printf("[Central] REJECT pre-auth packet type=0x%02x conn_id=%u\n",
               bewe_type, je->conn_id);
        return true;
    }

    // DB 관련 패킷 진단 로그
    if(bewe_type >= 0x24 && bewe_type <= 0x2F)
        printf("[Central] intercept_join_cmd: bewe_type=0x%02x len=%zu conn_id=%u '%s'\n",
               bewe_type, bewe_len, je->conn_id, je->name);
    // MISSION_START/END/DELETE 진단 로그 (JOIN→HOST relay 확인용)
    if(bewe_type == BEWE_TYPE_MISSION_START || bewe_type == BEWE_TYPE_MISSION_END ||
       bewe_type == BEWE_TYPE_MISSION_DELETE)
        printf("[Central] MISSION relay: bewe_type=0x%02x len=%zu conn_id=%u '%s' authed=%d → forwarding to HOST\n",
               bewe_type, bewe_len, je->conn_id, je->name, (int)je->authed);

    // ── MODULE_PIPE: Central 컨트롤플레인 (목록/SET 라우팅/구독) ──
    if(bewe_type == 0x58){
        if(je->authed) handle_join_module_pipe(je, bewe_pkt, bewe_len);
        return true;
    }

    // ── DB_LIST_REQ: 요청한 JOIN 에만 즉시 재전송 ─────────────────
    if(bewe_type == BEWE_TYPE_DB_LIST_REQ){
        broadcast_db_list(room, je.get());
        return true;
    }

    // ── AUTH_REQ: HOST에 포워드 (HOST가 처리), 릴레이는 이름만 캐시 ──
    if(bewe_type == BEWE_TYPE_AUTH_REQ){
        const uint8_t* payload = bewe_pkt + BEWE_HDR_SIZE;
        size_t plen = bewe_len - BEWE_HDR_SIZE;
        if(plen >= (size_t)BEWE_AUTH_REQ_SIZE){
            memcpy(je->name, payload, 31);  // id
            je->tier = payload[96];          // tier
            printf("[Central] AUTH_REQ intercepted: conn_id=%u name='%s' tier=%u\n",
                   je->conn_id, je->name, je->tier);
        }
        return false;  // HOST에 포워드
    }

    // ── CMD 패킷 인터셉트 ────────────────────────────────────────────
    if(bewe_type == BEWE_TYPE_CMD){
        const uint8_t* cmd_payload = bewe_pkt + BEWE_HDR_SIZE;
        size_t cmd_len = bewe_len - BEWE_HDR_SIZE;
        if(cmd_len < 4) return false;

        uint8_t cmd_type = cmd_payload[0];

        // TOGGLE_RECV: 릴레이에서만 처리 (HOST에 포워드 안 함)
        if(cmd_type == BEWE_CMD_TOGGLE_RECV && cmd_len >= 6){
            uint8_t ch_idx = cmd_payload[4];
            uint8_t enable = cmd_payload[5];
            if(ch_idx < MAX_CHANNELS_RELAY){
                je->recv_audio[ch_idx] = (enable != 0);
                printf("[Central] TOGGLE_RECV conn_id=%u ch=%u enable=%u\n",
                       je->conn_id, ch_idx, enable);
                // join_loop 경유: HOST에 send OK
                rebuild_and_broadcast_ch_sync(room, /*send_to_host=*/true);
            }
            return true;  // HOST에 포워드 안 함
        }
        // TOGGLE_FFT_RECV: 릴레이에서만 처리 — HOST는 모르고 계속 송신,
        // central이 이 JOIN으로만 FFT_FRAME drop. audio/HB/CMD는 영향 없음.
        if(cmd_type == BEWE_CMD_TOGGLE_FFT_RECV && cmd_len >= 5){
            uint8_t enable = cmd_payload[4];
            // enable=1 → FFT 수신 켜기(=fft_paused=false). enable=0 → 끄기.
            je->fft_paused.store(enable == 0, std::memory_order_relaxed);
            printf("[Central] TOGGLE_FFT_RECV conn_id=%u enable=%u (fft_paused=%d)\n",
                   je->conn_id, enable, (int)je->fft_paused.load());
            return true;  // HOST에 포워드 안 함
        }
        // CREATE_CH: HOST에 포워드하되, 해당 slot의 모든 JOIN의 recv_audio를 true로 리셋
        // (이전 세션/다른 JOIN에 의한 mute 잔존 상태 제거 → 재생성 시 silent 버그 방지)
        if(cmd_type == BEWE_CMD_CREATE_CH && cmd_len >= 5){
            uint8_t ch_idx = cmd_payload[4];
            if(ch_idx < MAX_CHANNELS_RELAY){
                std::lock_guard<std::mutex> jlk(room->joins_mtx);
                for(auto& other : room->joins){
                    if(other){ other->recv_audio[ch_idx] = true; }
                }
                printf("[Central] CREATE_CH ch=%u: reset recv_audio[] for all JOINs\n", ch_idx);
            }
            return false;  // HOST에 포워드
        }
        return false;  // 다른 CMD는 HOST에 포워드
    }

    // ── DB_SAVE: Central server에 직접 저장 (HOST에 포워드 안 함) ──
    if(bewe_type == BEWE_TYPE_DB_SAVE_META){
        const uint8_t* payload = bewe_pkt + BEWE_HDR_SIZE;
        size_t plen = bewe_len - BEWE_HDR_SIZE;
        // PktDbSaveMeta: filename[128]+total_bytes[8]+transfer_id[1]+operator_name[32]+info_data[512]
        if(plen >= 128+8+1+32){
            char filename[129]={}; memcpy(filename, payload, 128);
            if(!db_filename_safe(filename)){
                printf("[Central] DB_SAVE_META(JOIN) REJECT unsafe filename conn_id=%u\n", je->conn_id);
                return true;
            }
            uint64_t total_bytes = 0; memcpy(&total_bytes, payload+128, 8);
            char operator_name[33]={}; memcpy(operator_name, payload+128+8+1, 32);
            const char* info_data = (plen >= 128+8+1+32+1) ? (const char*)(payload+128+8+1+32) : "";

            db_ensure_dirs();
            std::string db_base = db_base_dir();
            const char* sub = db_subdir_for(filename);
            std::string dst;
            std::string final_name = db_unique_name(db_base, sub, filename, dst);

            printf("[Central] DB_SAVE_META: '%s' by '%s' (%.1fMB) → %s/%s\n",
                   filename, operator_name, total_bytes/1048576.0, sub, final_name.c_str());

            // sidecar 저장 (IQ: .sigmf-meta / 그 외: .info)
            if(info_data[0]){
                FILE* fi = fopen(SigMF::sidecar_path(dst).c_str(), "w");
                if(fi){ fwrite(info_data, 1, strnlen(info_data, 1023), fi); fclose(fi); }
            }
            // 파일 열기 (je에 저장)
            if(je->db_fp) fclose(je->db_fp);
            je->db_fp = fopen(dst.c_str(), "wb");
            je->db_path = dst;
        }
        return true;  // HOST에 포워드 안 함
    }
    if(bewe_type == BEWE_TYPE_DB_SAVE_DATA){
        const uint8_t* payload = bewe_pkt + BEWE_HDR_SIZE;
        size_t plen = bewe_len - BEWE_HDR_SIZE;
        // PktDbSaveData: transfer_id[1]+is_last[1]+chunk_bytes[4]+data[]
        if(plen >= 6 && je->db_fp){
            uint8_t is_last = payload[1];
            uint32_t chunk_bytes = 0; memcpy(&chunk_bytes, payload+2, 4);
            if(plen >= 6 + chunk_bytes)
                fwrite(payload+6, 1, chunk_bytes, je->db_fp);
            if(is_last){
                fclose(je->db_fp);
                je->db_fp = nullptr;
                printf("[Central] DB_SAVE complete: %s\n", je->db_path.c_str());
                je->db_path.clear();
                broadcast_db_list(room);
            }
        }
        return true;  // HOST에 포워드 안 함
    }

    // ── DB_DOWNLOAD_REQ: Central에서 파일 읽어 요청자에게 전송 ────────
    if(bewe_type == BEWE_TYPE_DB_DL_REQ){
        const uint8_t* payload = bewe_pkt + BEWE_HDR_SIZE;
        size_t plen = bewe_len - BEWE_HDR_SIZE;
        if(plen >= 128+32){
            char fn[129]={}; memcpy(fn, payload, 128);
            if(!db_filename_safe(fn)){
                printf("[Central] DB_DL_REQ(JOIN) REJECT unsafe filename conn_id=%u\n", je->conn_id);
                return true;
            }
            char op[33]={}; memcpy(op, payload+128, 32);
            std::string db_base = db_base_dir();
            const char* primary_sub = db_subdir_for(fn);
            std::string fpath = db_base + "/" + primary_sub + "/" + fn;
            if(!cold::exists(fpath)){
                static const char* subs[3] = {"iq","audio","hist"};
                bool found = false;
                for(int i=0;i<3 && !found;i++){
                    std::string p = db_base + "/" + subs[i] + "/" + fn;
                    if(cold::exists(p)){ fpath = p; found = true; }
                }
            }
            printf("[Central] DB_DOWNLOAD_REQ: '%s' by '%s' → %s conn_id=%u\n", fn, op, fpath.c_str(), je->conn_id);

            cold::Reader rd;   // 압축 보관본(.zst)이면 풀어서 원본 바이트·크기로 보낸다
            if(rd.open(fpath)){
                uint64_t fsz = rd.size();
                // 1) .info 먼저 전송 (DB_DL_INFO)
                {
                    PktDbDownloadInfo dinfo{};
                    strncpy(dinfo.filename, fn, 127);
                    FILE* fi = fopen(SigMF::sidecar_path(fpath).c_str(), "r");
                    if(fi){ fread(dinfo.info_data, 1, sizeof(dinfo.info_data)-1, fi); fclose(fi); }
                    std::vector<uint8_t> ibewe(9 + sizeof(PktDbDownloadInfo));
                    memcpy(ibewe.data(), "BEWE", 4);
                    ibewe[4] = BEWE_TYPE_DB_DL_INFO;
                    uint32_t ilen = (uint32_t)sizeof(PktDbDownloadInfo);
                    memcpy(ibewe.data()+5, &ilen, 4);
                    memcpy(ibewe.data()+9, &dinfo, sizeof(PktDbDownloadInfo));
                    je->enqueue_ctrl(ibewe.data(), ibewe.size());
                }
                // 2) .wav 데이터 청크 전송 (DB_DL_DATA)
                const size_t CHUNK = 64*1024;
                std::vector<uint8_t> buf(sizeof(PktDbDownloadData) + CHUNK);
                bool first = true;
                uint64_t done_b = 0;
                while(true){
                    size_t n = rd.read(buf.data() + sizeof(PktDbDownloadData), CHUNK);
                    done_b += n;
                    bool last = (n == 0 || done_b >= fsz);
                    if(n == 0 && !first) break;
                    auto* d = reinterpret_cast<PktDbDownloadData*>(buf.data());
                    memset(d, 0, sizeof(PktDbDownloadData));
                    strncpy(d->filename, fn, 127);
                    d->total_bytes = fsz;
                    d->chunk_bytes = (uint32_t)n;
                    d->is_first = first ? 1 : 0;
                    d->is_last = (last || n == 0) ? 1 : 0;
                    first = false;
                    size_t pkt_len = sizeof(PktDbDownloadData) + n;
                    // BEWE 패킷으로 감싸기
                    std::vector<uint8_t> bewe(9 + pkt_len);
                    memcpy(bewe.data(), "BEWE", 4);
                    bewe[4] = BEWE_TYPE_DB_DL_DATA;
                    uint32_t blen = (uint32_t)pkt_len;
                    memcpy(bewe.data()+5, &blen, 4);
                    memcpy(bewe.data()+9, buf.data(), pkt_len);
                    je->enqueue_file(bewe.data(), bewe.size());
                    if(n == 0 || last) break;
                }
                rd.close();
                printf("[Central] DB_DOWNLOAD sent: '%s' (%.1fMB)\n", fn, fsz/1048576.0);
            } else {
                printf("[Central] DB_DOWNLOAD_REQ: file not found '%s'\n", fpath.c_str());
            }
        }
        return true;  // HOST에 포워드 안 함
    }

    // ── DB_DELETE_REQ: Central에서 파일 삭제 ────────────────────────
    if(bewe_type == BEWE_TYPE_DB_DELETE){
        const uint8_t* payload = bewe_pkt + BEWE_HDR_SIZE;
        size_t plen = bewe_len - BEWE_HDR_SIZE;
        if(plen >= 128+32){
            char fn[129]={}; memcpy(fn, payload, 128);
            if(!db_filename_safe(fn)){
                printf("[Central] DB_DELETE(JOIN) REJECT unsafe filename conn_id=%u\n", je->conn_id);
                return true;
            }
            char op[33]={}; memcpy(op, payload+128, 32);
            (void)op;
            std::string db_base = db_base_dir();
            const char* primary_sub = db_subdir_for(fn);
            std::string fpath = db_base + "/" + primary_sub + "/" + fn;
            if(!cold::exists(fpath)){
                static const char* subs[3] = {"iq","audio","hist"};
                bool found = false;
                for(int i=0;i<3 && !found;i++){
                    std::string p = db_base + "/" + subs[i] + "/" + fn;
                    if(cold::exists(p)){ fpath = p; found = true; }
                }
            }
            std::string ipath = SigMF::sidecar_path(fpath);
            int r1 = cold::remove(fpath);   // 평문 + 압축 보관본(.zst)
            int r2 = remove(ipath.c_str());
            if(r1 != 0)
                printf("[Central] DB_DELETE FAILED: '%s' errno=%d (%s)\n", fpath.c_str(), errno, strerror(errno));
            else
                printf("[Central] DB_DELETE OK: '%s'\n", fpath.c_str());
            if(r2 != 0 && errno != ENOENT)
                printf("[Central] DB_DELETE .info FAILED: '%s' errno=%d (%s)\n", ipath.c_str(), errno, strerror(errno));
            broadcast_db_list(room);
        }
        return true;
    }

    // ── DB_SET_NOTE: DB 파일 note 를 사이드카에 기입 후 list 재방송 ────
    if(bewe_type == BEWE_TYPE_DB_SET_NOTE){
        const uint8_t* payload = bewe_pkt + BEWE_HDR_SIZE;
        size_t plen = bewe_len - BEWE_HDR_SIZE;
        if(plen >= sizeof(PktDbSetNote)){
            const auto* r = reinterpret_cast<const PktDbSetNote*>(payload);
            char fn[129]={};  memcpy(fn,   r->filename, 128); fn[128]=0;
            if(!db_filename_safe(fn)){
                printf("[Central] DB_SET_NOTE REJECT unsafe filename conn_id=%u\n", je->conn_id);
                return true;
            }
            char nt[257]={};  memcpy(nt,   r->note,     256); nt[256]=0;
            std::string db_base = db_base_dir();
            const char* primary_sub = db_subdir_for(fn);
            std::string fpath = db_base + "/" + primary_sub + "/" + fn;
            if(!cold::exists(fpath)){
                static const char* subs[3] = {"iq","audio","hist"};
                bool found = false;
                for(int i=0;i<3 && !found;i++){
                    std::string p = db_base + "/" + subs[i] + "/" + fn;
                    if(cold::exists(p)){ fpath = p; found = true; }
                }
            }
            bool ok = SigMF::update_note(fpath, nt);
            printf("[Central] DB_SET_NOTE %s (ok=%d, %zu chars)\n", fpath.c_str(), (int)ok, strlen(nt));
            broadcast_db_list(room);
        }
        return true;
    }

    // ── REPORT_ADD: emitter DB에 ingest (.info 디스크 저장 없음) ─────
    if(bewe_type == 0x23){ // REPORT_ADD
        const uint8_t* payload = bewe_pkt + BEWE_HDR_SIZE;
        size_t plen = bewe_len - BEWE_HDR_SIZE;
        if(plen >= sizeof(PktReportAdd)){
            auto* ra = reinterpret_cast<const PktReportAdd*>(payload);
            printf("[Central] REPORT_ADD: '%s' by '%s'\n", ra->filename, ra->reporter);
            ingest_report_to_emitter_db(ra->filename, ra->reporter, ra->info_data);
        }
        return true; // HOST에 포워드 안 함
    }

    // ── Signal Library / Emitter DB ─────────────────────────────────────
    if(bewe_type == BEWE_TYPE_EMITTER_LIST_REQ){
        const uint8_t* payload = bewe_pkt + BEWE_HDR_SIZE;
        size_t plen = bewe_len - BEWE_HDR_SIZE;
        uint16_t off = 0, lim = MAX_EMITTERS_PER_PKT;
        if(plen >= sizeof(PktEmitterListReq)){
            auto* r = reinterpret_cast<const PktEmitterListReq*>(payload);
            off = r->offset;
            lim = r->limit > 0 ? r->limit : MAX_EMITTERS_PER_PKT;
            if(lim > MAX_EMITTERS_PER_PKT) lim = MAX_EMITTERS_PER_PKT;
        }
        send_emitter_list_page(je, off, lim);
        return true;
    }
    if(bewe_type == BEWE_TYPE_SIGHTING_LIST_REQ){
        const uint8_t* payload = bewe_pkt + BEWE_HDR_SIZE;
        size_t plen = bewe_len - BEWE_HDR_SIZE;
        std::string filter;
        uint16_t off = 0, lim = MAX_SIGHTINGS_PER_PKT;
        if(plen >= sizeof(PktSightingListReq)){
            auto* r = reinterpret_cast<const PktSightingListReq*>(payload);
            char tmp[EMITTER_UID_LEN+1]={};
            memcpy(tmp, r->emitter_uid, EMITTER_UID_LEN);
            filter = tmp;
            off = r->offset;
            lim = r->limit > 0 ? r->limit : MAX_SIGHTINGS_PER_PKT;
            if(lim > MAX_SIGHTINGS_PER_PKT) lim = MAX_SIGHTINGS_PER_PKT;
        }
        send_sighting_list_page(je, filter, off, lim);
        return true;
    }
    if(bewe_type == BEWE_TYPE_EMITTER_UPSERT){
        const uint8_t* payload = bewe_pkt + BEWE_HDR_SIZE;
        size_t plen = bewe_len - BEWE_HDR_SIZE;
        if(plen >= sizeof(PktEmitterUpsert)){
            auto* up = reinterpret_cast<const PktEmitterUpsert*>(payload);
            BeweCentral::Emitter e;
            char tmp[EMITTER_UID_LEN+1]={}; memcpy(tmp, up->emitter_uid, EMITTER_UID_LEN);
            e.emitter_uid = tmp;
            char nm[EMITTER_NAME_LEN+1]={}; memcpy(nm, up->display_name, EMITTER_NAME_LEN);
            e.display_name = nm;
            e.freq_center_mhz   = up->freq_center_mhz;
            e.freq_tolerance_khz = up->freq_tolerance_khz;
            e.bw_khz            = up->bw_khz;
            char md[EMITTER_MOD_LEN+1]={}; memcpy(md, up->modulation, EMITTER_MOD_LEN);
            e.modulation = md;
            char pr[EMITTER_PROTO_LEN+1]={}; memcpy(pr, up->protocol, EMITTER_PROTO_LEN);
            e.protocol = pr;
            char tg[EMITTER_TAGS_LEN+1]={}; memcpy(tg, up->tags_id, EMITTER_TAGS_LEN);
            e.tags_id = tg;
            char nt[EMITTER_NOTES_LEN+1]={}; memcpy(nt, up->operator_notes, EMITTER_NOTES_LEN);
            e.operator_notes = nt;
            char ed[SIGHTING_REPORTER_LEN+1]={}; memcpy(ed, up->editor, SIGHTING_REPORTER_LEN);
            if(e.created_by.empty()) e.created_by = ed;
            emitter_db_.upsert_emitter(e);
            printf("[Central] EMITTER_UPSERT: '%s' by '%s'\n",
                   e.emitter_uid.c_str(), ed);
            // 전 JOIN 캐시에 단건 반영 (upsert 후 e = 저장된 전체 행)
            std::vector<uint8_t> pl(sizeof(PktEmitterList) + sizeof(PktEmitterEntry), 0);
            auto* lh = reinterpret_cast<PktEmitterList*>(pl.data());
            lh->total_count = (uint16_t)std::min<size_t>(UINT16_MAX, emitter_db_.emitter_count());
            lh->count = 1;
            emitter_to_wire(e, *reinterpret_cast<PktEmitterEntry*>(pl.data() + sizeof(PktEmitterList)));
            auto bewe = make_bewe_packet(BEWE_TYPE_EMITTER_LIST, pl.data(), (uint32_t)pl.size());
            broadcast_module_pkt_all(bewe.data(), bewe.size(), nullptr);
        }
        return true;
    }
    if(bewe_type == BEWE_TYPE_EMITTER_DELETE){
        const uint8_t* payload = bewe_pkt + BEWE_HDR_SIZE;
        size_t plen = bewe_len - BEWE_HDR_SIZE;
        if(plen >= sizeof(PktEmitterDelete)){
            auto* dp = reinterpret_cast<const PktEmitterDelete*>(payload);
            char tmp[EMITTER_UID_LEN+1]={}; memcpy(tmp, dp->emitter_uid, EMITTER_UID_LEN);
            std::string uid = tmp;
            if(emitter_db_.delete_emitter(uid)){
                printf("[Central] EMITTER_DELETE: '%s'\n", uid.c_str());
                // 삭제 신호 = uid 만 있고 나머지 0 인 단건 EMITTER_LIST (JOIN merge_emitter_into_cache)
                std::vector<uint8_t> pl(sizeof(PktEmitterList) + sizeof(PktEmitterEntry), 0);
                auto* lh = reinterpret_cast<PktEmitterList*>(pl.data());
                lh->total_count = (uint16_t)std::min<size_t>(UINT16_MAX, emitter_db_.emitter_count());
                lh->count = 1;
                auto* we = reinterpret_cast<PktEmitterEntry*>(pl.data() + sizeof(PktEmitterList));
                memcpy(we->emitter_uid, dp->emitter_uid, EMITTER_UID_LEN);
                auto bewe = make_bewe_packet(BEWE_TYPE_EMITTER_LIST, pl.data(), (uint32_t)pl.size());
                broadcast_module_pkt_all(bewe.data(), bewe.size(), nullptr);
            }
        }
        return true;
    }
    if(bewe_type == BEWE_TYPE_SIGHTING_LINK){
        const uint8_t* payload = bewe_pkt + BEWE_HDR_SIZE;
        size_t plen = bewe_len - BEWE_HDR_SIZE;
        if(plen >= sizeof(PktSightingLink)){
            auto* lk = reinterpret_cast<const PktSightingLink*>(payload);
            char sid[SIGHTING_ID_LEN+1]={}; memcpy(sid, lk->sighting_id, SIGHTING_ID_LEN);
            char tuid[EMITTER_UID_LEN+1]={}; memcpy(tuid, lk->emitter_uid, EMITTER_UID_LEN);
            if(emitter_db_.link_sighting(sid, tuid, lk->action)){
                printf("[Central] SIGHTING_LINK: %s action=%u target=%s\n",
                       sid, (unsigned)lk->action, tuid);
                // 어느 emitter 행(카운트·신규 split)이 바뀌었는지 모르므로 전 페이지를 전 JOIN 에.
                size_t n = emitter_db_.emitter_count();
                for(size_t off = 0; off < n && off < UINT16_MAX; off += MAX_EMITTERS_PER_PKT)
                    send_emitter_list_page(nullptr, (uint16_t)off, MAX_EMITTERS_PER_PKT);
            }
        }
        return true;
    }

    // ── CHAT: 전역 브로드캐스트 (모든 방 JOIN + 다른 방 HOST) ────────
    // 보낸 JOIN 본인은 뺀다 — 소스 방 HOST 가 이 줄을 그대로 재방송하므로, 여기서도
    // 보내면 자기가 친 한 줄이 화면에 두 번 뜬다.
    if(bewe_type == BEWE_TYPE_CHAT){
        // 명령("/...")은 전역 방송하지 않는다. 전역으로 뿌리면 모든 기지의 HOST 가
        // 같은 명령을 각자 실행한다 — 기지가 4대면 /hist check 한 번에 4대가 대조를
        // 돌고 응답도 4줄 온다(실측). HOST 쪽 중복 가드는 프로세스 안 static 이라
        // "다른 HOST 가 각자 한 번씩" 은 못 막는다. JOIN 이 친 명령은 그 JOIN 이
        // 접속한 기지에서만 실행돼야 하므로, 명령은 소스 룸 안에서만 돌린다.
        // (전 기지에 방송돼야 하는 명령은 없다.)
        bool is_cmd = false;
        if(bewe_len >= BEWE_HDR_SIZE + sizeof(PktChat)){
            const auto* c = reinterpret_cast<const PktChat*>(bewe_pkt + BEWE_HDR_SIZE);
            is_cmd = (c->msg[0] == '/');
        }
        if(is_cmd) broadcast_room_chat(room.get(), je.get(), bewe_pkt, bewe_len);
        else       broadcast_global_chat(bewe_pkt, bewe_len, room.get(), je.get());
        return false;  // 소스 방 HOST에도 포워드
    }

    // ── Mission File Archive: JOIN→Central 조회/조작 ───────────
    // 응답은 je->enqueue_ctrl/file로 직접 전송. HOST 포워드 안 함 (Central 자체 처리).
    if(bewe_type == BEWE_TYPE_MISSION_FILE_LIST_REQ){
        handle_mission_file_list_req(room, je,
                                     bewe_pkt + BEWE_HDR_SIZE, bewe_len - BEWE_HDR_SIZE);
        return true;
    }
    if(bewe_type == BEWE_TYPE_MISSION_FILE_DL_REQ){
        handle_mission_file_dl_req(room, je,
                                   bewe_pkt + BEWE_HDR_SIZE, bewe_len - BEWE_HDR_SIZE);
        return true;
    }
    // v13.4 — 다른 station 의 미션 메타 조회 (MISSION_SYNC 는 room 스코프라 별도 경로).
    if(bewe_type == BEWE_TYPE_MISSION_SYNC_REQ){
        handle_mission_sync_req(room, je,
                                bewe_pkt + BEWE_HDR_SIZE, bewe_len - BEWE_HDR_SIZE);
        return true;
    }
    if(bewe_type == BEWE_TYPE_MISSION_FILE_DELETE){
        handle_mission_file_delete(room, je,
                                   bewe_pkt + BEWE_HDR_SIZE, bewe_len - BEWE_HDR_SIZE);
        return true;
    }
    if(bewe_type == BEWE_TYPE_MISSION_FILE_SET_NOTE){
        handle_mission_file_set_note(room, je,
                                     bewe_pkt + BEWE_HDR_SIZE, bewe_len - BEWE_HDR_SIZE);
        return true;
    }
    if(bewe_type == BEWE_TYPE_DB_SAVE_FROM_ARCHIVE){
        handle_db_save_from_archive(room, je,
                                    bewe_pkt + BEWE_HDR_SIZE, bewe_len - BEWE_HDR_SIZE);
        return true;
    }
    // JOIN → Central: PUSH_META/PUSH_DATA (LOCAL 우클릭 Upload).
    // HOST 측 push worker 와 transfer_id 풀이 다르도록 (HOST=1..127, JOIN=128..255) 클라가 alloc.
    // Central 측 mission_xfers 는 room 단위지만 키에 보낸 연결(conn_id)을 넣어 JOIN 끼리도 안 섞인다.
    if(bewe_type == BEWE_TYPE_MISSION_FILE_PUSH_META){
        handle_mission_file_push_meta(room,
                                      bewe_pkt + BEWE_HDR_SIZE, bewe_len - BEWE_HDR_SIZE, je->conn_id);
        return true;
    }
    if(bewe_type == BEWE_TYPE_MISSION_FILE_PUSH_DATA){
        handle_mission_file_push_data(room,
                                      bewe_pkt + BEWE_HDR_SIZE, bewe_len - BEWE_HDR_SIZE, je->conn_id);
        return true;
    }

    // ── MISSION_DELETE: Central archive 도 wipe (HOST에도 포워드해서 로컬 dir 정리) ─
    if(bewe_type == BEWE_TYPE_MISSION_DELETE &&
       bewe_len >= BEWE_HDR_SIZE + sizeof(PktMissionDelete)){
        const auto* d = reinterpret_cast<const PktMissionDelete*>(bewe_pkt + BEWE_HDR_SIZE);
        char code[9]={}; memcpy(code, d->code, 8); code[8]=0;
        // station은 HOST room의 info.station_name 사용 (한 HOST = 한 station 가정).
        archive_wipe_mission(room->info.station_name, d->year, code);
        return false;  // HOST에도 forward (로컬 dir 정리)
    }

    return false;
}

// ── BEWE 패킷 빌드 ──────────────────────────────────────────────────────
std::vector<uint8_t> CentralServer::make_bewe_packet(uint8_t type,
                                                     const void* payload, uint32_t plen){
    std::vector<uint8_t> pkt(BEWE_HDR_SIZE + plen);
    pkt[0]='B'; pkt[1]='E'; pkt[2]='W'; pkt[3]='E';
    pkt[4] = type;
    memcpy(pkt.data()+5, &plen, 4);
    if(plen > 0 && payload)
        memcpy(pkt.data()+BEWE_HDR_SIZE, payload, plen);
    return pkt;
}

// ── OPERATOR_LIST 빌드 + broadcast ───────────────────────────────────────
void CentralServer::build_and_broadcast_op_list(std::shared_ptr<HostRoom> room){
    uint8_t buf[1 + BEWE_MAX_OPERATORS * BEWE_OP_ENTRY_SIZE] = {};
    int count = 0;

    uint8_t* p = buf + 1;
    p[0] = 0;  // index=0 (HOST)
    p[1] = room->host_tier;
    // HOST 표시는 HOST 의 login_id 우선 (HOST_STATE 의 operator_login).
    // HOST_STATE 아직 미수신이면 fallback: host_name (station_name 으로 채워진 값).
    const char* host_label = room->host_name;
    {
        std::lock_guard<std::mutex> sk(room->state_mtx);
        if(room->has_state && room->state.operator_login[0])
            host_label = room->state.operator_login;
    }
    strncpy((char*)(p+2), host_label, 31);
    p += BEWE_OP_ENTRY_SIZE;
    count++;

    std::lock_guard<std::mutex> jlk(room->joins_mtx);
    for(auto& je : room->joins){
        if(!je->authed || !je->alive.load()) continue;
        if(count >= BEWE_MAX_OPERATORS) break;
        p[0] = je->op_index;
        p[1] = je->tier;
        strncpy((char*)(p+2), je->name, 31);
        p += BEWE_OP_ENTRY_SIZE;
        count++;
    }
    buf[0] = (uint8_t)count;

    uint32_t plen = 1 + count * BEWE_OP_ENTRY_SIZE;
    auto pkt = make_bewe_packet(BEWE_TYPE_OP_LIST, buf, plen);

    {
        std::lock_guard<std::mutex> clk(room->cache_mtx);
        room->cached_op_list = pkt;
    }

    // JOIN들에게 전송
    for(auto& je : room->joins){
        if(!je->alive.load() || je->fd < 0) continue;
        je->enqueue_ctrl(pkt.data(), pkt.size());
    }
    // HOST에게도 MUX broadcast (conn_id=0xFFFF)로 전송 → HOST UI 오퍼레이터 목록 갱신
    if(room->alive.load() && room->fd >= 0)
        enqueue_host_send(room, 0xFFFF, CentralMuxType::DATA, pkt.data(), pkt.size());
    printf("[Central] OP_LIST broadcast: %d operators room='%s'\n", count, room->station_id.c_str());
}

// ── 미션 아카이브 → DB 서버 내부 복사 ───────────────────────────────────
// 두 트리 모두 Central 디스크 위에 있으므로 JOIN 왕복(내려받았다 다시 올리기)이
// 필요 없다. 여기서는 파일을 읽어 그대로 쓰기만 한다 — 네트워크로 나가는 바이트가 없다.
void CentralServer::handle_db_save_from_archive(std::shared_ptr<HostRoom> room,
                                                std::shared_ptr<JoinEntry> requester,
                                                const uint8_t* payload, size_t plen){
    (void)requester;
    if(plen < sizeof(PktDbSaveFromArchive)) return;
    PktDbSaveFromArchive r{};
    memcpy(&r, payload, sizeof(r));
    r.key.station[63]      = '\0';
    r.key.code[7]          = '\0';
    r.key.filename[127]    = '\0';
    r.operator_name[31]    = '\0';

    if(!db_filename_safe(r.key.filename)){
        printf("[Central] DB_SAVE_FROM_ARCHIVE REJECT unsafe filename\n");
        return;
    }
    // archive_dir() 이 station/code/year/subdir 를 모두 검증한다 (빈 문자열 = 거부).
    std::string src_dir = archive_dir(r.key.station, r.key.year, r.key.code, r.key.subdir);
    if(src_dir.empty()){
        printf("[Central] DB_SAVE_FROM_ARCHIVE REJECT bad key station='%s' code='%s'\n",
               r.key.station, r.key.code);
        return;
    }
    std::string src = src_dir + "/" + r.key.filename;
    uint64_t src_sz = 0; time_t src_mt = 0;   // 압축 보관본이면 원본 크기
    if(!cold::stat_logical(src, src_sz, src_mt)){
        printf("[Central] DB_SAVE_FROM_ARCHIVE not found: %s\n", src.c_str());
        return;
    }

    db_ensure_dirs();
    const char* sub = db_subdir_for(r.key.filename);
    std::string dst = db_base_dir() + "/" + sub + "/" + r.key.filename;

    // 중복 판정: 같은 이름이 이미 있으면 크기를 비교한다. 같으면 같은 파일로 보고
    // 건너뛰고, 다르면 덮어쓴다 (db_unique_name 의 _2 접미사를 쓰지 않는다 —
    // 같은 아카이브 파일을 두 번 눌렀을 때 사본이 늘어나면 안 된다).
    uint64_t dst_sz = 0; time_t dst_mt = 0;
    if(cold::stat_logical(dst, dst_sz, dst_mt) && dst_sz == src_sz){
        printf("[Central] DB_SAVE_FROM_ARCHIVE already in DB (same size %.1fMB): %s\n",
               src_sz/1048576.0, r.key.filename);
        return;
    }

    cold::Reader fi;
    if(!fi.open(src)){
        printf("[Central] DB_SAVE_FROM_ARCHIVE open src failed: %s\n", src.c_str());
        return;
    }
    FILE* fo = fopen(dst.c_str(), "wb");
    if(!fo){
        printf("[Central] DB_SAVE_FROM_ARCHIVE open dst failed: %s\n", dst.c_str());
        return;
    }
    std::vector<uint8_t> buf(256*1024);
    uint64_t copied = 0;
    bool io_ok = true;
    for(;;){
        size_t n = fi.read(buf.data(), buf.size());
        if(n == 0) break;
        if(fwrite(buf.data(), 1, n, fo) != n){ io_ok = false; break; }
        copied += n;
    }
    if(fi.error() || copied != src_sz) io_ok = false;
    fi.close();
    fclose(fo);
    if(io_ok) unlink((dst + cold::ZST).c_str());   // 덮어쓴 이름의 옛 압축본 제거
    if(!io_ok){
        unlink(dst.c_str());
        printf("[Central] DB_SAVE_FROM_ARCHIVE write failed (disk full?): %s\n", dst.c_str());
        return;
    }

    // .info / .sigmf-meta 사이드카도 같이 옮긴다 — DB 목록이 Operator/Note 를
    // 이 파일에서 읽는다. 없으면 그냥 넘어간다.
    {
        std::string si = SigMF::sidecar_path(src);
        FILE* a = fopen(si.c_str(), "rb");
        if(a){
            FILE* b = fopen(SigMF::sidecar_path(dst).c_str(), "wb");
            if(b){
                char sb[4096]; size_t n;
                while((n = fread(sb, 1, sizeof(sb), a)) > 0) fwrite(sb, 1, n, b);
                fclose(b);
            }
            fclose(a);
        }
    }

    printf("[Central] DB_SAVE_FROM_ARCHIVE: %s/%s/%u/%s → DB/%s (%.1fMB) by '%s'\n",
           r.key.station, r.key.code, (unsigned)r.key.year, r.key.filename,
           sub, copied/1048576.0, r.operator_name);
    broadcast_db_list(room);
}

// ── DB_LIST broadcast ─────────────────────────────────────────────────────
void CentralServer::broadcast_db_list(std::shared_ptr<HostRoom> room, JoinEntry* only){
    // ~/BEWE/DataBase/{iq,audio,hist}/ 모두 스캔.
    // 1단계: (mtime, path) 만 수집 — sidecar 파싱은 목록에 실릴 상위 500개만 한다.
    std::string db_base = db_base_dir();

    struct Cand { time_t mtime; uint64_t size; std::string fp, fn; bool zst; };
    std::vector<Cand> cands;
    auto scan_dir = [&](const std::string& dir, const char* allow_ext1, const char* allow_ext2){
        DIR* top = opendir(dir.c_str());
        if(!top) return;
        struct dirent* de;
        while((de = readdir(top))){
            if(de->d_name[0]=='.') continue;
            std::string fn(de->d_name);
            // 압축 보관본(<원본>.zst): 원본 이름으로 싣는다. 평문이 아직 있으면 그쪽만.
            std::string logical;
            const bool zst = cold::strip_zst(fn, logical);
            if(zst){
                struct stat pst{};
                if(stat((dir + "/" + logical).c_str(), &pst) == 0) continue;
                fn = logical;
            }
            // 허용 확장자만 (.wav, .bewehist). .info 등 제외.
            auto ends_with = [&](const char* ext){
                size_t el = strlen(ext);
                return fn.size() >= el && fn.compare(fn.size()-el, el, ext) == 0;
            };
            bool ok = (allow_ext1 && ends_with(allow_ext1)) ||
                      (allow_ext2 && ends_with(allow_ext2));
            if(!ok) continue;
            std::string fp = dir + "/" + fn;      // 논리 경로 (sidecar 기준)
            struct stat st{};
            std::string real = zst ? fp + cold::ZST : fp;
            if(stat(real.c_str(),&st)!=0 || !S_ISREG(st.st_mode)) continue;
            cands.push_back({st.st_mtime, (uint64_t)st.st_size, std::move(fp), std::move(fn), zst});
        }
        closedir(top);
    };
    scan_dir(db_base + "/iq",    ".wav",      ".sigmf-data");
    scan_dir(db_base + "/audio", ".wav",      nullptr);
    scan_dir(db_base + "/hist",  ".bewehist", ".wav");
    // mtime 내림차순 상위 500 — 나머지는 정렬조차 불필요
    uint16_t cnt = (uint16_t)std::min(cands.size(), (size_t)500);
    auto newer = [](const Cand& a, const Cand& b){ return a.mtime > b.mtime; };
    if(cands.size() > cnt){
        std::partial_sort(cands.begin(), cands.begin()+cnt, cands.end(), newer);
        cands.resize(cnt);
    } else {
        std::sort(cands.begin(), cands.end(), newer);
    }
    // BEWE 패킷 빌드 — 중간 버퍼 없이 bewe 에 직접, sidecar 는 여기서만 읽는다
    size_t payload_sz = sizeof(PktDbList) + cnt * sizeof(DbFileEntry);
    std::vector<uint8_t> bewe(9 + payload_sz, 0);
    memcpy(bewe.data(), "BEWE", 4);
    bewe[4] = BEWE_TYPE_DB_LIST;
    uint32_t plen = (uint32_t)payload_sz;
    memcpy(bewe.data()+5, &plen, 4);
    auto* hdr = reinterpret_cast<PktDbList*>(bewe.data() + 9);
    hdr->count = cnt;
    auto* dst = reinterpret_cast<DbFileEntry*>(bewe.data() + 9 + sizeof(PktDbList));
    for(uint16_t i = 0; i < cnt; i++){
        DbFileEntry& e = dst[i];
        strncpy(e.filename, cands[i].fn.c_str(), 127);
        e.size_bytes = cands[i].size;
        uint64_t lsz = 0;
        if(cands[i].zst && cold::zst_content_size(cands[i].fp + cold::ZST, lsz)) e.size_bytes = lsz;
        FILE* fi = fopen(SigMF::sidecar_path(cands[i].fp).c_str(), "r");
        if(fi){
            size_t n = fread(e.info_data, 1, sizeof(e.info_data)-1, fi);
            e.info_data[n] = '\0';
            fclose(fi);
            // .sigmf-meta (JSON): "bewe:operator": "<val>"  — IQ
            const char* jp = strstr(e.info_data, "\"bewe:operator\"");
            if(jp){
                const char* c = strchr(jp + 15, ':');           // 키 뒤 콜론
                const char* q1 = c ? strchr(c, '"') : nullptr;  // 값 여는 따옴표
                const char* q2 = q1 ? strchr(q1 + 1, '"') : nullptr;
                if(q2 && q2 > q1 + 1){
                    size_t len = (size_t)(q2 - q1 - 1);
                    if(len > 31) len = 31;
                    strncpy(e.operator_name, q1 + 1, len);
                }
            }
            // .info (plain): "Operator: <val>"  — DEMOD/legacy
            if(!e.operator_name[0]){
                const char* p = e.info_data;
                while(p && *p){
                    char k[64]={},val[128]={};
                    if(sscanf(p,"%63[^:]: %127[^\n]",k,val)>=2){
                        if(strcmp(k,"Operator")==0){ strncpy(e.operator_name,val,31); break; }
                    }
                    const char* nl = strchr(p,'\n');
                    if(!nl) break;
                    p = nl + 1;
                }
            }
        }
    }

    // only 지정 (신규 JOIN auth): 그 JOIN 에만 전송 — HOST/타 JOIN 은 동일 목록을
    // 이미 보유하므로 596KB 재전송이 낭비다 (각 수신자가 갖는 최종 내용은 동일).
    if(only){
        only->enqueue_ctrl(bewe.data(), bewe.size());
        printf("[Central] DB_LIST to conn_id=%u: %u files\n", only->conn_id, cnt);
        return;
    }

    // HOST에 전송
    enqueue_host_send(room, 0xFFFF, CentralMuxType::DATA, bewe.data(), (uint32_t)bewe.size());

    // 모든 JOIN에 전송 (버퍼 1회 생성 공유)
    {
        auto bp = JoinEntry::make_pkt(bewe.data(), bewe.size());
        std::lock_guard<std::mutex> jlk(room->joins_mtx);
        for(auto& je : room->joins){
            if(!je->alive.load() || je->fd < 0 || !je->authed) continue;
            je->enqueue_ctrl(bp);
        }
    }

    printf("[Central] DB_LIST broadcast: %u files\n", cnt);
}

// ── Module control plane ────────────────────────────────────────────────
// 일 단위 저장 (Central 집계본): ~/BEWE/modules/<mod>/<mod>_YYYYMMDD.dat
// 레코드 = u32 len + (MpData + 모듈 payload)
static std::string module_store_today(const char* mod){
    const char* home = getenv("HOME");
    std::string dir = std::string(home?home:".") + "/BEWE/modules/" + mod;
    std::string p;
    for(char c : dir){ p += c; if(c=='/' && p.size()>1) mkdir(p.c_str(), 0755); }
    mkdir(dir.c_str(), 0755);
    time_t t = time(nullptr) + 9*3600;   // KST
    struct tm tmv; gmtime_r(&t, &tmv);
    char f[64]; snprintf(f, sizeof(f), "/%s_%04d%02d%02d.dat",
                         mod, tmv.tm_year+1900, tmv.tm_mon+1, tmv.tm_mday);
    return dir + f;
}

// 아카이브 저장: ~/BEWE/modules/<mod>/archive/<YYYYMMDD>/<기지>.jsonl (기지별·날짜별)
static std::string module_archive_dir(const char* mod, const char* date8){
    const char* home = getenv("HOME");
    std::string dir = std::string(home?home:".") + "/BEWE/modules/" + mod + "/archive";
    std::string p;
    for(char c : dir){ p += c; if(c=='/' && p.size()>1) mkdir(p.c_str(), 0755); }
    mkdir(dir.c_str(), 0755);
    dir += "/"; dir += date8;
    mkdir(dir.c_str(), 0755);
    return dir;
}
// "YYYYMMDD" 검증 (JOIN/HOST 공급 문자열 — 경로 주입 방지)
static bool valid_date8(const char* d){
    for(int i=0;i<8;i++) if(d[i]<'0'||d[i]>'9') return false;
    // 정확히 8자 종료 강제 — `|| true` 로 무력화돼 있던 검사 복원 (8자 뒤 임의
    // 문자열이 경로에 그대로 붙는 주입 창구였다)
    return d[8]==0;
}
// station_id ("DGS-2_DGS-2") → 표시명 ("DGS-2"). 경로주입 방어: 파일명이 되므로
// 영숫자/'-'/'_' 만 허용 ('/'·'.'·기타 → '_' 치환). '_' 는 station_id 구분자라 첫 토큰만 취함.
static void arch_station_disp(const std::string& sid, char* out, size_t cap){
    size_t o=0;
    for(char c : sid){
        if(c=='_'||o+1>=cap) break;                       // 구분자 전까지
        bool ok = (c>='0'&&c<='9')||(c>='A'&&c<='Z')||(c>='a'&&c<='z')||c=='-';
        out[o++] = ok ? c : '_';                          // 위험문자(/ . 등) 무해화
    }
    if(o==0 && cap>6){ memcpy(out,"LOCAL",6); return; }
    out[o]=0;
}

// ── 통화 녹음(Opus) 영구 보관: ~/BEWE/modules/<mod>/<YYYY-MM-DD>/<기지>/<파일> ──
// 일자 폴더는 KST. 지우지 않는다 (보관기간 없음 — 사용자 지시 2026-10-16).
// 아카이브 meta.station (파일 소유 기지) → 표시명. 비면 접속 룸의 기지명.
static void arch_meta_station(const char (&ms)[24], const std::string& room_sid, char* out, size_t cap){
    char s[25]={}; memcpy(s, ms, 24);
    arch_station_disp(s[0] ? std::string(s) : room_sid, out, cap);
}

static std::string rec_dir_for(const char* mod, const char* date8, const char* stn, bool create){
    const char* home = getenv("HOME");
    std::string dir = std::string(home?home:".") + "/BEWE/modules/" + mod;
    char dd[11]; snprintf(dd, sizeof(dd), "%.4s-%.2s-%.2s", date8, date8+4, date8+6);
    std::string full = dir + "/" + dd + "/" + stn;
    if(create){
        std::string p;
        for(char c : full){ p += c; if(c=='/' && p.size()>1) mkdir(p.c_str(), 0755); }
        mkdir(full.c_str(), 0755);
    }
    return full;
}
// rec_id(epoch ms, UTC) → KST "YYYYMMDD"
static void kst_date8_from_ms(uint64_t ms, char out[9]){
    time_t t = (time_t)(ms/1000) + 9*3600; struct tm tv; gmtime_r(&t, &tv);
    snprintf(out, 9, "%04d%02d%02d", tv.tm_year+1900, tv.tm_mon+1, tv.tm_mday);
}
// 묶음 안 파일명 검증: 경로 주입 방어 (영숫자 . _ - 만, 점으로 시작 금지, .opus/.wav 만)
static bool safe_rec_name(const std::string& n){
    if(n.empty() || n.size()>120 || n[0]=='.') return false;
    for(char c : n){
        bool ok = (c>='0'&&c<='9')||(c>='A'&&c<='Z')||(c>='a'&&c<='z')||c=='.'||c=='_'||c=='-';
        if(!ok) return false;
    }
    auto ends = [&](const char* e){ size_t l=strlen(e); return n.size()>l && n.compare(n.size()-l,l,e)==0; };
    return ends(".opus") || ends(".wav");
}
// Central→HOST: 저장 완료 확인. HOST 는 이 확인을 받은 뒤에만 로컬 파일을 지운다.
static void send_arch_ack(std::shared_ptr<HostRoom>& room, const char* mod, const char* date8,
                          uint8_t what, bool ok, uint32_t count, uint32_t bytes){
    MpArchAck a{}; memcpy(a.date, date8, 8); a.what=what; a.ok=ok?1:0; a.count=count; a.bytes=bytes;
    std::vector<uint8_t> body(sizeof(PktModulePipe)+sizeof(a));
    auto* mh = reinterpret_cast<PktModulePipe*>(body.data());
    memset(mh, 0, sizeof(*mh)); strncpy(mh->mod_id, mod, 8);
    mh->kind = BEWE_MK_ARCH_ACK; mh->data_len = sizeof(a);
    memcpy(body.data()+sizeof(PktModulePipe), &a, sizeof(a));
    auto pkt = make_packet(PacketType::MODULE_PIPE, body.data(), (uint32_t)body.size());
    enqueue_host_send(room, 0xFFFF, CentralMuxType::DATA, pkt.data(), (uint32_t)pkt.size());
}

// 일 단위 .dat 에 레코드 1건 append. 레코드마다 mkdir 체인 + open/close 하지 않도록
// (모듈, KST 날짜)별 FILE* 를 캐시하고 날짜가 바뀌면 다시 연다. fflush 는 매 레코드 —
// RECV 히스토리(module_read_today)가 방금 방송된 레코드를 빠뜨리지 않게.
// 호출 스레드: host_mux_loop(BEWE_MK_DATA) + watchdog(dedup_flush) → 뮤텍스.
static void module_store_append(const char* mod, const void* rec, uint32_t rl){
    struct Ent { long day = -1; FILE* f = nullptr; };
    static std::mutex mtx;
    static std::map<std::string, Ent> ents;
    const long day = (long)((time(nullptr) + 9*3600) / 86400);   // KST 일
    std::lock_guard<std::mutex> lk(mtx);
    Ent& e = ents[mod];
    if(!e.f || e.day != day){
        if(e.f) fclose(e.f);
        e.f = fopen(module_store_today(mod).c_str(), "ab");
        e.day = day;
        if(!e.f) return;
    }
    fwrite(&rl, 4, 1, e.f); fwrite(rec, 1, rl, e.f); fflush(e.f);
}

// 오늘 .dat 전체를 out 으로 읽기
static bool module_read_today(const char* mod, std::string& out){
    return cold::read_all(module_store_today(mod), out);
}

// ── AIS 온디맨드 스트림 빌더 (Central) ───────────────────────────────────────
// 저장 .dat 레코드 = u32 len + (MpData + AisWireMsg). 아래 빌더는 재직렬화하여 항상
// 현행 AisWireMsg 포맷으로 출력. 길이가 다른 레코드도 min(plen,sizeof) 로 읽는다
// (짧으면 나머지 0, 길면 꼬리 무시 — 앞 필드 오프셋은 불변).
namespace {
struct AisRB { std::array<uint8_t, sizeof(MpData)> md; AisWireMsg w; };

// 저장 레코드 → (MpData 24B, AisWireMsg). rl<MpData 면 false.
inline bool ais_parse(const uint8_t* rec, uint32_t rl, AisRB& rb){
    if(rl < sizeof(MpData)) return false;
    memcpy(rb.md.data(), rec, sizeof(MpData));
    memset(&rb.w, 0, sizeof(rb.w));
    size_t plen = rl - sizeof(MpData);
    memcpy(&rb.w, rec + sizeof(MpData), std::min(plen, sizeof(AisWireMsg)));
    return true;
}
inline void ais_emit(std::string& out, const AisRB& rb){
    uint32_t rl = (uint32_t)(sizeof(MpData) + sizeof(AisWireMsg));
    out.append((const char*)&rl, 4);
    out.append((const char*)rb.md.data(), sizeof(MpData));
    out.append((const char*)&rb.w, sizeof(AisWireMsg));
}
template<class F> void ais_foreach(const std::string& body, F&& fn){
    size_t off = 0;
    while(off + 4 <= body.size()){
        uint32_t rl; memcpy(&rl, body.data()+off, 4); off += 4;
        if(off + rl > body.size()) break;
        AisRB rb;
        if(ais_parse((const uint8_t*)body.data()+off, rl, rb) && rb.w.mmsi) fn(rb);
        off += rl;
    }
}

// 구독 요약: MMSI 당 [최초 + 최신위치 + 최신정적(name) + 최근10분 구간 전부], 중복 t_ms 제거.
// 최초 레코드에 rx_cnt=실제누계 실어보냄 (표 Cnt 권위값).
std::string ais_build_summary(const std::string& body){
    int64_t cutoff = (int64_t)time(nullptr)*1000 - 10LL*60*1000;   // now-10min (KST 무관, epoch)
    struct Agg {
        std::map<int64_t, AisRB> win;                 // 최근10분 (t_ms 중복제거·시간순)
        AisRB first, lastPos, lastStatic;
        int64_t firstT=INT64_MAX, lastPosT=-1, lastStaticT=-1;
        uint32_t cnt=0;
        bool has_first=false, has_pos=false, has_static=false;
    };
    std::map<uint32_t, Agg> per;
    ais_foreach(body, [&](const AisRB& rb){
        Agg& a = per[rb.w.mmsi]; a.cnt++;
        int64_t t = rb.w.t_ms;
        if(t < a.firstT){ a.firstT=t; a.first=rb; a.has_first=true; }
        if(rb.w.has_pos && t > a.lastPosT){ a.lastPosT=t; a.lastPos=rb; a.has_pos=true; }
        if(rb.w.name[0] && t > a.lastStaticT){ a.lastStaticT=t; a.lastStatic=rb; a.has_static=true; }
        if(t >= cutoff) a.win[t] = rb;
    });
    std::string out;
    for(auto& kv : per){
        Agg& a = kv.second;
        std::map<int64_t, AisRB> em = a.win;
        if(a.has_first)  em.emplace(a.firstT, a.first);       // 창에 같은 t 있으면 그대로 (동일)
        if(a.has_pos)    em.emplace(a.lastPosT, a.lastPos);
        if(a.has_static) em.emplace(a.lastStaticT, a.lastStatic);
        if(!em.empty()) em.begin()->second.w.rx_cnt = a.cnt;  // 최초(최소 t)에 실제 누계
        for(auto& e : em) ais_emit(out, e.second);
    }
    return out;
}

// 단일 MMSI 전체 이력 (활성화 온디맨드): 그 배 레코드 전부 시간순(파일순=시간순).
std::string ais_build_vessel(const std::string& body, uint32_t key){
    std::string out;
    ais_foreach(body, [&](const AisRB& rb){ if(rb.w.mmsi==key) ais_emit(out, rb); });
    return out;
}
} // anonymous

void CentralServer::broadcast_module_pkt_all(const uint8_t* bewe_pkt, size_t bewe_len,
                                             const char* sub_mod){
    JoinEntry::PktBuf bp;   // 첫 대상에서 1회 생성 — 전 구독자 큐가 공유 (구독자당 딥카피 제거)
    std::lock_guard<std::mutex> rlk(rooms_mtx_);
    for(auto& r : rooms_){
        if(!r->alive.load()) continue;
        std::lock_guard<std::mutex> jlk(r->joins_mtx);
        for(auto& je : r->joins){
            if(!je->authed || !je->alive.load() || je->fd < 0) continue;
            if(sub_mod){
                std::lock_guard<std::mutex> mlk(je->mod_recv_mtx);
                if(!je->mod_recv.count(sub_mod)) continue;
            }
            if(!bp) bp = JoinEntry::make_pkt(bewe_pkt, bewe_len);
            je->enqueue_ctrl(bp);
        }
    }
}

// ── 기지 간 중복 판정 (BEWE_MK_DDATA) ──────────────────────────────────
static bool dedup_same(const MpDData& a, const MpDData& b){
    if(a.key != b.key) return false;
    double tol = std::max(a.tol_hz, b.tol_hz);
    int64_t win = std::max(a.win_ms, b.win_ms);
    return std::fabs(a.f_hz - b.f_hz) <= tol && std::llabs(a.t_ms - b.t_ms) <= win;
}
void CentralServer::dedup_send_drop(const std::string& station, const char* mod, uint64_t ref){
    auto room = find_room(station);
    if(!room) return;
    MpDrop dr{}; strncpy(dr.station, station.c_str(), sizeof(dr.station)-1); dr.ref = ref;
    std::vector<uint8_t> body(sizeof(PktModulePipe)+sizeof(dr));
    auto* mh = reinterpret_cast<PktModulePipe*>(body.data());
    memset(mh, 0, sizeof(*mh)); strncpy(mh->mod_id, mod, 8);
    mh->kind = BEWE_MK_DROP; mh->data_len = sizeof(dr);
    memcpy(body.data()+sizeof(PktModulePipe), &dr, sizeof(dr));
    auto pkt = make_packet(PacketType::MODULE_PIPE, body.data(), (uint32_t)body.size());
    enqueue_host_send(room, 0xFFFF, CentralMuxType::DATA, pkt.data(), (uint32_t)pkt.size());
}
void CentralServer::dedup_in(const char* mod, const uint8_t* d, uint32_t n){
    MpDData h; memcpy(&h, d, sizeof(h));
    std::string stn(h.station, strnlen(h.station, sizeof(h.station)));
    DedupEnt e; e.mod = mod; e.station = stn; e.h = h;
    e.body.resize(sizeof(MpData) + (n - sizeof(MpDData)));
    memset(e.body.data(), 0, sizeof(MpData));
    memcpy(e.body.data(), h.station, sizeof(MpData::station));
    memcpy(e.body.data()+sizeof(MpData), d+sizeof(MpDData), n-sizeof(MpDData));
    auto now = std::chrono::steady_clock::now();
    e.due = now + std::chrono::milliseconds(std::min<uint32_t>(h.hold_ms, 30000));
    std::string drop_stn; uint64_t drop_ref = 0;
    {
        std::lock_guard<std::mutex> lk(dedup_mtx_);
        bool done = false;
        for(auto& p : dedup_pend_){
            if(p.mod != e.mod || p.station == stn || !dedup_same(p.h, h)) continue;
            if(h.score > p.h.score){            // 새 건 승 → 보류 중이던 쪽을 버림 (마감은 먼저 온 쪽 기준 유지)
                drop_stn = p.station; drop_ref = p.h.ref;
                e.due = p.due; p = std::move(e);
            } else { drop_stn = stn; drop_ref = h.ref; }
            done = true; break;
        }
        if(!done) for(auto& w : dedup_done_){   // 이미 판정·저장된 같은 건에 늦게 도착
            if(w.mod != e.mod || w.station == stn || !dedup_same(w.h, h)) continue;
            if(h.score <= w.h.score){ drop_stn = stn; drop_ref = h.ref; done = true; }
            break;                               // 더 좋으면 회수할 수 없으니 같이 남긴다
        }
        if(!done) dedup_pend_.push_back(std::move(e));
    }
    if(!drop_stn.empty()){
        printf("[DEDUP] %s drop %s ref=%llu\n", mod, drop_stn.c_str(), (unsigned long long)drop_ref);
        dedup_send_drop(drop_stn, mod, drop_ref);
    }
}
void CentralServer::dedup_flush(){
    auto now = std::chrono::steady_clock::now();
    std::vector<DedupEnt> out;
    {
        std::lock_guard<std::mutex> lk(dedup_mtx_);
        for(size_t i=0;i<dedup_pend_.size();){
            if(dedup_pend_[i].due <= now){
                auto& p = dedup_pend_[i];
                dedup_done_.push_back({p.mod, p.station, p.h, now + std::chrono::seconds(30)});
                out.push_back(std::move(p));
                dedup_pend_.erase(dedup_pend_.begin()+i);
            } else i++;
        }
        while(!dedup_done_.empty() && dedup_done_.front().until <= now) dedup_done_.pop_front();
    }
    for(auto& e : out){                         // 승자 → 종전 DATA 와 똑같이 저장 + 구독자 팬아웃
        module_store_append(e.mod.c_str(), e.body.data(), (uint32_t)e.body.size());
        std::vector<uint8_t> body(sizeof(PktModulePipe)+e.body.size());
        auto* mh = reinterpret_cast<PktModulePipe*>(body.data());
        memset(mh, 0, sizeof(*mh)); strncpy(mh->mod_id, e.mod.c_str(), 8);
        mh->kind = BEWE_MK_DATA; mh->data_len = (uint32_t)e.body.size();
        memcpy(body.data()+sizeof(PktModulePipe), e.body.data(), e.body.size());
        auto pkt = make_packet(PacketType::MODULE_PIPE, body.data(), (uint32_t)body.size());
        broadcast_module_pkt_all(pkt.data(), pkt.size(), e.mod.c_str());
    }
}

void CentralServer::handle_host_module_pipe(std::shared_ptr<HostRoom> room,
                                            const uint8_t* bewe_pkt, size_t bewe_len){
    if(bewe_len < BEWE_HDR_SIZE + sizeof(PktModulePipe)) return;
    const uint8_t* pl = bewe_pkt + BEWE_HDR_SIZE;
    auto* h = reinterpret_cast<const PktModulePipe*>(pl);
    if(BEWE_HDR_SIZE + sizeof(PktModulePipe) + h->data_len > bewe_len) return;
    char mod[9]={}; memcpy(mod, h->mod_id, 8);
    const uint8_t* d = pl + sizeof(PktModulePipe);

    if(h->kind == BEWE_MK_STATE && h->data_len >= sizeof(MpState)){
        auto* st = reinterpret_cast<const MpState*>(d);
        { std::lock_guard<std::mutex> clk(room->cache_mtx); room->mod_mask[mod] = st->mask; }
        broadcast_module_pkt_all(bewe_pkt, bewe_len, nullptr);   // 상태는 전 JOIN
        return;
    }
    if(h->kind == BEWE_MK_DATA && h->data_len >= sizeof(MpData)){
        module_store_append(mod, d, h->data_len);
        broadcast_module_pkt_all(bewe_pkt, bewe_len, mod);       // 데이터는 구독자만
        return;
    }
    if(h->kind == BEWE_MK_DDATA && h->data_len >= sizeof(MpDData)){
        dedup_in(mod, d, h->data_len);
        return;
    }
    if(h->kind == BEWE_MK_REC_DATA){                              // 녹음 WAV 청크 → 요청한 JOIN 에게만 (저장 안 함)
        if(h->data_len < sizeof(MpRecData)) return;
        auto* rd = reinterpret_cast<const MpRecData*>(d);
        const bool first = (rd->offset == 0);
        const bool last  = (rd->total == 0 || (uint64_t)rd->offset + rd->n >= rd->total);
        std::vector<std::shared_ptr<JoinEntry>> to;
        {
            std::lock_guard<std::mutex> lk(rec_req_mtx_);
            auto it = rec_req_.find({room->station_id, rd->rec_id});
            if(it == rec_req_.end()) return;
            auto& ents = it->second;
            for(auto& e : ents){
                if(first) e.started = true;
                if(!e.started) continue;
                if(auto j = e.je.lock()) to.push_back(std::move(j));
            }
            if(last){
                ents.erase(std::remove_if(ents.begin(), ents.end(),
                               [](const RecReqEnt& e){ return e.started; }), ents.end());
                if(ents.empty()) rec_req_.erase(it);
            }
        }
        if(to.empty()) return;
        auto bp = JoinEntry::make_pkt(bewe_pkt, bewe_len);
        const auto dl = std::chrono::steady_clock::now() + std::chrono::seconds(JoinEntry::FILE_PKT_BUDGET_SEC);
        for(auto& j : to)                                         // joins_mtx 밖 — enqueue_file 은 BLOCK 가능
            if(j->authed && j->alive.load()) j->enqueue_file(bp, dl);   // 전 타깃 공유 한도
        return;
    }
    // ── HOST 전일 JSONL 아카이브 push (00시 롤오버) → 기지별/날짜별 파일 저장 ──
    if(h->kind == BEWE_MK_ARCH_META && h->data_len >= sizeof(MpArchMeta)){
        auto* am = reinterpret_cast<const MpArchMeta*>(d);
        char date8[9]={}; memcpy(date8, am->date, 8);
        if(!valid_date8(date8)) return;
        auto& rx = room->arch_rx[mod];
        rx = HostRoom::ArchRx{};                    // 이전 미완 수신 폐기
        memcpy(rx.date, date8, 9);
        arch_meta_station(am->station, room->station_id, rx.stn, sizeof(rx.stn));
        rx.total = am->total_bytes; rx.raw = am->raw_bytes;
        if(rx.total > 256u*1024*1024) return;       // 폭주 방어 (256MB 상한)
        rx.buf.reserve(rx.total); rx.active = true;
        return;
    }
    if(h->kind == BEWE_MK_ARCH_CHUNK){
        auto it = room->arch_rx.find(mod);
        if(it==room->arch_rx.end() || !it->second.active) return;
        auto& rx = it->second;
        if(rx.buf.size() + h->data_len > rx.total){ rx.active=false; rx.buf.clear(); return; }
        rx.buf.append((const char*)d, h->data_len);
        return;
    }
    if(h->kind == BEWE_MK_ARCH_DONE){
        auto it = room->arch_rx.find(mod);
        if(it==room->arch_rx.end() || !it->second.active) return;
        auto& rx = it->second;
        rx.active = false;
        std::string body; body.swap(rx.buf);
        if(rx.raw > 0 && !body.empty()){            // zlib 해제
            std::string out; out.resize(rx.raw);
            uLongf dlen = rx.raw;
            if(uncompress((Bytef*)out.data(), &dlen, (const Bytef*)body.data(),
                          (uLong)body.size())==Z_OK && dlen==rx.raw) body.swap(out);
            else { printf("[ARCH] %s %s: inflate 실패 — 폐기\n", mod, rx.date); return; }
        }
        const char* stn = rx.stn;
        std::string path = module_archive_dir(mod, rx.date) + "/" + stn + ".jsonl";
        FILE* f = fopen(path.c_str(), "wb");        // 재push = 교체
        if(f){ size_t wr = fwrite(body.data(),1,body.size(),f); bool ok = (fclose(f)==0) && wr==body.size();
               if(ok) unlink((path + cold::ZST).c_str());   // 교체된 옛 압축본 제거
               printf("[ARCH] %s %s %s: %zu bytes 저장\n", mod, rx.date, stn, body.size());
               send_arch_ack(room, mod, rx.date, 0, ok, 1, (uint32_t)body.size()); }
        return;
    }
    // ── HOST 하루치 통화 녹음(Opus) 묶음 push → 날짜/기지 폴더에 풀어 저장 → ACK ──
    if(h->kind == BEWE_MK_RARCH_META && h->data_len >= sizeof(MpRArchMeta)){
        auto* am = reinterpret_cast<const MpRArchMeta*>(d);
        char date8[9]={}; memcpy(date8, am->date, 8);
        if(!valid_date8(date8)) return;
        auto& rx = room->rarch_rx[mod];
        rx = HostRoom::RArchRx{};
        memcpy(rx.date, date8, 9);
        arch_meta_station(am->station, room->station_id, rx.stn, sizeof(rx.stn));
        rx.total = am->total_bytes; rx.count = am->count;
        if(rx.total > 256u*1024*1024 || rx.total < 8) return;   // 폭주 방어
        rx.buf.reserve(rx.total); rx.active = true;
        return;
    }
    if(h->kind == BEWE_MK_RARCH_CHUNK){
        auto it = room->rarch_rx.find(mod);
        if(it==room->rarch_rx.end() || !it->second.active) return;
        auto& rx = it->second;
        if(rx.buf.size() + h->data_len > rx.total){ rx.active=false; rx.buf.clear(); return; }
        rx.buf.append((const char*)d, h->data_len);
        return;
    }
    if(h->kind == BEWE_MK_RARCH_DONE){
        auto it = room->rarch_rx.find(mod);
        if(it==room->rarch_rx.end() || !it->second.active) return;
        auto& rx = it->second;
        rx.active = false;
        std::string body; body.swap(rx.buf);
        const char* stn = rx.stn;
        uint32_t saved = 0; uint64_t bytes = 0; bool ok = false;
        if(body.size() == rx.total && body.size() >= 8 && memcmp(body.data(), "BRA1", 4)==0){
            uint32_t cnt; memcpy(&cnt, body.data()+4, 4);
            std::string dir = rec_dir_for(mod, rx.date, stn, true);
            size_t pos = 8; bool bad = false;
            for(uint32_t i=0; i<cnt && !bad; i++){
                if(pos+1 > body.size()){ bad=true; break; }
                size_t nl = (uint8_t)body[pos++];
                if(pos+nl+4 > body.size()){ bad=true; break; }
                std::string name(body.data()+pos, nl); pos += nl;
                uint32_t sz; memcpy(&sz, body.data()+pos, 4); pos += 4;
                if(pos+sz > body.size() || sz > 8u*1024*1024 || !safe_rec_name(name)){ bad=true; break; }
                std::string fp = dir + "/" + name, tmp = fp + ".tmp";
                FILE* f = fopen(tmp.c_str(), "wb");
                if(!f){ bad=true; break; }
                size_t wr = fwrite(body.data()+pos, 1, sz, f);
                bool cok = (fclose(f)==0) && wr==sz;
                if(!cok || rename(tmp.c_str(), fp.c_str())!=0){ ::remove(tmp.c_str()); bad=true; break; }
                pos += sz; saved++; bytes += sz;
            }
            ok = !bad && saved==cnt && cnt==rx.count;
        }
        printf("[RARCH] %s %s %s: %u files %llu bytes %s\n", mod, rx.date, stn, saved,
               (unsigned long long)bytes, ok ? "저장" : "실패");
        send_arch_ack(room, mod, rx.date, 1, ok, saved, (uint32_t)std::min<uint64_t>(bytes, 0xFFFFFFFFu));
        return;
    }
}

void CentralServer::handle_join_module_pipe(std::shared_ptr<JoinEntry> je,
                                            const uint8_t* bewe_pkt, size_t bewe_len){
    if(bewe_len < BEWE_HDR_SIZE + sizeof(PktModulePipe)) return;
    const uint8_t* pl = bewe_pkt + BEWE_HDR_SIZE;
    auto* h = reinterpret_cast<const PktModulePipe*>(pl);
    if(BEWE_HDR_SIZE + sizeof(PktModulePipe) + h->data_len > bewe_len) return;
    char mod[9]={}; memcpy(mod, h->mod_id, 8);
    const uint8_t* d = pl + sizeof(PktModulePipe);

    auto make_mp = [&](uint8_t kind, const void* data, size_t n){
        std::vector<uint8_t> body(sizeof(PktModulePipe) + n);
        auto* mh = reinterpret_cast<PktModulePipe*>(body.data());
        memset(mh, 0, sizeof(*mh));
        memcpy(mh->mod_id, mod, 8); mh->kind = kind; mh->data_len = (uint32_t)n;
        if(n) memcpy(body.data()+sizeof(PktModulePipe), data, n);
        return make_packet(PacketType::MODULE_PIPE, body.data(), (uint32_t)body.size());
    };

    // 이력 스트림 전송 (unicast): body → [zlib] → HIST_META(stream_kind,req_id)/CHUNK*/DONE
    auto send_hist_stream = [&](const std::string& body, uint32_t stream_kind, uint32_t req_id){
        std::string wire = body; uint32_t raw_bytes = 0;
        if(!body.empty()){
            uLongf bound = compressBound((uLong)body.size());
            std::string z; z.resize(bound);
            if(compress2((Bytef*)z.data(), &bound, (const Bytef*)body.data(),
                         (uLong)body.size(), Z_BEST_SPEED) == Z_OK && bound < body.size()){
                z.resize(bound); wire.swap(z); raw_bytes = (uint32_t)body.size();
            }
        }
        // 대용량 스트림은 file 큐로 (한도 있음·오디오/FFT 뒤). META/CHUNK/DONE 셋 다 같은 큐라
        // 순서 유지. 이 JOIN 의 join_loop 스레드에서 돌아 BLOCK 돼도 다른 JOIN·HOST 무관.
        MpHistMeta meta{ (uint32_t)wire.size(), raw_bytes, stream_kind, req_id };
        auto mp = make_mp(BEWE_MK_HIST_META, &meta, sizeof(meta));
        je->enqueue_file(mp.data(), mp.size());
        constexpr size_t CHUNK = 8192;
        for(size_t off=0; off<wire.size() && je->alive.load(); off+=CHUNK){
            size_t len = std::min(CHUNK, wire.size()-off);
            auto cp = make_mp(BEWE_MK_HIST_CHUNK, wire.data()+off, len);
            je->enqueue_file(cp.data(), cp.size());
        }
        auto dp = make_mp(BEWE_MK_HIST_DONE, nullptr, 0);
        je->enqueue_file(dp.data(), dp.size());
    };

    if(h->kind == BEWE_MK_VHIST_REQ && h->data_len >= sizeof(MpVHistReq)){
        // 단일 대상(AIS=MMSI) 오늘 전체 이력 온디맨드 → stream_kind=1
        uint32_t key = reinterpret_cast<const MpVHistReq*>(d)->key;
        std::string raw; module_read_today(mod, raw);
        std::string body = (strcmp(mod,"ais")==0) ? ais_build_vessel(raw, key) : std::string();
        send_hist_stream(body, 1, 0);
        return;
    }

    if(h->kind == BEWE_MK_HLIST_REQ){
        // 아카이브 보유 날짜 목록: archive/ 하위 YYYYMMDD 디렉토리 스캔 (최신순, 최대 64)
        const char* home = getenv("HOME");
        std::string base = std::string(home?home:".") + "/BEWE/modules/" + mod + "/archive";
        std::vector<MpHistDate> list;
        DIR* dp = opendir(base.c_str());
        if(dp){
            struct dirent* de;
            while((de = readdir(dp))){
                if(strlen(de->d_name)!=8 || !valid_date8(de->d_name)) continue;
                std::string ddir = base + "/" + de->d_name;
                uint64_t bytes=0; int nst=0;
                DIR* d2 = opendir(ddir.c_str());
                if(!d2) continue;
                struct dirent* fe;
                while((fe = readdir(d2))){
                    if(fe->d_name[0]=='.') continue;
                    std::string nm = fe->d_name, logical;
                    const bool zst = cold::strip_zst(nm, logical);
                    if(zst){
                        struct stat pst{};
                        if(stat((ddir+"/"+logical).c_str(), &pst)==0) continue;   // 평문이 정본
                        nm = logical;
                    }
                    size_t l = nm.size();
                    if(l<7 || nm.compare(l-6, 6, ".jsonl")) continue;
                    uint64_t sz = 0; time_t mt = 0;
                    if(cold::stat_logical(ddir+"/"+nm, sz, mt)){ bytes += sz; nst++; }
                }
                closedir(d2);
                if(!nst) continue;
                MpHistDate e{}; memcpy(e.date, de->d_name, 8);
                e.stations = (uint8_t)(nst>255?255:nst);
                e.bytes = (uint32_t)(bytes>0xFFFFFFFFull?0xFFFFFFFFu:bytes);
                list.push_back(e);
            }
            closedir(dp);
        }
        std::sort(list.begin(), list.end(),
                  [](const MpHistDate& a, const MpHistDate& b){ return memcmp(a.date,b.date,8)>0; });
        if(list.size()>64) list.resize(64);
        auto pkt = make_mp(BEWE_MK_HLIST, list.data(), list.size()*sizeof(MpHistDate));
        je->enqueue_ctrl(pkt.data(), pkt.size());
        return;
    }

    if(h->kind == BEWE_MK_HFETCH && h->data_len >= sizeof(MpHFetch)){
        // 그 날짜 전 기지 JSONL → [station 24B][u32 len][내용] 블록 스트림 (stream_kind=2)
        auto* hf = reinterpret_cast<const MpHFetch*>(d);
        uint32_t gen = hf->gen;
        char date8[9]={}; memcpy(date8, hf->date, 8);
        std::string body;
        if(valid_date8(date8)){
            const char* home = getenv("HOME");
            std::string ddir = std::string(home?home:".") + "/BEWE/modules/" + mod + "/archive/" + date8;
            DIR* d2 = opendir(ddir.c_str());
            if(d2){
                struct dirent* fe;
                while((fe = readdir(d2))){
                    if(fe->d_name[0]=='.') continue;
                    std::string nm = fe->d_name, logical;
                    const bool zst = cold::strip_zst(nm, logical);
                    if(zst){
                        struct stat pst{};
                        if(stat((ddir+"/"+logical).c_str(), &pst)==0) continue;   // 평문이 정본
                        nm = logical;
                    }
                    size_t l = nm.size();
                    if(l<7 || nm.compare(l-6, 6, ".jsonl")) continue;
                    std::string content;
                    if(!cold::read_all(ddir+"/"+nm, content)) continue;   // 압축 보관본 투명 해제
                    char stn[24]={}; memcpy(stn, nm.data(), std::min(l-6, sizeof(stn)-1));  // 파일명(확장자 제외)=기지 표시명
                    uint32_t fl = (uint32_t)content.size();
                    body.append(stn, 24);
                    body.append((const char*)&fl, 4);
                    body.append(content);
                }
                closedir(d2);
            }
        }
        send_hist_stream(body, 2, gen);
        return;
    }

    if(h->kind == BEWE_MK_CH_LIST_REQ){
        // 전 스테이션 활성 채널 목록 집계 (cached_ch_sync + mod_mask)
        std::vector<MpChEntry> list;
        std::lock_guard<std::mutex> rlk(rooms_mtx_);
        for(auto& r : rooms_){
            if(!r->alive.load()) continue;
            std::vector<uint8_t> sync; uint32_t mmask = 0;
            {
                std::lock_guard<std::mutex> clk(r->cache_mtx);
                sync = r->cached_ch_sync;
                auto it = r->mod_mask.find(mod);
                if(it != r->mod_mask.end()) mmask = it->second;
            }
            if(sync.size() < BEWE_HDR_SIZE + sizeof(ChSyncEntry)*MAX_CHANNELS_RELAY) continue;
            float cf_mhz=0.f, sr_msps=0.f;   // 기지 하드웨어 튜닝 (표시/편집용)
            { std::lock_guard<std::mutex> slk(r->state_mtx);
              if(r->has_state){ cf_mhz  = (float)(r->state.center_freq_hz / 1e6);
                                sr_msps = (float)(r->state.sample_rate_hz / 1e6); } }
            auto* ent = reinterpret_cast<const ChSyncEntry*>(sync.data() + BEWE_HDR_SIZE);
            for(int i=0;i<MAX_CHANNELS_RELAY;i++){
                if(!ent[i].active) continue;
                MpChEntry e{};
                strncpy(e.station, r->station_id.c_str(), sizeof(e.station)-1);
                e.ch = ent[i].idx; e.mode = ent[i].mode;
                e.lo = ent[i].s;   e.hi = ent[i].e;
                e.decode_on = ((mmask >> ent[i].idx) & 1) ? 1 : 0;
                e.hold = ent[i].dem_paused;   // 가시대역 밖 = Holding (스테이션 ch_sync 캐시)
                // 주파수정렬 표시번호 (HOST freq_sorted_display_num 과 동일 알고리즘 → State창과 일치)
                float cfi = (ent[i].s + ent[i].e) * 0.5f; int rank = 1;
                for(int j=0;j<MAX_CHANNELS_RELAY;j++){
                    if(j==i || !ent[j].active) continue;
                    float cfj = (ent[j].s + ent[j].e) * 0.5f;
                    if(cfj < cfi || (cfj==cfi && ent[j].idx < ent[i].idx)) rank++;
                }
                e.dnum = (uint8_t)rank;
                e.cf_mhz = cf_mhz; e.sr_msps = sr_msps;
                e.dec_count = ent[i].dec_count; e.dec_runtime_s = ent[i].dec_runtime_s;  // HOST 디코드 통계 릴레이
                e.det = ent[i].det_state;   // 0=off 1=armed 2=locked — demod 패널 Mode/State 표시용
                list.push_back(e);
            }
        }
        auto pkt = make_mp(BEWE_MK_CH_LIST, list.data(), list.size()*sizeof(MpChEntry));
        je->enqueue_ctrl(pkt.data(), pkt.size());
        return;
    }

    if(h->kind == BEWE_MK_SET && h->data_len >= sizeof(MpSet)){
        auto* st = reinterpret_cast<const MpSet*>(d);
        std::string stn(st->station, strnlen(st->station, sizeof(st->station)));
        std::lock_guard<std::mutex> rlk(rooms_mtx_);
        for(auto& r : rooms_){
            if(!r->alive.load() || r->fd < 0) continue;
            if(r->station_id != stn) continue;
            enqueue_host_send(r, 0xFFFF, CentralMuxType::DATA, bewe_pkt, (uint32_t)bewe_len);
            break;
        }
        return;
    }

    if(h->kind == BEWE_MK_CH_EDIT && h->data_len >= sizeof(MpChEdit)){
        auto* e = reinterpret_cast<const MpChEdit*>(d);
        std::string stn(e->station, strnlen(e->station, sizeof(e->station)));
        std::lock_guard<std::mutex> rlk(rooms_mtx_);
        for(auto& r : rooms_){
            if(!r->alive.load() || r->fd < 0) continue;
            if(r->station_id != stn) continue;
            enqueue_host_send(r, 0xFFFF, CentralMuxType::DATA, bewe_pkt, (uint32_t)bewe_len);
            break;
        }
        return;
    }

    if((h->kind == BEWE_MK_CH_ADD || h->kind == BEWE_MK_CH_DEL) && h->data_len >= sizeof(MpChEdit)){
        auto* e = reinterpret_cast<const MpChEdit*>(d);
        std::string stn(e->station, strnlen(e->station, sizeof(e->station)));
        std::lock_guard<std::mutex> rlk(rooms_mtx_);
        for(auto& r : rooms_){
            if(!r->alive.load() || r->fd < 0) continue;
            if(r->station_id != stn) continue;
            enqueue_host_send(r, 0xFFFF, CentralMuxType::DATA, bewe_pkt, (uint32_t)bewe_len);
            break;
        }
        return;
    }

    if(h->kind == BEWE_MK_TUNE && h->data_len >= sizeof(MpTune)){
        auto* e = reinterpret_cast<const MpTune*>(d);
        std::string stn(e->station, strnlen(e->station, sizeof(e->station)));
        std::lock_guard<std::mutex> rlk(rooms_mtx_);
        for(auto& r : rooms_){
            if(!r->alive.load() || r->fd < 0) continue;
            if(r->station_id != stn) continue;
            enqueue_host_send(r, 0xFFFF, CentralMuxType::DATA, bewe_pkt, (uint32_t)bewe_len);
            break;
        }
        return;
    }

    if(h->kind == BEWE_MK_REC_REQ && h->data_len >= sizeof(MpRecReq)){   // 녹음 요청 → Central 보관본 우선, 없으면 그 기지 HOST
        auto* rq = reinterpret_cast<const MpRecReq*>(d);
        std::string stn(rq->station, strnlen(rq->station, sizeof(rq->station)));
        {   // Central 에 이미 올라온 통화면 기지를 거치지 않고 직접 응답 (기지가 꺼져 있어도 재생됨)
            char date8[9], stn_disp[24]; kst_date8_from_ms(rq->rec_id, date8);
            arch_station_disp(stn, stn_disp, sizeof(stn_disp));
            std::string dir = rec_dir_for(mod, date8, stn_disp, false);
            char pref[48]; int pl = snprintf(pref, sizeof(pref), "%s_%llu_", mod, (unsigned long long)rq->rec_id);
            std::string found;
            if(DIR* dp = opendir(dir.c_str())){
                struct dirent* de;
                while((de = readdir(dp))){
                    size_t l = strlen(de->d_name);
                    bool med = (l>5 && !strcmp(de->d_name+l-5, ".opus")) || (l>4 && !strcmp(de->d_name+l-4, ".wav"));   // 변환 실패분은 WAV 원본
                    if(strncmp(de->d_name, pref, (size_t)pl)==0 && med){ found = dir + "/" + de->d_name; break; }
                }
                closedir(dp);
            }
            if(!found.empty()){
                std::string bytes;
                if(FILE* f = fopen(found.c_str(), "rb")){
                    char b[8192]; size_t n; while((n=fread(b,1,sizeof(b),f))>0) bytes.append(b,n);
                    fclose(f);
                }
                if(!bytes.empty()){
                    constexpr size_t RCH = 8000;
                    for(size_t off=0; off<bytes.size(); off+=RCH){
                        size_t len = std::min(RCH, bytes.size()-off);
                        std::vector<uint8_t> body(sizeof(MpRecData)+len);
                        auto* rd = reinterpret_cast<MpRecData*>(body.data());
                        rd->rec_id = rq->rec_id; rd->total = (uint32_t)bytes.size(); rd->offset = (uint32_t)off; rd->n = (uint32_t)len;
                        memcpy(body.data()+sizeof(MpRecData), bytes.data()+off, len);
                        auto cp = make_mp(BEWE_MK_REC_DATA, body.data(), body.size());
                        je->enqueue_file(cp.data(), cp.size());   // 대용량 → file 큐 (join_loop 스레드)
                        if(!je->alive.load()) break;
                    }
                    return;
                }
            }
        }
        {   // HOST 응답(REC_DATA)을 이 JOIN 에게만 돌려주기 위한 요청자 기록 (HOST 로 넘기기 전에)
            auto now = std::chrono::steady_clock::now();
            std::lock_guard<std::mutex> lk(rec_req_mtx_);
            for(auto it = rec_req_.begin(); it != rec_req_.end(); ){   // 응답 없는 요청 정리 (5분)
                auto& ents = it->second;
                ents.erase(std::remove_if(ents.begin(), ents.end(), [&](const RecReqEnt& e){
                    return e.je.expired() || now - e.t > std::chrono::minutes(5); }), ents.end());
                if(ents.empty()) it = rec_req_.erase(it); else ++it;
            }
            RecReqEnt ent; ent.je = je; ent.t = now;
            rec_req_[{stn, rq->rec_id}].push_back(ent);
        }
        bool routed = false;
        {
            std::lock_guard<std::mutex> rlk(rooms_mtx_);
            for(auto& r : rooms_){
                if(!r->alive.load() || r->fd < 0) continue;
                if(r->station_id != stn) continue;
                enqueue_host_send(r, 0xFFFF, CentralMuxType::DATA, bewe_pkt, (uint32_t)bewe_len);
                routed = true;
                break;
            }
        }
        if(!routed){
            {
                std::lock_guard<std::mutex> lk(rec_req_mtx_);
                auto it = rec_req_.find({stn, rq->rec_id});
                if(it != rec_req_.end()){
                    auto& ents = it->second;
                    ents.erase(std::remove_if(ents.begin(), ents.end(), [&](const RecReqEnt& e){
                        return e.je.lock() == je; }), ents.end());
                    if(ents.empty()) rec_req_.erase(it);
                }
            }   // Central 에도 없고 그 기지도 없음(꺼짐/과거 조회의 표시명) → 파일없음 회신 (JOIN 무한 대기 방지)
            MpRecData nf{}; nf.rec_id = rq->rec_id;
            auto cp = make_mp(BEWE_MK_REC_DATA, &nf, sizeof(nf));
            je->enqueue_ctrl(cp.data(), cp.size());
        }
        return;
    }

    if(h->kind == BEWE_MK_RECV && h->data_len >= sizeof(MpRecv)){
        bool on = reinterpret_cast<const MpRecv*>(d)->on != 0;
        {
            std::lock_guard<std::mutex> mlk(je->mod_recv_mtx);
            if(on) je->mod_recv.insert(mod); else je->mod_recv.erase(mod);
        }
        if(on){
            // 오늘 집계 파일 → 구독 히스토리 스트림 (unicast, stream_kind=0).
            // AIS 는 요약(배당 최초+최신위치+최신정적+최근10분)만 — 접속시 전체 덤프 방지.
            // 그 외 모듈은 종전대로 전체.
            std::string raw; module_read_today(mod, raw);
            std::string body = (strcmp(mod,"ais")==0) ? ais_build_summary(raw) : raw;
            send_hist_stream(body, 0, 0);
        }
        return;
    }
}

// raw = [9B BEWE hdr][CH_SYNC_RAW_BODY]. zstd 압축본 반환 (무이득/비활성 시 raw 사본).
// 수신측(JOIN/HOST)은 body 크기로 감지: ==CH_SYNC_RAW_BODY → raw, else → 해제.
static std::vector<uint8_t> compress_chsync(const std::vector<uint8_t>& raw){
    static const bool on = chsync_zstd_enabled();
    if(!on || raw.size() < BEWE_HDR_SIZE + CH_SYNC_RAW_BODY) return raw;
    std::vector<uint8_t> out(BEWE_HDR_SIZE + ZSTD_compressBound(CH_SYNC_RAW_BODY));
    memcpy(out.data(), raw.data(), BEWE_HDR_SIZE);
    size_t z = ZSTD_compress(out.data() + BEWE_HDR_SIZE, out.size() - BEWE_HDR_SIZE,
                             raw.data() + BEWE_HDR_SIZE, CH_SYNC_RAW_BODY, 1);
    if(ZSTD_isError(z) || z >= CH_SYNC_RAW_BODY) return raw;   // 무이득 → raw
    uint32_t zl = (uint32_t)z; memcpy(out.data() + 5, &zl, 4); // BEWE hdr len 필드 = 압축크기
    out.resize(BEWE_HDR_SIZE + z);
    return out;
}

void CentralServer::rebuild_and_broadcast_ch_sync(std::shared_ptr<HostRoom> room, bool send_to_host){
    std::vector<uint8_t> base_sync;
    {
        std::lock_guard<std::mutex> clk(room->cache_mtx);
        if(room->cached_ch_sync.empty()) return;
        base_sync = room->cached_ch_sync;
    }
    if(base_sync.size() < BEWE_HDR_SIZE + CH_SYNC_ENTRY_SIZE * MAX_CHANNELS_RELAY) return;

    uint8_t* payload = base_sync.data() + BEWE_HDR_SIZE;
    // mask 재작성 + JOIN 스냅샷만 joins_mtx 안에서 — zstd 압축은 락 밖에서 돈다
    static thread_local std::vector<std::shared_ptr<JoinEntry>> snap;
    snap.clear();
    {
        std::lock_guard<std::mutex> jlk(room->joins_mtx);
        for(int ch = 0; ch < MAX_CHANNELS_RELAY; ch++){
            uint8_t* entry = payload + ch * CH_SYNC_ENTRY_SIZE;
            uint32_t orig_mask;
            memcpy(&orig_mask, entry + CH_SYNC_MASK_OFFSET, sizeof(orig_mask));
            uint32_t new_mask = orig_mask & 0x1u;

            for(auto& je : room->joins){
                if(!je->authed || !je->alive.load()) continue;
                if(je->recv_audio[ch])
                    new_mask |= (1u << je->op_index);
            }
            memcpy(entry + CH_SYNC_MASK_OFFSET, &new_mask, sizeof(new_mask));
        }
        for(auto& je : room->joins){
            if(!je->alive.load() || je->fd < 0) continue;
            snap.push_back(je);
        }
    }

    // JOIN/HOST 로는 zstd 압축본 전송 (v13). 캐시는 raw(base_sync) 유지 — CH_LIST 위치파싱용.
    std::vector<uint8_t> out = compress_chsync(base_sync);
    {
        auto op = JoinEntry::make_pkt(out.data(), out.size());   // 1회 생성 공유
        for(auto& je : snap) je->enqueue_ctrl(op);
    }
    snap.clear();

    {
        std::lock_guard<std::mutex> clk(room->cache_mtx);
        room->cached_ch_sync = base_sync;   // 캐시는 항상 raw
    }

    // HOST에도 재작성된 CHANNEL_SYNC 전송 (큐 경유) — 압축본
    if(send_to_host && room->alive.load() && room->fd >= 0)
        enqueue_host_send(room, 0xFFFF, CentralMuxType::DATA, out.data(), (uint32_t)out.size());
}

// 자신의 LAN IPv4 주소 목록 수집 (루프백·링크로컬 제외).
// 60초 캐시 — LIST_REQ 폴링(클라이언트당 1Hz)마다 getifaddrs 를 돌리지 않는다.
static void collect_lan_ips(CentralListResp& resp){
    static std::mutex m;
    static time_t  t0 = 0;
    static uint8_t c_cnt = 0;
    static char    c_ips[CENTRAL_MAX_LAN_IPS][16] = {};
    std::lock_guard<std::mutex> lk(m);
    time_t now = time(nullptr);
    if(t0 == 0 || now - t0 >= 60){
        t0 = now;
        c_cnt = 0;
        memset(c_ips, 0, sizeof(c_ips));
        ifaddrs* ifa = nullptr;
        if(getifaddrs(&ifa) == 0){
            for(ifaddrs* p = ifa; p; p = p->ifa_next){
                if(!p->ifa_addr || p->ifa_addr->sa_family != AF_INET) continue;
                auto* sin = reinterpret_cast<sockaddr_in*>(p->ifa_addr);
                uint32_t ip = ntohl(sin->sin_addr.s_addr);
                if((ip >> 24) == 127) continue;
                if((ip >> 16) == 0xA9FE) continue;
                if(c_cnt >= CENTRAL_MAX_LAN_IPS) break;
                const char* s = inet_ntoa(sin->sin_addr);
                strncpy(c_ips[c_cnt], s, 15);
                c_cnt++;
            }
            freeifaddrs(ifa);
        }
    }
    resp.lan_ip_count = c_cnt;
    memset(resp.lan_ips, 0, sizeof(resp.lan_ips));
    for(uint8_t i = 0; i < c_cnt; i++) memcpy(resp.lan_ips[i], c_ips[i], 16);
}

void CentralServer::handle_list_req(int fd){
    std::vector<CentralStation> stations;
    {
        std::lock_guard<std::mutex> lk(rooms_mtx_);
        for(auto& r : rooms_)
            if(r->alive.load() && !r->resetting.load() && r->info.station_name[0] != '\0')
                stations.push_back(r->info);
    }
    uint16_t cnt = (uint16_t)stations.size();
    uint32_t plen = sizeof(CentralListResp) + cnt * sizeof(CentralStation);
    std::vector<uint8_t> payload(plen);
    auto* resp = reinterpret_cast<CentralListResp*>(payload.data());
    resp->count = cnt;
    collect_lan_ips(*resp);
    if(cnt > 0)
        memcpy(payload.data()+sizeof(CentralListResp),
               stations.data(), cnt*sizeof(CentralStation));
    central_send_pkt(fd, CentralPktType::LIST_RESP, payload.data(), plen);
}

// status page v2 — extended LIST including operator/freq/sample_rate from
// each room's last cached HOST_STATE. Single-shot (no persistent polling).
void CentralServer::handle_list_req_v2(int fd){
    std::vector<CentralStationV2> stations;
    {
        std::lock_guard<std::mutex> lk(rooms_mtx_);
        for(auto& r : rooms_){
            if(!r->alive.load() || r->resetting.load()) continue;
            if(r->info.station_name[0] == '\0') continue;
            CentralStationV2 s2{};
            // copy v1 fields
            memcpy(s2.station_id,   r->info.station_id,   sizeof(s2.station_id));
            memcpy(s2.station_name, r->info.station_name, sizeof(s2.station_name));
            s2.lat        = r->info.lat;
            s2.lon        = r->info.lon;
            s2.host_tier  = r->info.host_tier;
            s2.user_count = r->info.user_count;
            // overlay cached state if any
            std::lock_guard<std::mutex> slk(r->state_mtx);
            if(r->has_state){
                memcpy(s2.operator_login, r->state.operator_login,
                       sizeof(s2.operator_login));
                s2.center_freq_hz  = r->state.center_freq_hz;
                s2.sample_rate_hz  = r->state.sample_rate_hz;
                s2.hist_recording  = r->state.hist_recording;
                s2.channel_count   = r->state.channel_count;
                s2.bat_pct         = r->state.bat_pct;
            }
            stations.push_back(s2);
        }
    }
    uint16_t cnt = (uint16_t)stations.size();
    uint32_t plen = sizeof(CentralListResp) + cnt * sizeof(CentralStationV2);
    std::vector<uint8_t> payload(plen);
    auto* resp = reinterpret_cast<CentralListResp*>(payload.data());
    resp->count = cnt;
    collect_lan_ips(*resp);
    if(cnt > 0)
        memcpy(payload.data() + sizeof(CentralListResp),
               stations.data(), cnt * sizeof(CentralStationV2));
    central_send_pkt(fd, CentralPktType::LIST_RESP_V2, payload.data(), plen);
}

void CentralServer::handle_station_detail_req(int fd, const CentralStationDetailReq& req){
    std::string sid(req.station_id, strnlen(req.station_id, sizeof(req.station_id)));
    auto room = find_room(sid);
    if(!room){
        central_send_pkt(fd, CentralPktType::STATION_DETAIL_RESP, nullptr, 0);
        return;
    }

    CentralHostStateFull out{};
    bool has = false;
    {
        std::lock_guard<std::mutex> slk(room->state_mtx);
        if(room->has_state){ out = room->state; has = true; }
    }
    if(!has){
        central_send_pkt(fd, CentralPktType::STATION_DETAIL_RESP, nullptr, 0);
        return;
    }

    // Snapshot joins for the trailer (web status page only).
    std::vector<CentralJoinSummary> joins;
    {
        std::lock_guard<std::mutex> jlk(room->joins_mtx);
        joins.reserve(room->joins.size());
        for(auto& je : room->joins){
            if(!je || !je->alive.load()) continue;
            CentralJoinSummary js{};
            memcpy(js.name, je->name, sizeof(js.name));
            js.tier    = je->tier;
            js.authed  = je->authed ? 1 : 0;
            js.conn_id = je->conn_id;
            joins.push_back(js);
            if(joins.size() >= 255) break; // njoins is uint8_t
        }
    }

    // HIST live-recording snapshot (optional).
    bool has_hist = false;
    CentralHostHistInfo hist{};
    {
        std::lock_guard<std::mutex> slk(room->state_mtx);
        if(room->has_hist_info){ hist = room->hist_info; has_hist = true; }
    }

    // Schedule entries (extracted from cached SCHED_SYNC packet).
    std::vector<SchedSyncEntry> scheds;
    {
        std::lock_guard<std::mutex> clk(room->cache_mtx);
        const auto& cs = room->cached_sched_sync;
        // BEWE packet: magic[4] + type[1] + len[4] + PktSchedSync payload.
        if(cs.size() >= BEWE_HDR_SIZE + sizeof(PktSchedSync)){
            const auto* ps = reinterpret_cast<const PktSchedSync*>(cs.data() + BEWE_HDR_SIZE);
            for(int i = 0; i < MAX_SCHED_ENTRIES; i++){
                if(!ps->entries[i].valid) continue;
                scheds.push_back(ps->entries[i]);
                if(scheds.size() >= 255) break; // nsched is uint8_t
            }
        }
    }

    uint32_t plen = sizeof(CentralHostStateFull) +
                    1 + (uint32_t)joins.size() * sizeof(CentralJoinSummary) +
                    1 + (has_hist ? (uint32_t)sizeof(CentralHostHistInfo) : 0u) +
                    1 + (uint32_t)scheds.size() * sizeof(SchedSyncEntry);
    std::vector<uint8_t> payload(plen);
    size_t off = 0;
    memcpy(payload.data() + off, &out, sizeof(out));            off += sizeof(out);
    payload[off++] = (uint8_t)joins.size();
    if(!joins.empty()){
        memcpy(payload.data() + off, joins.data(),
               joins.size() * sizeof(CentralJoinSummary));
        off += joins.size() * sizeof(CentralJoinSummary);
    }
    payload[off++] = has_hist ? 1 : 0;
    if(has_hist){
        memcpy(payload.data() + off, &hist, sizeof(hist));
        off += sizeof(hist);
    }
    payload[off++] = (uint8_t)scheds.size();
    if(!scheds.empty()){
        memcpy(payload.data() + off, scheds.data(),
               scheds.size() * sizeof(SchedSyncEntry));
        off += scheds.size() * sizeof(SchedSyncEntry);
    }
    central_send_pkt(fd, CentralPktType::STATION_DETAIL_RESP, payload.data(), plen);
}

// ── Persistent LIST polling: 한 connection에서 LIST_REQ 반복 처리 ───────────
// 클라이언트가 매 폴링마다 TCP connect하지 않도록 fd를 유지함.
// WiFi에서 connect 비용 (3-5초) 제거 → polling 1초 주기 실효화.
void CentralServer::list_poller_loop(int fd){
    // 첫 LIST_REQ는 handshake에서 이미 읽음 → 즉시 1회 응답
    handle_list_req(fd);
    // 이후 추가 LIST_REQ를 같은 fd에서 대기
    while(running_.load()){
        CentralPktHdr hdr{}; std::vector<uint8_t> payload;
        if(!central_recv_pkt(fd, hdr, payload, 64*1024)) break;
        if(static_cast<CentralPktType>(hdr.type) != CentralPktType::LIST_REQ) break;
        handle_list_req(fd);
    }
    close(fd);
}

std::shared_ptr<HostRoom> CentralServer::find_room(const std::string& id) const {
    std::lock_guard<std::mutex> lk(rooms_mtx_);
    for(auto& r : rooms_)
        if(r->station_id == id && r->alive.load()) return r;
    return nullptr;
}

void CentralServer::watchdog_loop(){
    int tick = 0;
    while(running_.load()){
        std::this_thread::sleep_for(std::chrono::seconds(1));
        dedup_flush();
        auto now = std::chrono::steady_clock::now();
        {
            std::lock_guard<std::mutex> lk(rooms_mtx_);
            for(auto& r : rooms_){
                if(!r->alive.load()) continue;
                auto age = std::chrono::duration_cast<std::chrono::seconds>(
                    now - r->last_hb).count();
                if(age > HOST_TIMEOUT_SEC && r->fd >= 0){
                    printf("[Central] WATCHDOG timeout: room='%s' age=%llds (limit=%ds) — closing\n",
                           r->station_id.c_str(), (long long)age, HOST_TIMEOUT_SEC);
                    // 깨우기만 — close 는 host_mux_loop 종료부가 (flush 스레드 join 후) 한다.
                    r->alive.store(false);
                    r->shutdown_fd();
                    // enqueue_file 에 막힌 host_mux_loop 도 즉시 깨운다 (예측식이 je->alive 를 본다).
                    std::lock_guard<std::mutex> jlk(r->joins_mtx);
                    for(auto& je : r->joins){
                        je->alive.store(false);
                        je->file_drain_cv.notify_all();
                    }
                }
            }
        }
        // ── Disk stat broadcast (5s 주기): Central DataBase 디스크 여유공간을 모든 JOIN 에 ──
        if(++tick % 5 == 0){
            struct statvfs vfs{};
            std::string db = db_base_dir();
            if(statvfs(db.c_str(), &vfs) == 0){
                uint64_t free_b  = (uint64_t)vfs.f_bavail * vfs.f_frsize;
                uint64_t total_b = (uint64_t)vfs.f_blocks * vfs.f_frsize;
                // PktDiskStat: source=1 (CENTRAL), station="" (Central 은 공용)
                // wire layout: source(1) + _pad(7) + free(8) + total(8) + station[64] = 88 bytes
                uint8_t payload[88] = {};
                payload[0] = 1;
                memcpy(payload + 8,  &free_b,  8);
                memcpy(payload + 16, &total_b, 8);
                // payload[24..87] station[64] = 0 (Central)
                auto bewe = make_bewe_packet(BEWE_TYPE_DISK_STAT, payload, sizeof(payload));
                auto bp = JoinEntry::make_pkt(bewe.data(), bewe.size());   // 1회 생성 공유
                std::lock_guard<std::mutex> rlk(rooms_mtx_);
                for(auto& r : rooms_){
                    if(!r->alive.load()) continue;
                    std::lock_guard<std::mutex> jlk(r->joins_mtx);
                    for(auto& je : r->joins){
                        if(!je->alive.load() || je->fd < 0 || !je->authed) continue;
                        je->enqueue_ctrl(bp);
                    }
                }
            }
        }
    }
}

// ── 전역 채팅 브로드캐스트 ───────────────────────────────────────────────
// 한 룸 안에서만 채팅 전달 (그 룸의 JOIN 들에게만; HOST 는 호출부가 따로 포워드).
// 명령성 채팅("/..." )에 쓴다 — 명령은 그 JOIN 이 접속한 기지에서만 실행돼야 한다.
void CentralServer::broadcast_room_chat(HostRoom* room, JoinEntry* skip_join,
                                        const uint8_t* bewe_pkt, size_t bewe_len){
    if(!room) return;
    std::vector<std::shared_ptr<JoinEntry>> joins;
    {
        std::lock_guard<std::mutex> jlk(room->joins_mtx);
        for(auto& je : room->joins)
            if(je->alive.load() && je->authed && je->fd >= 0 && je.get() != skip_join)
                joins.push_back(je);
    }
    JoinEntry::PktBuf cp;
    if(!joins.empty()) cp = JoinEntry::make_pkt(bewe_pkt, bewe_len);
    for(auto& je : joins) je->enqueue_ctrl(cp);   // 채팅·명령 응답은 드롭 불가 (FFT 큐는 drop-oldest)
}

void CentralServer::broadcast_global_chat(const uint8_t* bewe_pkt, size_t bewe_len,
                                          HostRoom* skip_host_room, JoinEntry* skip_join){
    struct Target {
        std::shared_ptr<HostRoom> room;
        bool send_to_host;
        std::vector<std::shared_ptr<JoinEntry>> joins;
    };
    std::vector<Target> targets;
    {
        std::lock_guard<std::mutex> lk(rooms_mtx_);
        for(auto& room : rooms_){
            if(!room->alive.load()) continue;
            Target t;
            t.room = room;
            t.send_to_host = (room.get() != skip_host_room && room->fd >= 0);
            {
                std::lock_guard<std::mutex> jlk(room->joins_mtx);
                for(auto& je : room->joins)
                    if(je->alive.load() && je->authed && je->fd >= 0 && je.get() != skip_join)
                        t.joins.push_back(je);
            }
            targets.push_back(std::move(t));
        }
    }

    JoinEntry::PktBuf gp;
    for(auto& t : targets){
        if(t.send_to_host && t.room->fd >= 0){
            enqueue_host_send(t.room, 0xFFFF, CentralMuxType::DATA, bewe_pkt, (uint32_t)bewe_len);
        }
        for(auto& je : t.joins){
            if(!gp) gp = JoinEntry::make_pkt(bewe_pkt, bewe_len);
            je->enqueue_ctrl(gp);   // 채팅은 드롭 불가 (FFT 큐는 drop-oldest)
        }
    }
}

// ── Scheduled recording persistence ───────────────────────────────────────
// 간단한 수작업 JSON 직렬화 (외부 라이브러리 없음). PktSchedSync 스키마만 처리.
// 형식:
//   {"stations":[
//     {"station_id":"...","entries":[
//       {"start_time":N,"duration_sec":F,"freq_mhz":F,"bw_khz":F,
//        "status":N,"op_index":N,"operator_name":"..."},
//       ...
//     ]}
//   ]}

static void json_escape(std::string& out, const char* s){
    for(; *s; s++){
        char c = *s;
        if(c == '"' || c == '\\'){ out += '\\'; out += c; }
        else if(c == '\n') out += "\\n";
        else if(c == '\r') out += "\\r";
        else if((unsigned char)c < 0x20) {} // skip control
        else out += c;
    }
}

static std::vector<uint8_t> pkt_sched_sync_from_entries(
        const std::vector<SchedSyncEntry>& entries){
    PktSchedSync pkt{};
    int n = (int)std::min<size_t>(entries.size(), MAX_SCHED_ENTRIES);
    pkt.count = (uint8_t)n;
    for(int i=0; i<n; i++) pkt.entries[i] = entries[i];
    // BEWE 헤더 래핑
    std::vector<uint8_t> bewe(BEWE_HDR_SIZE + sizeof(PktSchedSync));
    memcpy(bewe.data(), "BEWE", 4);
    bewe[4] = BEWE_TYPE_SCHED_SYNC;
    uint32_t plen = sizeof(PktSchedSync);
    memcpy(bewe.data()+5, &plen, 4);
    memcpy(bewe.data()+BEWE_HDR_SIZE, &pkt, sizeof(PktSchedSync));
    return bewe;
}

// ── Mission persistence ──────────────────────────────────────────────────
// 형식:
//   {"stations":[
//     {"station_id":"...","missions":[
//       {"state":N,"op_index":N,"rollover":N,"year":N,"code":"A03",
//        "start_utc":N,"end_utc":N,"started_by":"...","station":"...",
//        "host":"...","lat":N,"lon":N,"sdr":"...","antenna":"..."},
//       ...
//     ]}
//   ]}

static void mission_entry_to_json(std::string& out, const MissionSyncEntry& e){
    char buf[256];
    snprintf(buf, sizeof(buf),
        "{\"state\":%u,\"op_index\":%u,\"rollover\":%u,\"year\":%u,\"code\":\"",
        (unsigned)e.state, (unsigned)e.op_index,
        (unsigned)e.rollover, (unsigned)e.year);
    out += buf;
    char code[9]={}; memcpy(code, e.code, 8);
    json_escape(out, code);
    snprintf(buf, sizeof(buf), "\",\"start_utc\":%lld,\"end_utc\":%lld,\"started_by\":\"",
             (long long)e.start_utc, (long long)e.end_utc);
    out += buf;
    char sb[33]={}; memcpy(sb, e.started_by, 32); json_escape(out, sb);
    out += "\",\"station\":\"";
    char st[65]={}; memcpy(st, e.station_name, 64); json_escape(out, st);
    out += "\",\"host\":\"";
    char hn[33]={}; memcpy(hn, e.host_name, 32); json_escape(out, hn);
    snprintf(buf, sizeof(buf), "\",\"lat\":%.6f,\"lon\":%.6f,\"sdr\":\"",
             (double)e.lat, (double)e.lon);
    out += buf;
    char sd[25]={}; memcpy(sd, e.sdr_kind, 24); json_escape(out, sd);
    out += "\",\"antenna\":\"";
    char an[65]={}; memcpy(an, e.antenna, 64); json_escape(out, an);
    out += "\"}";
}

// tmp + fsync + rename — 쓰는 도중 전원 차단·kill 로 JSON 이 잘려 이력이 날아가지 않게.
static bool json_write_atomic(const std::string& path, const std::string& content){
    std::string tmp = path + ".tmp";
    FILE* f = fopen(tmp.c_str(), "wb");
    if(!f) return false;
    if(fwrite(content.data(), 1, content.size(), f) != content.size()){
        fclose(f); unlink(tmp.c_str()); return false;
    }
    fflush(f);
    fsync(fileno(f));
    fclose(f);
    if(rename(tmp.c_str(), path.c_str()) != 0){ unlink(tmp.c_str()); return false; }
    return true;
}

void CentralServer::save_missions_to_json(){
    std::lock_guard<std::mutex> lk(missions_json_mtx_);
    std::string out = "{\n  \"stations\": [\n";
    bool first_st = true;
    for(auto& kv : missions_by_station_){
        const auto& sid = kv.first;
        const auto& bewe = kv.second;
        if(bewe.size() < BEWE_HDR_SIZE + sizeof(PktMissionSync)) continue;
        const PktMissionSync* pkt =
            reinterpret_cast<const PktMissionSync*>(bewe.data()+BEWE_HDR_SIZE);

        if(!first_st) out += ",\n";
        first_st = false;
        out += "    {\"station_id\":\"";
        json_escape(out, sid.c_str());
        out += "\",\"missions\":[";
        bool first_m = true;
        if(pkt->active_valid){
            mission_entry_to_json(out, pkt->active);
            first_m = false;
        }
        int cnt = std::min<int>(pkt->history_count, MAX_MISSION_HISTORY_PER_PKT);
        for(int i = 0; i < cnt; ++i){
            if(!pkt->entries[i].valid) continue;
            if(!first_m) out += ",";
            first_m = false;
            mission_entry_to_json(out, pkt->entries[i]);
        }
        out += "]}";
    }
    out += "\n  ]\n}\n";
    if(!json_write_atomic(missions_json_path_, out))
        printf("[Central] save_missions_to_json: cannot write %s errno=%d\n",
               missions_json_path_.c_str(), errno);
}

// 간단 JSON 파서 (schedule 패턴 미러).
static bool parse_str(const char*& p, char* dst, size_t cap){
    while(*p && *p != '"') p++;
    if(!*p) return false;
    p++;
    size_t i = 0;
    while(*p && *p != '"'){
        if(*p == '\\' && p[1]){ p++; }
        if(i < cap-1) dst[i++] = *p;
        p++;
    }
    if(!*p) return false;
    p++;
    dst[i] = 0;
    return true;
}

void CentralServer::load_missions_from_json(){
    std::lock_guard<std::mutex> lk(missions_json_mtx_);
    FILE* fp = fopen(missions_json_path_.c_str(), "r");
    if(!fp){
        printf("[Central] missions.json not present (%s) — starting fresh\n",
               missions_json_path_.c_str());
        return;
    }
    fseek(fp, 0, SEEK_END); long sz = ftell(fp); fseek(fp, 0, SEEK_SET);
    std::vector<char> buf(sz + 1, 0);
    if((long)fread(buf.data(), 1, sz, fp) != sz){ fclose(fp); return; }
    fclose(fp);

    missions_by_station_.clear();
    const char* p = buf.data();
    size_t total = 0;
    while((p = strstr(p, "\"station_id\"")) != nullptr){
        p += 12;
        char sid[64] = {};
        if(!parse_str(p, sid, sizeof(sid))) break;
        const char* missions_key = strstr(p, "\"missions\"");
        const char* next_station = strstr(p, "\"station_id\"");
        if(!missions_key || (next_station && next_station < missions_key)) continue;
        p = missions_key + 10;
        while(*p && *p != '[') p++;
        if(!*p) break;
        p++;

        PktMissionSync pkt{};
        int hist_n = 0;
        bool first_active = true;
        while(*p){
            while(*p && (*p == ',' || *p == ' ' || *p == '\n' || *p == '\r' || *p == '\t')) p++;
            if(*p == ']') break;
            if(*p != '{') break;
            p++;
            MissionSyncEntry e{};
            e.valid = 1;
            while(*p && *p != '}'){
                while(*p && (*p == ',' || *p == ' ' || *p == '\n' || *p == '\r' || *p == '\t')) p++;
                if(*p == '}') break;
                char key[32] = {};
                if(!parse_str(p, key, sizeof(key))) break;
                while(*p && *p != ':') p++;
                if(!*p) break;
                p++;
                while(*p == ' ' || *p == '\t') p++;
                if(*p == '"'){
                    char val[512] = {};
                    parse_str(p, val, sizeof(val));
                    if      (!strcmp(key,"code"))         memcpy(e.code,         val, sizeof(e.code));
                    else if (!strcmp(key,"started_by"))   memcpy(e.started_by,   val, sizeof(e.started_by));
                    else if (!strcmp(key,"station"))      memcpy(e.station_name, val, sizeof(e.station_name));
                    else if (!strcmp(key,"host"))         memcpy(e.host_name,    val, sizeof(e.host_name));
                    else if (!strcmp(key,"sdr"))          memcpy(e.sdr_kind,     val, sizeof(e.sdr_kind));
                    else if (!strcmp(key,"antenna"))      memcpy(e.antenna,      val, sizeof(e.antenna));
                } else {
                    char* endp = (char*)p;
                    double dv = strtod(p, &endp);
                    long long iv = (long long)dv;
                    p = endp;
                    if      (!strcmp(key,"state"))     e.state    = (uint8_t)iv;
                    else if (!strcmp(key,"op_index"))  e.op_index = (uint8_t)iv;
                    else if (!strcmp(key,"rollover"))  e.rollover = (uint8_t)iv;
                    else if (!strcmp(key,"year"))      e.year     = (uint16_t)iv;
                    else if (!strcmp(key,"start_utc")) e.start_utc= (int64_t)iv;
                    else if (!strcmp(key,"end_utc"))   e.end_utc  = (int64_t)iv;
                    else if (!strcmp(key,"lat"))       e.lat      = (float)dv;
                    else if (!strcmp(key,"lon"))       e.lon      = (float)dv;
                }
                while(*p && (*p == ' ' || *p == '\t' || *p == '\n')) p++;
            }
            if(*p == '}') p++;
            // active 슬롯 배치 기준은 state 다. end_utc==0 만 보면 안 된다 — HOST 가
            // 미션 종료를 기록하기 전에 죽으면 state=0(종료) 인데 end_utc 는 0 인
            // 항목이 남고, 그게 Central 재시작마다 ACTIVE 로 되살아난다. 그러면
            // 원격 조회(MISSION_SYNC_FOR)가 그 기지를 계속 ACTIVE 로 답해서,
            // 정작 그 기지에 붙어야만 IDLE 로 정정되는 증상이 난다.
            if(e.state == 1 /* Mission::State::ACTIVE */ && e.end_utc == 0 && first_active){
                pkt.active = e;
                pkt.active_valid = 1;
                first_active = false;
            } else if(hist_n < MAX_MISSION_HISTORY_PER_PKT){
                pkt.entries[hist_n++] = e;
            }
            total++;
        }
        pkt.history_count = (uint16_t)hist_n;
        if(pkt.active_valid || hist_n > 0){
            std::vector<uint8_t> bewe(BEWE_HDR_SIZE + sizeof(PktMissionSync));
            memcpy(bewe.data(), "BEWE", 4);
            bewe[4] = BEWE_TYPE_MISSION_SYNC;
            uint32_t plen = sizeof(PktMissionSync);
            memcpy(bewe.data()+5, &plen, 4);
            memcpy(bewe.data()+BEWE_HDR_SIZE, &pkt, sizeof(PktMissionSync));
            // v13.4.2 — 저장 키를 station 이름으로 정규화. 구 파일은 room id
            // ("DGS-2_SW") 로 키잉돼 있어 그대로 실으면 한 기지가 여러 항목으로 남는다.
            // 같은 station 이 이미 로드됐으면 미션이 더 많은 쪽을 남긴다.
            std::string key = mission_sync_station_key(nullptr, bewe.data(), bewe.size());
            if(key.empty()) key = sid;
            auto it = missions_by_station_.find(key);
            if(it != missions_by_station_.end() &&
               it->second.size() >= BEWE_HDR_SIZE + sizeof(PktMissionSync)){
                const auto* old = reinterpret_cast<const PktMissionSync*>(
                                      it->second.data() + BEWE_HDR_SIZE);
                int old_n = old->history_count + (old->active_valid ? 1 : 0);
                int new_n = hist_n + (pkt.active_valid ? 1 : 0);
                if(new_n <= old_n) continue;   // 기존 항목이 더 많다 — 유지
            }
            missions_by_station_[key] = std::move(bewe);
        }
    }
    printf("[Central] loaded %zu mission entries across %zu stations\n",
           total, missions_by_station_.size());
}

void CentralServer::save_schedules_to_json(){
    std::lock_guard<std::mutex> lk(sched_json_mtx_);
    std::string out = "{\n  \"stations\": [\n";
    bool first_st = true;
    for(auto& kv : sched_by_station_){
        const auto& sid = kv.first;
        const auto& bewe = kv.second;
        if(bewe.size() < BEWE_HDR_SIZE + sizeof(PktSchedSync)) continue;
        const PktSchedSync* pkt = reinterpret_cast<const PktSchedSync*>(bewe.data()+BEWE_HDR_SIZE);
        int cnt = std::min<int>(pkt->count, MAX_SCHED_ENTRIES);
        // WAITING만 영속화 (DONE/FAILED/RECORDING/ARMED은 세션 값)
        std::vector<const SchedSyncEntry*> keep;
        for(int i=0; i<cnt; i++){
            const auto& e = pkt->entries[i];
            if(!e.valid) continue;
            // WAITING=0 만 저장 — 재기동 시 "앞으로 실행될 것"만 남김
            if(e.status != 0) continue;
            keep.push_back(&e);
        }
        if(keep.empty()) continue;
        if(!first_st) out += ",\n";
        first_st = false;
        out += "    {\"station_id\":\"";
        json_escape(out, sid.c_str());
        out += "\",\"entries\":[";
        bool first_e = true;
        for(auto* e : keep){
            if(!first_e) out += ",";
            first_e = false;
            char buf[512];
            snprintf(buf, sizeof(buf),
                "{\"start_time\":%lld,\"duration_sec\":%.3f,\"freq_mhz\":%.6f,"
                "\"bw_khz\":%.3f,\"sr_hz\":%u,\"status\":%u,\"op_index\":%u,\"operator_name\":\"",
                (long long)e->start_time, e->duration_sec, e->freq_mhz,
                e->bw_khz, (unsigned)e->sr_hz, (unsigned)e->status, (unsigned)e->op_index);
            out += buf;
            char nm[33]={}; memcpy(nm, e->operator_name, 32);
            json_escape(out, nm);
            out += "\",\"target\":\"";
            char tg[33]={}; memcpy(tg, e->target, 32);
            json_escape(out, tg);
            out += "\"}";
        }
        out += "]}";
    }
    out += "\n  ]\n}\n";
    if(!json_write_atomic(schedules_json_path_, out))
        printf("[Central] save_schedules_to_json: cannot write %s errno=%d\n",
               schedules_json_path_.c_str(), errno);
}

void CentralServer::load_schedules_from_json(){
    std::lock_guard<std::mutex> lk(sched_json_mtx_);
    FILE* fp = fopen(schedules_json_path_.c_str(), "r");
    if(!fp){
        printf("[Central] schedules.json not found at %s (fresh start)\n",
               schedules_json_path_.c_str());
        return;
    }
    fseek(fp,0,SEEK_END); long sz = ftell(fp); fseek(fp,0,SEEK_SET);
    if(sz <= 0){ fclose(fp); return; }
    std::string body(sz, 0);
    if(fread(&body[0], 1, sz, fp) != (size_t)sz){ fclose(fp); return; }
    fclose(fp);

    JScan js{body.data(), body.data()+body.size()};
    sched_by_station_.clear();
    time_t now = time(nullptr);
    size_t total_loaded = 0;

    if(!js.consume('{')) return;
    std::string key;
    while(js.read_key(key)){
        if(key != "stations"){ // 무시: 값을 어림으로 스킵
            if(!js.consume('[') && !js.consume('{')) return;
            int depth = 1;
            while(js.p<js.end && depth>0){
                if(*js.p=='[' || *js.p=='{') depth++;
                else if(*js.p==']' || *js.p=='}') depth--;
                js.p++;
            }
            continue;
        }
        if(!js.consume('[')) return;
        while(!js.peek(']')){
            if(!js.consume('{')) break;
            std::string sid;
            std::vector<SchedSyncEntry> entries;
            std::string k2;
            while(js.read_key(k2)){
                if(k2 == "station_id"){
                    js.read_string(sid);
                } else if(k2 == "entries"){
                    if(!js.consume('[')) break;
                    while(!js.peek(']')){
                        if(!js.consume('{')) break;
                        SchedSyncEntry e{};
                        e.valid = 1;
                        std::string k3;
                        while(js.read_key(k3)){
                            if(k3 == "start_time"){
                                double v=0; js.read_number(v); e.start_time=(int64_t)v;
                            } else if(k3 == "duration_sec"){
                                double v=0; js.read_number(v); e.duration_sec=(float)v;
                            } else if(k3 == "freq_mhz"){
                                double v=0; js.read_number(v); e.freq_mhz=(float)v;
                            } else if(k3 == "bw_khz"){
                                double v=0; js.read_number(v); e.bw_khz=(float)v;
                            } else if(k3 == "sr_hz"){
                                double v=0; js.read_number(v); e.sr_hz=(uint32_t)v;
                            } else if(k3 == "status"){
                                double v=0; js.read_number(v); e.status=(uint8_t)v;
                            } else if(k3 == "op_index"){
                                double v=0; js.read_number(v); e.op_index=(uint8_t)v;
                            } else if(k3 == "operator_name"){
                                std::string s; js.read_string(s);
                                strncpy(e.operator_name, s.c_str(), sizeof(e.operator_name)-1);
                            } else if(k3 == "target"){
                                std::string s; js.read_string(s);
                                strncpy(e.target, s.c_str(), sizeof(e.target)-1);
                            } else {
                                // unknown key: skip value
                                if(js.peek('"')){ std::string tmp; js.read_string(tmp); }
                                else { double v; js.read_number(v); }
                            }
                            if(js.peek('}')){ break; }
                        }
                        js.consume('}');
                        // 과거 엔트리 제외
                        if((time_t)e.start_time + (time_t)e.duration_sec < now) continue;
                        entries.push_back(e);
                    }
                    js.consume(']');
                } else {
                    if(js.peek('"')){ std::string tmp; js.read_string(tmp); }
                    else { double v; js.read_number(v); }
                }
                if(js.peek('}')){ break; }
            }
            js.consume('}');
            if(!sid.empty() && !entries.empty()){
                auto bewe = pkt_sched_sync_from_entries(entries);
                sched_by_station_[sid] = std::move(bewe);
                total_loaded += entries.size();
                printf("[Central] loaded %zu schedule(s) for station '%s'\n",
                       entries.size(), sid.c_str());
            }
        }
        js.consume(']');
        break;
    }
    printf("[Central] schedules.json: total %zu entries across %zu stations\n",
           total_loaded, sched_by_station_.size());
}

// ── Signal Library / Emitter DB ────────────────────────────────────────

// helper: copy std::string into fixed char[N] (NUL-terminated)
static inline void copy_to_fixed(char* dst, size_t cap, const std::string& src){
    size_t L = std::min(cap - 1, src.size());
    memcpy(dst, src.data(), L);
    dst[L] = 0;
}

// helper: convert BeweCentral::Emitter → PktEmitterEntry (wire form)
static void emitter_to_wire(const BeweCentral::Emitter& e, PktEmitterEntry& out){
    memset(&out, 0, sizeof(out));
    copy_to_fixed(out.emitter_uid,    sizeof(out.emitter_uid),    e.emitter_uid);
    copy_to_fixed(out.display_name,   sizeof(out.display_name),   e.display_name);
    out.freq_center_mhz   = e.freq_center_mhz;
    out.freq_tolerance_khz = e.freq_tolerance_khz;
    out.bw_khz            = e.bw_khz;
    copy_to_fixed(out.modulation,     sizeof(out.modulation),     e.modulation);
    copy_to_fixed(out.protocol,       sizeof(out.protocol),       e.protocol);
    copy_to_fixed(out.tags_id,        sizeof(out.tags_id),        e.tags_id);
    out.first_seen_utc    = e.first_seen_utc;
    out.last_seen_utc     = e.last_seen_utc;
    out.sighting_count    = e.sighting_count;
    // contributing_stations: comma-separated, truncated.
    std::string joined;
    for(size_t i=0;i<e.contributing_stations.size();i++){
        if(i) joined += ",";
        joined += e.contributing_stations[i];
        if(joined.size() > sizeof(out.contributing_stations)-1) break;
    }
    copy_to_fixed(out.contributing_stations, sizeof(out.contributing_stations), joined);
    copy_to_fixed(out.operator_notes, sizeof(out.operator_notes), e.operator_notes);
}

static void sighting_to_wire(const BeweCentral::Sighting& s, PktSightingEntry& out){
    memset(&out, 0, sizeof(out));
    copy_to_fixed(out.sighting_id,  sizeof(out.sighting_id),  s.sighting_id);
    copy_to_fixed(out.filename,     sizeof(out.filename),     s.filename);
    copy_to_fixed(out.reporter,     sizeof(out.reporter),     s.reporter);
    copy_to_fixed(out.station,      sizeof(out.station),      s.station);
    out.freq_mhz = s.freq_mhz;
    out.bw_khz   = s.bw_khz;
    copy_to_fixed(out.modulation,   sizeof(out.modulation),   s.modulation);
    copy_to_fixed(out.protocol,     sizeof(out.protocol),     s.protocol);
    out.start_utc  = s.start_utc;
    out.duration_s = s.duration_s;
    copy_to_fixed(out.emitter_uid,  sizeof(out.emitter_uid),  s.emitter_uid);
    out.match_status = s.match_status;
}

void CentralServer::ingest_report_to_emitter_db(const char* filename,
                                                 const char* reporter,
                                                 const char* info_data){
    if(!filename || !*filename) return;
    BeweCentral::Sighting s;
    s.filename = filename;
    s.reporter = reporter ? reporter : "";
    s.station  = s.reporter; // 별도 station 필드 없으면 reporter를 사용
    if(info_data && *info_data){
        auto kv = InfoParse::parse(info_data);
        if(kv.count("Frequency")) InfoParse::extract_freq_mhz(kv["Frequency"], s.freq_mhz);
        if(kv.count("Bandwidth")) InfoParse::extract_bw_khz(kv["Bandwidth"], s.bw_khz);
        s.modulation    = kv.count("Modulation") ? kv["Modulation"] : "";
        s.protocol      = kv.count("Protocol") ? kv["Protocol"] : "";
        s.target        = kv.count("Target") ? kv["Target"] : "";
        s.tags          = kv.count("Tags") ? kv["Tags"] : "";
        s.operator_name = kv.count("Operator") ? kv["Operator"] : s.reporter;
        if(kv.count("Location") && !kv["Location"].empty()) s.station = kv["Location"];
        if(kv.count("Day") && kv.count("Up Time"))
            InfoParse::extract_start_utc(kv["Day"], kv["Up Time"], s.start_utc);
        if(kv.count("Duration")) InfoParse::extract_duration_s(kv["Duration"], s.duration_s);
    } else {
        s.operator_name = s.reporter;
    }
    s.sighting_id = BeweCentral::sighting_id_from(s.filename, s.reporter);
    auto mr = emitter_db_.ingest_sighting(s);
    printf("[Central] EmitterDb ingest: '%s' → %s (status=%u, score=%.2f)\n",
           s.filename.c_str(),
           mr.emitter_uid.empty() ? "<orphan>" : mr.emitter_uid.c_str(),
           (unsigned)mr.status, mr.score);
}

// emitter 페이지 전송 (je: 그 JOIN 에 / je == nullptr: 인증된 전 JOIN 에 방송).
void CentralServer::send_emitter_list_page(std::shared_ptr<JoinEntry> je,
                                           uint16_t off, uint16_t lim){
    std::vector<BeweCentral::Emitter> rows;
    uint16_t total = 0;
    emitter_db_.list_emitters(off, lim, rows, total);
    size_t payload_sz = sizeof(PktEmitterList) + rows.size() * sizeof(PktEmitterEntry);
    std::vector<uint8_t> payload(payload_sz, 0);
    auto* hdr = reinterpret_cast<PktEmitterList*>(payload.data());
    hdr->total_count = total;
    hdr->offset      = off;
    hdr->count       = (uint16_t)rows.size();
    auto* arr = reinterpret_cast<PktEmitterEntry*>(payload.data() + sizeof(PktEmitterList));
    for(size_t i=0;i<rows.size();i++) emitter_to_wire(rows[i], arr[i]);

    auto bewe = make_bewe_packet(BEWE_TYPE_EMITTER_LIST, payload.data(), (uint32_t)payload_sz);
    if(!je)                                   // 편집 반영: 전 JOIN 에 방송
        broadcast_module_pkt_all(bewe.data(), bewe.size(), nullptr);
    else if(je->fd >= 0 && je->authed)
        je->enqueue_ctrl(bewe.data(), bewe.size());
}

void CentralServer::send_sighting_list_page(std::shared_ptr<JoinEntry> je,
                                             const std::string& euid_filter,
                                             uint16_t off, uint16_t lim){
    std::vector<BeweCentral::Sighting> rows;
    uint16_t total = 0;
    emitter_db_.list_sightings(euid_filter, off, lim, rows, total);
    size_t payload_sz = sizeof(PktSightingList) + rows.size() * sizeof(PktSightingEntry);
    std::vector<uint8_t> payload(payload_sz, 0);
    auto* hdr = reinterpret_cast<PktSightingList*>(payload.data());
    copy_to_fixed(hdr->emitter_uid_filter, sizeof(hdr->emitter_uid_filter), euid_filter);
    hdr->total_count = total;
    hdr->offset      = off;
    hdr->count       = (uint16_t)rows.size();
    auto* arr = reinterpret_cast<PktSightingEntry*>(payload.data() + sizeof(PktSightingList));
    for(size_t i=0;i<rows.size();i++) sighting_to_wire(rows[i], arr[i]);

    auto bewe = make_bewe_packet(BEWE_TYPE_SIGHTING_LIST, payload.data(), (uint32_t)payload_sz);
    if(je && je->fd >= 0 && je->authed)
        je->enqueue_ctrl(bewe.data(), bewe.size());
}

