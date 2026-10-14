#pragma once
#include "net_protocol.hpp"
#include "channel.hpp"
#include "config.hpp"   // MAX_CHANNELS (per-ch Opus 인코더 배열)
#include <string>
#include <vector>
#include <deque>
#include <tuple>
#include <thread>
#include <mutex>
#include <condition_variable>
#include <atomic>
#include <memory>
#include <functional>
#include <chrono>
#include <netinet/in.h>

// ── Per-client connection ─────────────────────────────────────────────────
struct ClientConn {
    int     fd       = -1;
    uint8_t op_index = 0;   // 1-based
    uint8_t tier     = 0;
    char    name[32] = {};
    bool    authed   = false;
    bool     is_relay  = false;  // 중앙서버 MUX 경유 클라이언트 (inject_fd로 추가됨)
    std::atomic<bool> alive{false};
    std::thread     thr;

    // ── 독립 송신 큐: FFT/제어 + 오디오 각각 전용 스레드 ─────────────────
    static constexpr size_t SEND_QUEUE_MAX     = 512;
    static constexpr size_t AUDIO_QUEUE_MAX    = 256;

    // FFT/제어 큐 + 스레드
    std::deque<std::vector<uint8_t>> send_queue;
    std::mutex              send_mtx;
    std::condition_variable send_cv;
    std::thread             send_thr;

    // 오디오 큐 + 스레드
    std::deque<std::vector<uint8_t>> audio_queue;
    std::mutex              audio_mtx;
    std::condition_variable audio_cv;
    std::thread             audio_thr;

    std::atomic<bool>       send_stop{false};
    std::mutex              fd_write_mtx;  // fd write 직렬화 (send/audio/send_file_to)

    // per-client traffic stats
    std::atomic<uint64_t>   stat_tx{0};
    std::atomic<uint64_t>   stat_drops{0};

    // fd로 패킷 전송 (non-blocking: socketpair 버퍼 가득 차면 드롭)
    void send_raw(const std::vector<uint8_t>& pkt){
        if(fd < 0 || !alive.load()) return;
        std::lock_guard<std::mutex> wlk(fd_write_mtx);
        size_t sent = 0;
        while(sent < pkt.size()){
            ssize_t r = ::send(fd, pkt.data()+sent, pkt.size()-sent, MSG_NOSIGNAL | MSG_DONTWAIT);
            if(r < 0){
                if(errno == EAGAIN || errno == EWOULDBLOCK){
                    stat_drops.fetch_add(1, std::memory_order_relaxed);
                    return;  // 버퍼 가득 → 이 패킷 드롭 (실시간 스트림)
                }
                alive.store(false); return;
            }
            if(r == 0){ alive.store(false); return; }
            sent += (size_t)r;
        }
        stat_tx.fetch_add(pkt.size(), std::memory_order_relaxed);
    }

    // FFT/제어 전용 스레드
    void send_worker(){
        while(true){
            std::vector<uint8_t> pkt;
            {
                std::unique_lock<std::mutex> lk(send_mtx);
                send_cv.wait(lk, [this]{ return !send_queue.empty() || send_stop.load(); });
                if(send_stop.load() && send_queue.empty()) break;
                pkt = std::move(send_queue.front());
                send_queue.pop_front();
            }
            send_raw(pkt);
        }
    }

    // 오디오 전용 스레드
    void audio_worker(){
        while(true){
            std::vector<uint8_t> pkt;
            {
                std::unique_lock<std::mutex> lk(audio_mtx);
                audio_cv.wait(lk, [this]{ return !audio_queue.empty() || send_stop.load(); });
                if(send_stop.load() && audio_queue.empty()) break;
                pkt = std::move(audio_queue.front());
                audio_queue.pop_front();
            }
            send_raw(pkt);
        }
    }

    void start_send_worker(){
        send_thr  = std::thread(&ClientConn::send_worker, this);
        audio_thr = std::thread(&ClientConn::audio_worker, this);
    }
    void stop_send_worker(){
        send_stop.store(true);
        send_cv.notify_all();
        audio_cv.notify_all();
        if(send_thr.joinable())  send_thr.join();
        if(audio_thr.joinable()) audio_thr.join();
    }

    void enqueue(std::vector<uint8_t> pkt, bool is_fft = false, bool is_audio = false){
        if(is_audio){
            std::lock_guard<std::mutex> lk(audio_mtx);
            if(audio_queue.size() >= AUDIO_QUEUE_MAX){
                audio_queue.pop_front();
                stat_drops.fetch_add(1, std::memory_order_relaxed);
            }
            audio_queue.push_back(std::move(pkt));
            audio_cv.notify_one();
        } else {
            std::lock_guard<std::mutex> lk(send_mtx);
            if(send_queue.size() >= SEND_QUEUE_MAX){
                if(is_fft){ send_queue.pop_front(); stat_drops.fetch_add(1, std::memory_order_relaxed); }
                else return;
            }
            send_queue.push_back(std::move(pkt));
            send_cv.notify_one();
        }
    }

    ClientConn() = default;
    ClientConn(const ClientConn&) = delete;
    ClientConn& operator=(const ClientConn&) = delete;
};

// ── Server callback table ─────────────────────────────────────────────────
struct ServerCallbacks {
    // Returns true + assigns op_index if auth ok
    std::function<bool(const char* id, const char* pw,
                       uint8_t tier, uint8_t& op_index)> on_auth;

    std::function<void(const char* who, float cf_mhz)>               on_set_freq;
    std::function<void(const char* who, float db)>                    on_set_gain;
    std::function<void(int idx, float s, float e, const char* creator)> on_create_ch;
    std::function<void(const char* who, int idx)>                     on_delete_ch;
    std::function<void(const char* who, int idx, int mode)>           on_set_ch_mode;
    std::function<void(int idx, uint32_t mask)>      on_set_ch_audio;
    std::function<void(int ch_idx)>                  on_start_rec;
    std::function<void()>                            on_stop_rec;
    std::function<void(int idx, int pan)>            on_set_ch_pan;
    std::function<void(int idx, float thr)>          on_set_sq_thresh;
    std::function<void()>                            on_set_autoscale;
    std::function<void(int idx, bool on)>            on_set_ch_detect;
    std::function<void(int dnum, bool from_auto)>   on_df_measure;
    std::function<void(int snr_db)>                 on_df_set_snr;
    std::function<void(const PktDfConfig&)>         on_df_set_config;
        // 캘리브 명령 (capture/clear/remove). HOST 가 실행하고 요약을 되쏜다.
        std::function<void(const PktDfCalib&)> on_df_calib_cmd;
    std::function<void(int ch_idx, uint8_t op_idx, bool enable)> on_toggle_recv;
    std::function<void(int idx, float s, float e)>   on_update_ch_range;
    std::function<void()>                            on_toggle_tm_iq;
    std::function<void(bool pause)>                  on_set_capture_pause;
    std::function<void(bool pause)>                  on_set_spectrum_pause;
    std::function<void(uint8_t op_idx, const char* op_name,
                       int32_t fft_top, int32_t fft_bot,
                       float freq_lo, float freq_hi,
                       int64_t time_start_ms, int64_t time_end_ms,
                       int64_t samp_start, int64_t samp_end)> on_request_region;
    std::function<void(const char* from, const char* msg)> on_chat;
    std::function<void(uint8_t op_idx, const char* who, uint8_t ch_idx)> on_start_iq_rec;
    std::function<void(uint8_t op_idx, const char* who, uint8_t ch_idx)> on_stop_iq_rec;
    // 예약 녹음: JOIN → server add/remove
    std::function<void(uint8_t op_idx, const char* op_name, int64_t start_time,
                       float duration_sec, float freq_mhz, float bw_khz,
                       const char* target)> on_add_sched;
    std::function<void(uint8_t op_idx, const char* op_name,
                       int64_t start_time, float freq_mhz)> on_remove_sched;
    std::function<void(const char* who)> on_chassis_reset;
    std::function<void(const char* who)> on_net_reset;
    std::function<void(const char* who)> on_rx_stop;
    std::function<void(const char* who)> on_rx_start;
    std::function<void(const char* who, uint32_t size)> on_set_fft_size;
    std::function<void(const char* who, float msps)>    on_set_sr;
    std::function<void(const char* who, const char* antenna)> on_set_antenna;
    // SET_HW: JOIN이 HOST SDR 종류 변경 요청 ("bladerf"/"pluto"/"rtlsdr")
    std::function<void(const char* who, const char* sdr_name)> on_set_hw;
    // DB save: JOIN/HOST가 파일을 Central DB에 저장 요청
    std::function<void(uint8_t op_idx, const char* op_name, const PktDbSaveMeta* meta, const uint8_t* data, uint32_t len)> on_db_save;
    // DB delete: JOIN이 Central DB에서 파일 삭제 요청
    std::function<void(const char* who, const char* filename, const char* operator_name)> on_db_delete;
    // DB download: JOIN이 Central DB에서 파일 다운로드 요청
    std::function<void(uint8_t op_idx, const char* who, const char* filename, const char* operator_name)> on_db_download_req;
    // 중앙서버 relay 브로드캐스트 콜백: BEWE 패킷 1회 전달 → 중앙서버가 N명에게 fan-out
    // 이 콜백을 통해 FFT/오디오/채팅 등이 relay 클라이언트로 전달됨 (N× 대역폭 문제 해결)
    // no_drop: IQ_CHUNK 등 드롭하면 안 되는 패킷
    std::function<void(const uint8_t*, size_t, bool no_drop)> on_relay_broadcast;

    // ── Module pipe: JOIN→HOST MODULE_PIPE 수신 (payload = PktModulePipe+data) ──
    std::function<void(const uint8_t* payload, uint32_t len)> on_module_pipe;

    // ── Band plan (host owns ~/BEWE/band_plan.json) ─────────────────────
    // JOIN/HOST 어느쪽이든 보낸 ADD/UPDATE/REMOVE 가 도달하면 호출.
    // 핸들러는 HostBandPlan::apply_*() 후 save+rebuild+broadcast 한다.
    std::function<void(const PktBandEntry&)>  on_band_add;
    std::function<void(const PktBandEntry&)>  on_band_update;
    std::function<void(const PktBandRemove&)> on_band_remove;

    // ── Band categories ──────────────────────────────────────────────────
    std::function<void(const PktBandCategory&)> on_band_cat_upsert;
    std::function<void(uint8_t /*id*/)>         on_band_cat_delete;

    // ── Long Waterfall (host-owned files) ────────────────────────────────
    // Default impl in net_server provides directory scan + chunk stream;
    // host can override to filter or log.
    std::function<void(int /*op_index*/, const char* /*who*/)>          on_lwf_list_req;
    std::function<void(int /*op_index*/, const char* /*who*/, const char* /*filename*/)> on_lwf_dl_req;
    std::function<void(int /*op_index*/, const char* /*who*/, const char* /*filename*/)> on_lwf_delete_req;

    // ── SIGINT Mission System ────────────────────────────────────────────
    // JOIN → Central → HOST relay. cb 콜백은 HOST 측 cli_host/ui에서 등록해
    // FFTViewer.mission_start/end/update를 호출.
    std::function<void(int /*op_index*/, const char* /*who*/)> on_mission_start;
    std::function<void(int /*op_index*/, const char* /*who*/)> on_mission_end;
    std::function<void(int /*op_index*/, const char* /*who*/)> on_mission_list_req;
    std::function<void(int /*op_index*/, const char* /*who*/,
                       const PktMissionDelete&)> on_mission_delete;
};

// ── NetServer ─────────────────────────────────────────────────────────────
class NetServer {
public:
    ServerCallbacks cb;

    bool start(int port = BEWE_DEFAULT_PORT);
    void stop();
    bool is_running() const { return running_.load(); }
    int  client_count() const;
    int  listen_port() const { return listen_port_; }
    bool has_relay() const { return relay_client_count_.load() > 0; }

    // relay MUX 모드: socketpair의 local_fd를 새 클라이언트로 inject
    void inject_fd(int fd);
    std::vector<OpEntry> get_operators() const;

    // ── Broadcast / Send ─────────────────────────────────────────────────
    // FFT frame → all clients
    void broadcast_fft(const float* data, int fft_size,
                        int64_t wall_time,
                       uint64_t center_hz, uint32_t sr,
                       float pmin, float pmax,
                       int64_t iq_write_sample=0, int64_t iq_total_samples=0);

    // Audio → operators matching mask (bit0=host, bit1=op1, bit2=op2, ...)
    void send_audio(uint32_t op_mask, uint8_t ch_idx, int8_t pan,
                    const float* pcm, uint32_t n_samples);

    // Audio → all clients unconditionally (릴레이 서버가 per-JOIN 필터링)
    void broadcast_audio_all(uint8_t ch_idx, int8_t pan,
                             const float* pcm, uint32_t n_samples);

    // 채널 종료/모드전환 시 호출 — 해당 ch 의 Opus 인코더 상태 + 누적버퍼 리셋.
    // (stop_dem(ch, stop_decoders=true) 에서 호출; 다음 스트림이 stale 잔여 없이 시작)
    void reset_audio_ch(uint8_t ch_idx);



    void broadcast_wf_event(int32_t fft_offset, int64_t wall_time,
                            uint8_t type, const char* label);
    void send_file_to(int op_index, const char* path, uint8_t transfer_id,
                      std::function<void(uint64_t done, uint64_t total)> progress_cb = nullptr);

    // IQ 파이프 전송: 파이프 fd가 이미 열려있을 때 사용
    void send_file_via_pipe(int pipe_fd, const char* path, uint32_t req_id,
                            std::function<void(uint64_t done, uint64_t total)> progress_cb = nullptr);

    // IQ 진행상황 브로드캐스트 (모든 클라이언트)
    void broadcast_iq_progress(const PktIqProgress& prog);
    void send_region_response(int op_index, bool allowed);

    // FFT 입력 크기 메타 → 전 클라이언트. PktFftFrame 은 크기가 동결(구 JOIN 호환)이라
    // 별도 패킷으로 보낸다. auth 직후 + fft_size 변경 시 + 1초 주기(재동기 보험).
    void broadcast_fft_meta(int fft_size, int fft_input_size);

    // Channel state → all clients
    // periodic=true: 메인루프 10Hz 주기 호출 전용 — 내용 불변 시 1Hz 감속 +
    // 원격 JOIN 0 이면 relay 1Hz. 이벤트성 호출(채널 op)은 기본 false 로 항상 즉시.
    void broadcast_channel_sync(const Channel* chs, int n, bool periodic = false);

    // Scheduled recording list snapshot → all clients
    void broadcast_sched_sync(const PktSchedSync& pkt);

    // Mission state snapshot → all clients (via central relay).
    // HOST가 미션 상태 변화 시 호출.
    void broadcast_mission_sync(const PktMissionSync& pkt);
    void broadcast_module_pipe(const void* payload, uint32_t len);
    void broadcast_band_plan(const PktBandPlan& pkt);
    void broadcast_band_categories(const PktBandCatSync& pkt);

    // Long Waterfall list response (target a single client by op_index)
    void send_lwf_list_to_op(int op_index, const PktLwfList& list);
    // (HIST file download reuses existing send_file_to → FILE_META + FILE_DATA path.)

    // LIVE 스트리밍 — host worker가 누적 row를 모든 JOIN에 broadcast
    void broadcast_lwf_live_start(const PktLwfLiveStart& s);
    void broadcast_lwf_live_row(const PktLwfLiveRowHdr& hdr,
                                 const uint8_t* row, uint32_t row_bytes);
    void broadcast_lwf_live_stop(const PktLwfLiveStop& s);

    // Digital decode log → clients with audio_mask bit set

    // Heartbeat → all clients
    // host_state: 0=OK, 1=CHASSIS_RESETTING, 2=SPECTRUM_PAUSED
    // sdr_state:  0=streaming OK, 1=stream error
    void broadcast_heartbeat(uint8_t host_state = 0, uint8_t sdr_temp_c = 0, uint8_t sdr_state = 0, uint8_t iq_on = 0,
                             uint8_t host_cpu_pct = 0, uint8_t host_ram_pct = 0, uint8_t host_cpu_temp_c = 0,
                             const char* antenna = nullptr, const char* sdr_kind = nullptr,
                             uint8_t host_bat_pct = 255, uint32_t host_up_x100 = 0,
                             uint8_t host_bat_ac = 2, uint8_t df_state = 0,
                             int8_t df_snr_thr = 0,
                             uint8_t uplink_kind = 0, uint8_t uplink_bars = 255,
                             uint8_t fpga_state = 0);

    // DISK_STAT → all clients (HOST 측 recordings/missions 디스크 여유공간)
    void broadcast_disk_stat(uint64_t free_bytes, uint64_t total_bytes, const char* station);

    // /chassis 2 reset: FFT+오디오 방송 일시 중단 / 재개
    void pause_broadcast()  { bcast_pause_.store(true,  std::memory_order_relaxed); }
    void resume_broadcast() { bcast_pause_.store(false, std::memory_order_relaxed); }

    // 모든 클라이언트 송신 큐 flush (쌓인 데이터 버리기)
    void flush_clients(){
        std::lock_guard<std::mutex> lk(clients_mtx_);
        for(auto& c : clients_){
            { std::lock_guard<std::mutex> qlk(c->send_mtx);  c->send_queue.clear();  }
            { std::lock_guard<std::mutex> qlk(c->audio_mtx); c->audio_queue.clear(); }
        }
    }

    // Chat → all clients
    void broadcast_chat(const char* from, const char* msg);

    // DB list → all clients
    void broadcast_db_list(const std::vector<DbFileEntry>& entries);

    // HW status → all clients
    void broadcast_df_config(const PktDfConfig& c);
    void broadcast_df_calib(const PktDfCalib& c);
    // spec360 이 null 이 아니면 payload 말미에 360 B 를 이어붙인다.
    void broadcast_df_result(const PktDfResult& r, const uint8_t* spec360);
    void broadcast_df_status(const PktDfStatus& s);
    void broadcast_status(float cf_mhz, float gain_db,
                          uint32_t sr, uint8_t hw_type);

    // Operator list → all clients
    void broadcast_operator_list();

    // HOST 본인 정보 설정 (op_list index=0 으로 브로드캐스트)
    void set_host_info(const char* name, uint8_t tier){
        strncpy(host_name_, name, 31); host_name_[31]='\0';
        host_tier_ = tier;
    }

    // Get current operator list (for UI)
    
private:
    std::atomic<bool> bcast_pause_{false}; // /chassis 2 reset: 방송 일시 중단 플래그

    // ── CHANNEL_SYNC 주기 송신 게이트 상태 ───────────────────────────────
    // periodic=true 경로는 단일 스레드(CLI 메인루프 또는 GUI 렌더루프)에서만
    // 호출된다는 가정 — 주기 호출부가 추가되면 이 비원자 멤버 가정이 깨짐.
    uint64_t chsync_last_hash_ = 0;
    std::chrono::steady_clock::time_point chsync_last_send_{};
    std::chrono::steady_clock::time_point chsync_relay_last_{};
    std::atomic<bool> chsync_force_{true};  // 신규 JOIN AUTH 시 즉시 시드 (client 스레드에서 set)
public:
    std::atomic<bool> fftmeta_force_{true}; // 신규 JOIN AUTH 시 FFT_META 즉시 재송신
private:

    // ── Traffic stats ────────────────────────────────────────────────────
public:
    struct NetStats {
        uint64_t tx_bytes  = 0;  // 총 송신
        uint64_t rx_bytes  = 0;  // 총 수신
        uint64_t drops     = 0;  // 드롭 패킷
        size_t   q_fft     = 0;  // 현재 FFT 큐 합계
        size_t   q_audio   = 0;  // 현재 오디오 큐 합계
    };
    NetStats collect_stats() const {
        NetStats s;
        std::lock_guard<std::mutex> lk(clients_mtx_);
        for(auto& c : clients_){
            s.tx_bytes += c->stat_tx.load(std::memory_order_relaxed);
            s.drops    += c->stat_drops.load(std::memory_order_relaxed);
            {std::lock_guard<std::mutex> qlk(c->send_mtx);  s.q_fft   += c->send_queue.size();}
            {std::lock_guard<std::mutex> qlk(c->audio_mtx); s.q_audio += c->audio_queue.size();}
        }
        s.rx_bytes = stat_rx_bytes_.load(std::memory_order_relaxed);
        return s;
    }

private:
    std::atomic<uint64_t> stat_rx_bytes_{0};  // 총 수신 바이트

    char    host_name_[32] = {};
    uint8_t host_tier_     = 1;
    int  server_fd_ = -1;
    int  listen_port_ = 0;
    std::atomic<bool> running_{false};
    std::atomic<int>  relay_client_count_{0};  // inject_fd로 추가된 relay 클라이언트 수
    std::thread accept_thr_;

    mutable std::mutex            clients_mtx_;
    std::vector<std::shared_ptr<ClientConn>> clients_;
    std::atomic<uint8_t>          next_idx_{1};

    // ── Opus 오디오 인코더 (per-ch_idx) ───────────────────────────────────
    // send_audio 가 256샘플씩 받아 960샘플(20ms)로 리버퍼 후 Opus 인코딩.
    // 콜러(dem_worker/DMR)는 ch.ext_audio 인터록으로 ch_idx 당 한 스레드만 전송하나
    // DMR on/off 핸드오프 순간 두 스레드가 겹칠 수 있어 per-slot mutex 로 보호.
    // OpusEncoder* 를 헤더에 노출 안 하려고 void* 저장 (net_server.cpp 에서 캐스팅).
    void*              audio_enc_[MAX_CHANNELS]     = {};
    std::vector<float> audio_acc_[MAX_CHANNELS];
    std::mutex         audio_enc_mtx_[MAX_CHANNELS];
    void free_audio_encoders();   // stop() 에서 호출
    // 완성된 오디오 패킷 1개를 relay + 매칭 클라이언트로 방출 (raw/opus 공용)
    void emit_audio(uint32_t op_mask, uint8_t ch_idx, int8_t pan,
                    const uint8_t* body, uint32_t body_len, uint32_t n_field);

    void accept_loop();
    void client_loop(std::shared_ptr<ClientConn> c);
    void handle_packet(std::shared_ptr<ClientConn> c,
                       PacketType type,
                       const uint8_t* payload, uint32_t len);
    void send_to(ClientConn& c, PacketType type,
                 const void* payload, uint32_t len);
    void drop_client(std::shared_ptr<ClientConn> c);
};