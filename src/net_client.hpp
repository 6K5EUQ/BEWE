#pragma once
#include "config.hpp"
#include "net_protocol.hpp"
#include "channel.hpp"
#include <string>
#include <vector>
#include <deque>
#include <tuple>
#include <thread>
#include <mutex>
#include <atomic>
#include <functional>
#include <netinet/in.h>

// ── Net audio ring per channel (with jitter buffer) ──────────────────────
struct NetAudioRing {
    static constexpr size_t SZ   = 32768;
    static constexpr size_t MASK = SZ - 1;
    // 재생 시작 전 최소 축적량 (48kHz 기준 ~50ms). 기본값은 종전과 동일하다.
    //
    // KrakenSDR HOST 는 heimdall 이 437 ms 마다 1 M 샘플을 버스트로 주므로 오디오도
    // 그 리듬으로 나온다. 50 ms 버퍼로는 버스트 사이를 못 버텨 매 프레임 언더런이
    // 나고, 그게 "뚝뚝 끊김"으로 들린다. 그래서 HOST 하드웨어에 따라 런타임에
    // 늘릴 수 있게 static(전역) 으로 둔다 — 채널마다 다를 이유가 없고, HB 의
    // remote_hw 하나로 전 채널이 같이 바뀐다.
    static size_t JITTER_FILL;    // 기본 2400 (~50 ms)
    static size_t JITTER_MAX;     // 기본 7200 (~150 ms)
    // HOST 하드웨어 종류(HB remote_hw: 3=KrakenSDR)에 맞춰 버퍼 목표치를 잡는다.
    // 값이 그대로면 아무것도 안 한다 — 재생 중 파라미터가 흔들리지 않게.
    // JITTER_MAX 는 링 용량(SZ) 안에 있어야 한다. 넘으면 avail 이 그 값에
    // 영영 도달하지 못해 지연 상한이 사라지고, 밀린 오디오가 계속 쌓인다.
    static void set_profile_for_hw(uint8_t hw_type){
        const size_t fill = (hw_type == 3) ? 24000 : 2400;   // Kraken ~500 ms, 그 외 ~50 ms
        if(fill == JITTER_FILL) return;
        JITTER_FILL = fill;
        size_t mx = fill * 3;                                 // 목표 상한 (~3배)
        if(mx > SZ - SZ/8) mx = SZ - SZ/8;                    // 링 여유 12.5% 확보
        JITTER_MAX = mx;
    }

    float                   buf[SZ]{};
    int8_t                  pan[SZ]{};
    std::atomic<size_t>     wp{0}, rp{0};
    bool                    primed = false; // jitter buffer 축적 완료 여부

    std::atomic<uint64_t> stat_underruns{0};  // 언더런 횟수
    std::atomic<uint64_t> stat_drops{0};      // 누적 지연으로 건너뛴 샘플 수

    void push(float v, int8_t p){
        size_t w = wp.load(std::memory_order_relaxed);
        buf[w & MASK] = v;
        pan[w & MASK] = p;
        wp.store(w+1, std::memory_order_release);
    }

    // jitter buffer를 거쳐 pop
    // primed 전: 데이터가 JITTER_FILL 이상 쌓일 때까지 false 반환
    // primed 후: 정상 pop. 언더런 시 primed 해제 → 재축적
    // 재축적 완료 / 정상 재생 중 avail이 JITTER_MAX 초과하면 오래된 샘플 폐기 (돌이표 방지)
    bool pop(float& v, int8_t& p){
        size_t w = wp.load(std::memory_order_acquire);
        size_t r = rp.load(std::memory_order_relaxed);
        size_t avail = w - r;

        if(!primed){
            if(avail < JITTER_FILL) return false;
            // 재축적 완료 시점에 너무 많이 쌓였으면 최신 JITTER_FILL만 남기고 폐기
            if(avail > JITTER_FILL){
                size_t new_r = w - JITTER_FILL;
                stat_drops.fetch_add(avail - JITTER_FILL, std::memory_order_relaxed);
                rp.store(new_r, std::memory_order_release);
                r = new_r; avail = JITTER_FILL;
            }
            primed = true;
        }
        if(avail == 0){
            // 언더런: 재축적 모드로 전환
            primed = false;
            stat_underruns.fetch_add(1, std::memory_order_relaxed);
            return false;
        }
        // 정상 재생 중에도 점진적 누적 감지 시 최신 구간으로 점프
        if(avail > JITTER_MAX){
            size_t new_r = w - JITTER_FILL;
            stat_drops.fetch_add(avail - JITTER_FILL, std::memory_order_relaxed);
            rp.store(new_r, std::memory_order_release);
            r = new_r;
        }
        v = buf[r & MASK]; p = pan[r & MASK];
        rp.store(r+1, std::memory_order_release);
        return true;
    }

    void clear(){
        rp.store(wp.load(std::memory_order_acquire));
        primed = false;
    }
};

// ── NetClient ─────────────────────────────────────────────────────────────
class NetClient {
public:
    ~NetClient();
    // ── Connection (relay only) ─────────────────────────────────────────
    bool connect_fd(int fd, const char* id, const char* pw, uint8_t tier);
    void disconnect();
    bool is_connected() const { return connected_.load(); }

    // ── Remote FFT data (written by recv thread, read by UI) ─────────────
    // UI calls pop_fft_frame() to get buffered frames (1s delay for smooth playback)
    struct FftFrame {
        std::vector<float> data;
        uint64_t cf_hz;
        uint32_t sr;
        uint32_t fft_sz;
        float    pmin, pmax;
        int64_t  wall_time;  // seconds since epoch
        int64_t  recv_us;    // steady_clock microseconds at receive time
        int64_t  iq_write_sample = 0;   // HOST IQ 좌표 (region_save용)
        int64_t  iq_total_samples = 0;  // HOST 롤링 버퍼 용량
        uint32_t fft_input_size = 0;    // HOST 실제 입력 FFT 크기 (0 = 구 HOST, pad 역산 폴백)
    };

    mutable std::mutex   fft_mtx;
    // Legacy single-frame access (kept for compatibility)
    std::vector<float>   fft_data;
    uint64_t             cf_hz   = 0;
    uint32_t             sr      = 0;
    uint16_t             fft_sz  = 0;
    float                pmin    = -80.f, pmax = 0.f;
    std::atomic<int>     fft_seq{0};   // incremented each new buffered frame
    // HOST 가 FFT_META 로 알려준 실제 입력 FFT 크기 (0 = 구 HOST → pad 역산 폴백)
    std::atomic<uint32_t> host_fft_input_size{0};

    // Buffer queue: recv thread enqueues, UI dequeues after DISPLAY_DELAY_US
    static constexpr int64_t DISPLAY_DELAY_US = 50'000;  // 50ms
    static constexpr size_t  FFT_QUEUE_MAX     = 512;        // max buffered frames

    // Returns true if a frame was dequeued (ready to display)
    bool pop_fft_frame(FftFrame& out);

    // ── HW status (from STATUS packets) ──────────────────────────────────
    // ── File transfer receive state ───────────────────────────────────────
    struct FileRecv {
        std::string filename;
        uint64_t    total_bytes = 0;
        uint64_t    recv_bytes  = 0;
        uint8_t     transfer_id = 0;
        bool        done        = false;
        std::string save_path;
        FILE*       fp          = nullptr;
    };
    std::mutex              file_recv_mtx;
    std::vector<FileRecv>   file_recv_list;  // history for STAT display

    int64_t               fft_wall_time = 0;  // wall_time from last FFT frame
    std::atomic<float>    remote_cf_mhz{450.f};
    std::atomic<float>    remote_gain_db{0.f};
    std::atomic<uint32_t> remote_sr{0};
    std::atomic<uint8_t>  remote_hw{0};

    // Heartbeat state: 0=OK, 1=CHASSIS_RESETTING, 2=SPECTRUM_PAUSED; -1=no HB yet
    std::atomic<int>      host_state{-1};
    std::atomic<uint8_t>  remote_sdr_temp_c{0};      // HOST SDR 온도 (°C, 0=미측정)
    std::atomic<uint8_t>  remote_sdr_state{0};        // 0=OK, 1=stream error
    std::atomic<uint8_t>  remote_df_state{0};         // HOST DF: 0=불가 1=가능 2=준비중/측정중
    std::atomic<int8_t>   remote_df_snr_thr{10};      // HOST 의 DF SNR 임계 (dB)
    std::atomic<uint8_t>  remote_iq_on{0};            // HOST IQ 롤링 상태 (0=off, 1=on)
    std::atomic<uint8_t>  remote_host_cpu{0};          // HOST CPU %
    std::atomic<uint8_t>  remote_host_ram{0};          // HOST RAM %
    std::atomic<uint8_t>  remote_host_cpu_temp{0};     // HOST CPU 온도 °C
    std::atomic<uint8_t>  remote_host_bat{255};        // HOST 배터리 % (255=읽을 값 없음)
    std::atomic<uint8_t>  remote_host_bat_ac{2};       // 0=방전 중, 1=AC 연결, 2=알 수 없음
    std::atomic<uint8_t>  remote_uplink_kind{0};       // HOST 상행 0=미상 1=LTE 2=WiFi 3=유선
    std::atomic<uint8_t>  remote_uplink_bars{255};     // HOST 상행 신호 0~5, 255=세기 없음
    std::atomic<uint8_t>  remote_fpga_state{0};        // HOST BladeRF FPGA 스펙트럼 모드: 0=꺼짐 1=켜짐 2=전환중
    std::atomic<uint32_t> remote_host_up_x100{0};      // HOST→Central 업로드 (0.01 KB/s 단위)
    // ── 디스크 여유공간 (DISK_STAT 패킷 수신 시 갱신, JOIN UI 표시용) ──
    std::atomic<uint64_t> remote_host_disk_free{0};
    std::atomic<uint64_t> remote_host_disk_total{0};
    std::atomic<uint64_t> remote_central_disk_free{0};
    std::atomic<uint64_t> remote_central_disk_total{0};
    // steady_clock 의 epoch 기준 초. glfwGetTime() 과 비교하면 안 된다 — 그쪽은
    // GLFW 초기화 시점부터 세므로 두 값의 차가 부팅시각만큼 어긋난다.
    std::atomic<double>   last_heartbeat_time{0.0};  // steady_clock at last HB
    std::mutex            remote_antenna_mtx;
    char                  remote_antenna[32] = {};    // HOST의 안테나 (HB 수신 시 갱신)
    char                  remote_sdr_kind[16] = {};   // HOST의 SDR 모델명 (HB 수신 시 갱신)

    // ── Channel sync (from CHANNEL_SYNC packets) ──────────────────────────
    // Applied directly to a FFTViewer's channels array via callback
    std::function<void(const PktChannelSync&)> on_channel_sync;
    // 모듈 파이프: HOST→JOIN MODULE_PIPE 수신 (payload = PktModulePipe+data)
    std::function<void(const uint8_t*, uint32_t)> on_module_pipe;
    std::function<void(const PktSchedSync&)>   on_sched_sync;
    std::function<void(const PktBandPlan&)>    on_band_plan;
    std::function<void(const PktBandCatSync&)> on_band_cat;
    // Long Waterfall — file list + chunk-stream callback (data may span multiple chunks).
    std::function<void(const PktLwfList&)>     on_lwf_list;
    // payload includes header (PktLwfDlData) followed by chunk_bytes raw.
    std::function<void(const PktLwfDlData&, const uint8_t* /*chunk*/, uint32_t /*chunk_len*/)> on_lwf_dl_data;
    // ── SIGINT Mission System ────────────────────────────────────────────
    std::function<void(const PktMissionSync&)> on_mission_sync;

    // ── Mission File Archive (Central-centric, v3.8.0) ──────────────────
    // List response: (page header, entries). is_last_page in page header.
    std::function<void(const PktMissionFileList&,
                       const std::vector<MissionFileEntry>&)> on_mission_file_list;
    // Download chunk: header + raw bytes (chunk_bytes). Caller buffers / writes to downloads/.
    std::function<void(const PktMissionFileDlData&,
                       const uint8_t* /*chunk*/, uint32_t /*chunk_len*/)> on_mission_file_dl_data;
    // PUSH ACK (HOST-side only; JOIN ignores).
    std::function<void(const PktMissionFilePushAck&)> on_mission_file_push_ack;
    // v13.4 — 다른 station 의 미션 메타 응답 (found=0 이면 캐시 없음).
    std::function<void(const PktMissionSyncFor&)> on_mission_sync_for;

    // 콜백 등록 전에 도착한 BAND_PLAN_SYNC / BAND_CAT_SYNC 보관 (race 방지)
    std::mutex                     band_plan_pending_mtx;
    std::unique_ptr<PktBandPlan>   band_plan_pending;
    std::mutex                     band_cat_pending_mtx;
    std::unique_ptr<PktBandCatSync> band_cat_pending;
    void flush_pending_band_plan();  // 콜백 등록 직후 호출
    void flush_pending_band_cat();
    std::function<void(const PktWfEvent&)>     on_wf_event;
    std::function<void(const std::string& name, uint64_t total)> on_file_meta;
    std::function<void(const std::string& name, uint64_t done, uint64_t total)> on_file_progress;
    std::function<void(const std::string& path,
                       const std::string& name)> on_file_done;
    // DB 업로드(JOIN→HOST→Central) 진행률
    std::function<void(const std::string& name, uint64_t done, uint64_t total)> on_db_upload_progress;
    std::function<void(const std::string& name)> on_db_upload_done;
    // Optional: override save directory for incoming file (return "" to use default)
    std::function<std::string(const std::string& filename)> on_get_save_dir;
    std::function<void(bool allowed)> on_region_response;
    // IQ_PROGRESS: HOST→relay→JOIN 파이프 전송 진행상황 (phase: 0=REC,1=Transferring,2=Done)
    std::function<void(const PktIqProgress&)> on_iq_progress;
    // IQ_CHUNK: HOST→central MUX→JOIN 청크 스트리밍 수신
    std::function<void(uint32_t req_id, uint32_t seq,
                       const char* filename, uint64_t filesize, uint32_t sample_rate,
                       const uint8_t* data, uint32_t data_len)> on_iq_chunk;

    // ── Operator list ─────────────────────────────────────────────────────
    mutable std::mutex   op_mtx;
    PktOperatorList      op_list{};
    std::atomic<bool>    op_list_updated{false};

    // ── Audio rings (one per channel) ─────────────────────────────────────
    NetAudioRing audio[MAX_CHANNELS];
    // per-ch Opus 디코더 (opus 프레임 수신 시 lazy 생성). recv 스레드 단독 접근이라
    // 락 불필요. OpusDecoder* 를 헤더에 노출 안 하려고 void* 저장 (.cpp 에서 캐스팅).
    // recv 스레드 join 후 disconnect()/dtor 에서 free_audio_decoders() 로 해제.
    void* audio_dec[MAX_CHANNELS] = {};
    void  free_audio_decoders();

    // ── 모듈 파이프 송신 (JOIN→HOST) ──────────────────────────────────────
    bool send_module_pipe(const void* payload, uint32_t len){
        return raw_send(PacketType::MODULE_PIPE, payload, len);
    }

    // ── Chat ──────────────────────────────────────────────────────────────
    // is_error 는 와이어에 없다 — 로컬에서 만든 시스템/거절 메시지를 빨갛게
    // 그리기 위한 표시용 필드다 (수신 CHAT 패킷은 항상 false).
    struct ChatMsg { char from[32]; char msg[256]; bool is_error = false; };
    std::mutex              chat_mtx;
    std::vector<ChatMsg>    chat_log;
    static constexpr int    CHAT_LOG_MAX = 200;
    std::atomic<bool>       chat_updated{false};

    // JOIN이 수직바를 왼쪽 끝으로 밀면 FFT 수신을 멈춤 (서버로부터 패킷 미사용)
    std::atomic<bool> fft_recv_enabled{true};

    // ── Traffic stats ────────────────────────────────────────────────────
    std::atomic<uint64_t> stat_rx_bytes{0};   // 총 수신 바이트
    std::atomic<uint64_t> stat_tx_bytes{0};   // 총 송신 바이트
    // JOIN 주기 STATS 출력용 누적(타입별 RX 바이트)
    std::atomic<uint64_t> stat_rx_fft_bytes{0};
    std::atomic<uint64_t> stat_rx_audio_bytes{0};
    std::atomic<uint64_t> stat_rx_hb_bytes{0};
    std::atomic<uint64_t> stat_rx_db_bytes{0};  // DB 파일 송수신 (DB_SAVE_* / DB_DOWNLOAD_*)
    std::atomic<uint64_t> stat_tx_db_bytes{0};  // 업로드 측 누적 (cmd_db_save 호출 시 추적)
    std::atomic<uint64_t> stat_rx_file_bytes{0};  // MISSION_FILE_DL_DATA (미션 파일 다운로드 청크)
    std::string           stat_room_id;        // JOIN 접속 station_id

    struct NetStats {
        uint64_t rx_bytes    = 0;
        uint64_t tx_bytes    = 0;
        uint64_t underruns   = 0;   // 전체 채널 언더런 합계
        uint64_t drops       = 0;   // 전체 채널 drop 샘플 합계 (지연 누적 폐기)
        size_t   jitter_fill = 0;   // 현재 지터버퍼 샘플 수 (max across channels)
    };
    NetStats collect_stats() const {
        NetStats s;
        s.rx_bytes = stat_rx_bytes.load(std::memory_order_relaxed);
        s.tx_bytes = stat_tx_bytes.load(std::memory_order_relaxed);
        for(int i = 0; i < MAX_CHANNELS; i++){
            s.underruns += audio[i].stat_underruns.load(std::memory_order_relaxed);
            s.drops     += audio[i].stat_drops.load(std::memory_order_relaxed);
            size_t avail = audio[i].wp.load(std::memory_order_relaxed)
                         - audio[i].rp.load(std::memory_order_relaxed);
            if(avail > s.jitter_fill) s.jitter_fill = avail;
        }
        return s;
    }

    // ── Auth result ───────────────────────────────────────────────────────
    uint8_t my_op_index = 0;
    uint8_t my_tier     = 0;
    char    my_name[32] = {};

    // ── Commands to server ────────────────────────────────────────────────
    bool send_cmd(const PktCmd& cmd);
    bool send_chat(const char* msg);

    // Convenience helpers
    bool cmd_set_freq(float cf_mhz);
    bool cmd_set_gain(float db);
    bool cmd_create_ch(int idx, float s, float e);
    bool cmd_delete_ch(int idx);
    bool cmd_set_ch_mode(int idx, int mode);
    bool cmd_set_sq_thresh(int idx, float thr);
    bool cmd_set_autoscale();
    bool cmd_set_ch_detect(int idx, bool on);
    bool cmd_df_measure(int dnum, bool from_auto = false);
    bool send_df_config(const PktDfConfig& c);
    // HOST 가 방송한 정본 DF 설정. JOIN 패널이 이걸 그린다.
    std::mutex   df_cfg_mtx;
    PktDfConfig  df_cfg{};
    std::atomic<bool> df_cfg_valid{false};

    // 캘리브레이션. 명령은 JOIN -> HOST, 요약은 HOST -> JOIN 정본이다.
    bool send_df_calib(const PktDfCalib& c);
    std::mutex   df_cal_mtx;
    PktDfCalib   df_cal{};
    std::atomic<bool> df_cal_valid{false};

    // ── HOST 가 방송한 DF 측정 결과 (DF_RESULT 0x60) ──────────────────────
    // 한 칸 슬롯 + 세대 카운터. UI 는 seq 변화를 보고 소비한다 — 큐를 두면
    // 패널이 닫혀 있는 동안 쌓였다가 열 때 한꺼번에 쏟아진다.
    std::mutex            df_res_mtx;
    PktDfResult           df_res{};
    uint8_t               df_res_spec[360] = {};
    std::atomic<uint32_t> df_res_seq{0};

    // ── HOST 의 heimdall DAQ 판독 (DF_STATUS 0x61) ────────────────────────
    // Kraken HOST 만 2초 주기로 보낸다. df_stat_ms 가 낡으면(6초) df_get_live 가
    // 빈 구조체를 돌려준다 — 죽은 HOST 가 살아 보이면 안 된다.
    std::mutex            df_stat_mtx;
    PktDfStatus           df_stat{};
    std::atomic<int64_t>  df_stat_ms{0};
    bool cmd_toggle_recv(int ch_idx, bool enable);
    bool cmd_toggle_fft_recv(bool enable);  // central에서 이 JOIN으로 FFT 송신 토글 (audio/HB 무관)
    bool cmd_update_ch_range(int idx, float s, float e);
    bool cmd_toggle_tm_iq();
    bool cmd_request_region(int32_t fft_top, int32_t fft_bot,
                             float freq_lo, float freq_hi,
                             int64_t time_start_ms, int64_t time_end_ms,
                             int64_t samp_start=0, int64_t samp_end=0);
    bool cmd_chassis_reset();            // JOIN → HOST: trigger chassis 1 reset
    bool cmd_net_reset();               // JOIN → HOST: trigger chassis 2 (net-only) reset
    bool cmd_rx_stop();                   // JOIN → HOST: /rx stop
    bool cmd_rx_start();                  // JOIN → HOST: /rx start
    bool cmd_set_fft_size(uint32_t size); // JOIN → HOST: FFT 크기 변경
    bool cmd_set_sr(float msps);          // JOIN → HOST: SR 변경
    bool cmd_set_antenna(const char* antenna);  // bidirectional: antenna text
    bool cmd_set_hw(const char* sdr_name);       // JOIN → server: switch HOST SDR runtime
    bool cmd_band_add(float freq_lo_mhz, float freq_hi_mhz, uint8_t category,
                      const char* label, const char* description);
    bool cmd_band_remove(float freq_lo_mhz, float freq_hi_mhz);
    bool cmd_band_update(float freq_lo_mhz, float freq_hi_mhz, uint8_t category,
                         const char* label, const char* description);
    bool cmd_band_cat_upsert(uint8_t id, const char* name, uint8_t r, uint8_t g, uint8_t b);
    bool cmd_band_cat_delete(uint8_t id);
    bool cmd_db_delete(const char* filename, const char* operator_name);
    bool cmd_db_set_note(const char* filename, const char* note);
    bool cmd_db_download(const char* filename, const char* operator_name);
    bool cmd_report_add(const char* filename, const char* info_data);
    bool cmd_db_save(const char* filepath, const char* operator_name);
    bool cmd_request_db_list();           // JOIN → Central: refresh DB list

    // ── Signal Library / Emitter DB (JOIN ↔ Central) ────────────────────
    bool cmd_emitter_list_req(uint16_t off, uint16_t lim);
    bool cmd_emitter_upsert(const PktEmitterUpsert& up);
    bool cmd_emitter_delete(const char* emitter_uid);
    bool cmd_sighting_list_req(const char* emitter_uid_filter, uint16_t off, uint16_t lim);
    bool cmd_sighting_link(const char* sighting_id, const char* emitter_uid,
                           uint8_t action, const char* editor);

    // ── SIGINT Mission ──────────────────────────────────────────────────
    bool send_mission_start();
    bool send_mission_end();
    bool send_mission_delete(int year, const char* code);
    bool send_mission_list_req();

    // ── Mission File Archive ────────────────────────────────────────────
    // HOST → Central: 파일 transfer 시작/청크. info_data는 .info 사이드카에 그대로 저장.
    bool send_mission_file_push_meta(const MissionFileKey& key,
                                     uint64_t total_bytes,
                                     uint8_t transfer_id,
                                     uint8_t mode,
                                     const char* info_data);
    bool send_mission_file_push_data(uint8_t transfer_id,
                                     uint64_t offset,
                                     const uint8_t* data, uint32_t chunk_bytes,
                                     bool is_last);
    // any → Central: 미션 단위 파일 브라우저용. station/code/year/subdir = 0/"" → wildcard.
    bool send_mission_file_list_req(const char* station, uint16_t year,
                                    const char* code, uint8_t subdir);
    bool send_mission_file_dl_req(const MissionFileKey& key, uint64_t start_offset = 0);
    // v13.4 — 지정 station 의 미션 메타 요청 (MISSION_SYNC 는 접속 room 것만 오므로).
    bool send_mission_sync_req(const char* station);
    bool send_mission_file_delete(const MissionFileKey& key);
    bool send_mission_file_set_note(const MissionFileKey& key, const char* note);
    // v13.15 — 아카이브 파일을 Central 내부에서 DB 로 복사 (다운로드 후 재업로드 불필요)
    bool send_db_save_from_archive(const MissionFileKey& key, const char* operator_name);

    // DB list received from Central
    std::function<void(const std::vector<DbFileEntry>&)> on_db_list;
    // DB download data from Central
    std::function<void(const PktDbDownloadData*, const uint8_t*, uint32_t)> on_db_download_data;
    // DB download .info from Central (도착 순서: .info → .wav 청크들)
    std::function<void(const PktDbDownloadInfo*)> on_db_download_info;
    // Signal Library received from Central
    std::function<void(const PktEmitterList&, const std::vector<PktEmitterEntry>&)> on_emitter_list;
    std::function<void(const PktSightingList&, const std::vector<PktSightingEntry>&)> on_sighting_list;

private:
    int  fd_ = -1;
    std::atomic<bool> connected_{false};
    std::thread       recv_thr_;

    mutable std::mutex send_mtx_;

    // FFT buffer queue (1s delay)
    std::mutex              fft_queue_mtx_;
    std::deque<FftFrame>    fft_queue_;

    void recv_loop();
    void handle_packet(PacketType type, const uint8_t* payload, uint32_t len);
    bool raw_send(PacketType type, const void* payload, uint32_t len);
};