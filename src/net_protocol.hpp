#pragma once
#include <cstdint>
#include <cstring>
#include <cstdlib>
#include <cstddef>
#include <cerrno>
#include <atomic>
#include <chrono>
#include <vector>
#include <sys/socket.h>
#include <unistd.h>

// ── 누적 바이트 카운터 → KB/s 레이트 샘플러 ──────────────────────────────
// UI/HB 에서 주기 호출. 창(window)이 min_win_sec 미만이면 직전 값 유지.
// 누적 카운터는 read-only 로만 참조 — 기존 통계 로거와 간섭 없음.
struct ByteRateMeter {
    double   kbps = 0.0;
    double   sample(uint64_t total_bytes, double min_win_sec = 1.0){
        auto now = std::chrono::steady_clock::now();
        if(!started_){ started_ = true; last_ = now; prev_ = total_bytes; return kbps; }
        double win = std::chrono::duration<double>(now - last_).count();
        if(win < min_win_sec) return kbps;
        // 카운터 리셋(재연결) 방어 — 음수 델타면 0 으로 재기준
        uint64_t d = (total_bytes >= prev_) ? (total_bytes - prev_) : 0;
        kbps = (double)d / win / 1024.0;
        last_ = now; prev_ = total_bytes;
        return kbps;
    }
    void reset(){ started_ = false; kbps = 0.0; prev_ = 0; }
private:
    bool     started_ = false;
    uint64_t prev_    = 0;
    std::chrono::steady_clock::time_point last_{};
};

// KB/s → heartbeat 전송용 0.01KB/s 정수. double 로 클램프 후 캐스팅 —
// float→uint32 직캐스팅은 범위초과/NaN 시 UB(쓰레기값) 라서 반드시 경유.
inline uint32_t kbps_to_x100(double kbps){
    if(!(kbps > 0.0)) return 0;                      // 음수·NaN → 0
    double x = kbps * 100.0;
    if(x >= 4294967295.0) return 4294967295u;        // +inf 포함 포화
    return (uint32_t)x;
}

// ── Magic & version ───────────────────────────────────────────────────────
static constexpr uint8_t BEWE_MAGIC[4] = {'B','E','W','E'};
static constexpr uint16_t BEWE_PROTO_VER = 1;
static constexpr int      BEWE_DEFAULT_PORT = 7701;

// ── Packet types ──────────────────────────────────────────────────────────
enum class PacketType : uint8_t {
    AUTH_REQ       = 0x01,  // client → server
    AUTH_ACK       = 0x02,  // server → client
    FFT_FRAME      = 0x03,  // server → all clients (broadcast)
    AUDIO_FRAME    = 0x04,  // server → specific operator(s)
    CMD            = 0x05,  // client → server
    CMD_ACK        = 0x06,  // server → client
    CHAT           = 0x07,  // bidirectional
    STATUS         = 0x08,  // server → all clients
    OPERATOR_LIST  = 0x09,  // server → all clients
    CHANNEL_SYNC   = 0x0A,  // server → all clients
    DISCONNECT     = 0x0B,
    WF_EVENT       = 0x0C,  // server → all: waterfall time/event tag
    FILE_DATA        = 0x0D,  // server → client: region file transfer chunk
    FILE_META        = 0x0E,  // server → client: file transfer start info
    REGION_RESPONSE  = 0x0F,  // server → client: region request allow/deny
    HEARTBEAT          = 0x14,  // server → all clients: 3s keepalive + state
    DISK_STAT          = 0x15,  // HOST/Central → all: periodic disk free/total broadcast
    IQ_PROGRESS        = 0x16,  // server → all: IQ 파일 전송 진행상황 (REC/Transferring/Done)
    IQ_CHUNK           = 0x20,  // HOST → JOIN (MUX): IQ 파일 청크 전송
    REPORT_ADD         = 0x23,  // client → central: ingest report into emitter DB
    DB_SAVE_META       = 0x24,  // client → server: save file+info to DB
    DB_SAVE_DATA       = 0x25,  // client → server: DB file data chunk
    DB_LIST            = 0x26,  // central → all: database file list
    DB_DOWNLOAD_REQ    = 0x27,  // client → central: request DB file download
    DB_DOWNLOAD_DATA   = 0x28,  // central → client: DB file data chunk
    DB_DELETE_REQ      = 0x29,  // client → central: delete DB file
    DB_SET_NOTE        = 0x2A,  // client → central: update DB file note (사이드카 Note 갱신 + list 재방송)
    DB_DOWNLOAD_INFO   = 0x2D,  // central → client: DB file .info contents (sent before DATA)
    DB_LIST_REQ        = 0x2E,  // client → central: request DB list refresh
    SCHED_SYNC         = 0x30,  // server → all clients: scheduled recording list snapshot
    BAND_PLAN_SYNC     = 0x31,  // host → all clients: band plan (frequency allocation overlay)
    BAND_ADD           = 0x32,  // any → host: add band segment
    BAND_REMOVE        = 0x33,  // any → host: remove band segment (by freq_lo+hi)
    BAND_UPDATE        = 0x34,  // any → host: update band segment
    BAND_CAT_SYNC      = 0x35,  // host → all clients: band category list (id/name/color)
    BAND_CAT_UPSERT    = 0x36,  // any → host: insert/update one band category
    BAND_CAT_DELETE    = 0x37,  // any → host: delete one band category by id
    LWF_LIST_REQ       = 0x38,  // any → host: request long-waterfall file list
    LWF_LIST           = 0x39,  // host → client: long-waterfall file list
    LWF_DL_REQ         = 0x3A,  // any → host: download long-waterfall file by name
    LWF_DL_DATA        = 0x3B,  // host → client: (deprecated; reuses FILE_DATA)
    LWF_LIVE_START     = 0x3C,  // host → joins: start streaming current LIVE file
    LWF_LIVE_ROW       = 0x3D,  // host → joins: one row append to LIVE file
    LWF_LIVE_STOP      = 0x3E,  // host → joins: LIVE file rotated/closed
    LWF_LIVE_REQ       = 0x3F,  // any → host: opt-in request to start LIVE stream
    LWF_DELETE_REQ     = 0x40,  // any → host: delete a long-waterfall file by name

    // ── Signal Library / Emitter DB (central-managed) ─────────────────────
    EMITTER_LIST_REQ   = 0x41,  // client → central: 전체 emitter 목록 요청 (off/lim)
    EMITTER_LIST       = 0x42,  // central → all: emitter 목록 broadcast (페이지네이션)
    EMITTER_UPSERT     = 0x43,  // client → central: emitter create/update (이름·메모 등)
    EMITTER_DELETE     = 0x44,  // client → central: emitter 삭제 (자식 sighting은 unlink)
    SIGHTING_LIST_REQ  = 0x45,  // client → central: sighting 목록 (특정 emitter 또는 전체)
    SIGHTING_LIST      = 0x46,  // central → caller: sighting 목록 응답
    SIGHTING_LINK      = 0x47,  // client → central: confirm/reject/move/split sighting
    // ── SIGINT Mission System ────────────────────────────────────────────
    MISSION_SYNC       = 0x48,  // host → central → all: 미션 전체 스냅샷 (active + history)
    MISSION_START      = 0x49,  // any → host: 미션 시작 요청 (relay via central)
    MISSION_END        = 0x4A,  // any → host: 활성 미션 종료 요청
    MISSION_UPDATE     = 0x4B,  // any → host: 미션 메타데이터 업데이트 (notes 등)
    MISSION_LIST_REQ   = 0x4C,  // any → central: MISSION_SYNC 재발송 요청
    MISSION_DELETE     = 0x4D,  // any → host: 특정 미션 디렉토리/메타 삭제
    // ── Mission File Archive (Central-centric, station-keyed) ────────────
    MISSION_FILE_PUSH_META = 0x4E,  // host → central: 파일 업로드 시작 (transfer 선언)
    MISSION_FILE_PUSH_DATA = 0x4F,  // host → central: 파일 청크 (offset append)
    MISSION_FILE_LIST_REQ  = 0x50,  // any → central: station/year/code 파일 목록 요청
    MISSION_FILE_LIST      = 0x51,  // central → caller: 파일 목록 응답
    MISSION_FILE_DL_REQ    = 0x52,  // any → central: 파일 다운로드 요청
    MISSION_FILE_DL_DATA   = 0x53,  // central → caller: 다운로드 청크 (첫 청크에 .info)
    MISSION_FILE_DELETE    = 0x54,  // any → central: Central archive 파일 삭제
    MISSION_FILE_RENAME    = 0x55,  // any → central: Central archive 파일 이름 변경
    MISSION_FILE_PUSH_ACK  = 0x56,  // central → host: PUSH 전송 종료 ACK (HOST가 로컬 unlink 트리거)
    MISSION_FILE_SET_NOTE  = 0x57,  // any → central: archive 파일 note 갱신 (사이드카 Note + list 재발송)
    // ── Module data pipe (src/modules/ 선택형 모듈 공용 전송로) ─────────
    MODULE_PIPE            = 0x58,  // 양방향: PktModulePipe + payload (mod_id 다중화, Central opaque relay)
    FFT_META               = 0x59,  // HOST → JOIN: FFT 입력 크기 메타. 구 JOIN 은 미지 타입이라 무시
    // v13.4 — 크로스 스테이션 미션 메타 조회. 파일 목록(0x50)은 station 인자를 갖지만
    // MISSION_SYNC(0x48) 는 room 스코프라 남의 기지 메타를 볼 수 없었다.
    // 구 Central 은 0x5A 를 모르므로 응답이 없고, JOIN 은 메타 없음으로 표시한다 (안전).
    MISSION_SYNC_REQ       = 0x5A,  // JOIN → central: PktMissionSyncReq (station 지정)
    MISSION_SYNC_FOR       = 0x5B,  // central → caller: PktMissionSyncFor (station + PktMissionSync)

    // HIST 정합성 조회 (v13.12). HOST 가 정각 finalize 직후 "그 한 파일" 이 Central 에
    // 몇 행으로 들어갔는지 묻는다. 파일명이 아니라 헤더의 start_utc 로 식별한다 —
    // Central 은 스트림이 일찍 끊기면 끝시각 기준으로 이름을 지어(1800-1820) HOST 의
    // 이름(1800-1847)과 달라지기 때문이다. 구 Central 은 0x5C 를 몰라 응답이 없고,
    // HOST 는 "확인 불가" 로 보고 로컬본을 그대로 보존한다 (안전 측 실패).
    HIST_STAT_REQ          = 0x5C,  // host → central: PktHistStatReq
    HIST_STAT              = 0x5D,  // central → host: PktHistStat

    // 미션 아카이브 → DB 서버 내부 복사 (v13.15). 예전엔 JOIN 이 파일을 통째로
    // 내려받았다가 다시 올려야 했다 — 둘 다 Central 안에 있으므로 왕복이 통째로
    // 낭비다. 구 Central 은 0x5E 를 몰라 조용히 무시하고, JOIN 은 DB 목록이 안
    // 바뀌는 것으로 알게 된다 (안전 측 실패).
    DB_SAVE_FROM_ARCHIVE   = 0x5E,  // join/host → central: PktDbSaveFromArchive
    DF_CONFIG              = 0x5F,  // 양방향: PktDfConfig.
                                    //   HOST -> JOIN : 현재 DF 설정(정본) 방송
                                    //   JOIN -> HOST : 설정 변경 요청
                                    // DF 측정은 HOST 가 하므로 설정도 HOST 소유다.
                                    // JOIN 은 로컬에 반영하지 않고 요청만 보내고,
                                    // HOST 가 적용한 뒤 방송하는 값이 정본이 된다 —
                                    // 여러 JOIN 이 동시에 만져도 한 값으로 수렴한다.
    DF_RESULT              = 0x60,  // host → join: PktDfResult (+ 말미 360 B 스펙트럼)
    DF_STATUS              = 0x61,  // host → join: PktDfStatus. Kraken HOST 만 2초 주기
    DF_CALIB               = 0x62,  // 양방향: PktDfCalib.
                                    //   JOIN -> HOST : 캘리브 명령 (capture/clear/remove)
                                    //   HOST -> JOIN : 현재 캘리브 요약 (정본)
                                    // 보정 계수 자체는 HOST 에만 있다 — 36점 x 8소자
                                    // 복소수라 실어 나를 이유가 없고, 쓰는 쪽도 HOST 다.
};

// ── Packet header (9 bytes, packed) ──────────────────────────────────────
struct __attribute__((packed)) PktHdr {
    uint8_t  magic[4];
    uint8_t  type;      // PacketType
    uint32_t len;       // payload length (LE)
};
static constexpr int PKT_HDR_SIZE = sizeof(PktHdr);

// ── MODULE_PIPE ───────────────────────────────────────────────────────────
// 선택 설치형 모듈 (src/modules/<id>/) 의 공용 데이터 파이프.
// Central 이 컨트롤플레인: 채널 타깃 목록 집계, 크로스 스테이션 명령 라우팅,
// 상태 캐시/전파, 데이터 수집(일 단위 저장) + 구독 JOIN 팬아웃.
struct __attribute__((packed)) PktModulePipe {
    char     mod_id[8];   // 모듈 wire id, null-padded ("acars")
    uint8_t  kind;        // 아래 framework kind (0xF0+) — 모듈 자체 kind 는 0x01~0xEF
    uint8_t  _rsv[3];
    uint32_t data_len;    // 이 헤더 뒤에 붙는 데이터 길이
};

// framework kind (코어/Central 이 처리; 모듈은 payload 포맷만 소유)
// 0xF0~0xFF 소진 → 0xE4~0xEF 도 framework 예약 (모듈 자체 kind 는 0x01~0xE3)
enum : uint8_t {
    BEWE_MK_DDATA       = 0xE4,  // HOST→Central: MpDData+payload — 기지 간 중복 판정 대상 (Central 이 보류·비교 후 승자만 DATA 처럼 저장·팬아웃)
    BEWE_MK_DROP        = 0xE5,  // Central→진 HOST: MpDrop — 다른 기지가 같은 건을 더 좋게 받음 → 로컬 사본 삭제
    BEWE_MK_RARCH_META  = 0xE6,  // HOST→Central: MpRArchMeta — 하루치 통화 녹음(Opus) 묶음 push 시작
    BEWE_MK_RARCH_CHUNK = 0xE7,  // HOST→Central: 묶음 바이트 청크 (이미 Opus 압축 — zlib 안 씀)
    BEWE_MK_RARCH_DONE  = 0xE8,  // HOST→Central: 끝 → Central 이 날짜/기지별 폴더에 풀어 저장 후 ARCH_ACK
    BEWE_MK_ARCH_ACK    = 0xE9,  // Central→HOST: MpArchAck — 저장 완료 확인 (이게 와야 HOST 가 로컬 삭제)
    BEWE_MK_ARCH_META   = 0xEA,  // HOST→Central: MpArchMeta — 전일 JSONL 아카이브 push 시작
    BEWE_MK_ARCH_CHUNK  = 0xEB,  // HOST→Central: (zlib 압축) 파일 바이트 청크
    BEWE_MK_ARCH_DONE   = 0xEC,  // HOST→Central: push 끝 → Central 이 기지별/날짜별 저장
    BEWE_MK_HLIST_REQ   = 0xED,  // JOIN→Central: 과거 데이터 보유 날짜 목록 요청
    BEWE_MK_HLIST       = 0xEE,  // Central→JOIN: MpHistDate[n]
    BEWE_MK_HFETCH      = 0xEF,  // JOIN→Central: MpHFetch — 그 날짜 전 기지 데이터 (응답 = HIST_* stream_kind=2)
    BEWE_MK_CH_LIST_REQ = 0xF0,  // JOIN→Central: 전 스테이션 채널 타깃 목록 요청
    BEWE_MK_CH_LIST     = 0xF1,  // Central→JOIN(unicast): MpChEntry[n]
    BEWE_MK_SET         = 0xF2,  // JOIN→Central→해당 HOST: MpSet (디코드 on/off)
    BEWE_MK_STATE       = 0xF3,  // HOST→Central→전 JOIN: MpState (스테이션별 mask)
    BEWE_MK_DATA        = 0xF4,  // HOST→Central: MpData+payload (저장 + 구독자 팬아웃)
    BEWE_MK_RECV        = 0xF5,  // JOIN→Central: MpRecv (구독 on → 히스토리+라이브)
    BEWE_MK_HIST_META   = 0xF6,  // Central→JOIN: MpHistMeta
    BEWE_MK_HIST_CHUNK  = 0xF7,  // Central→JOIN: 저장 파일 바이트 청크
    BEWE_MK_HIST_DONE   = 0xF8,  // Central→JOIN: 끝
    BEWE_MK_CH_EDIT     = 0xF9,  // JOIN→Central→해당 HOST: MpChEdit (채널 center/bw/mode 변경, 전 유저 동기화)
    BEWE_MK_TUNE        = 0xFA,  // JOIN→Central→해당 HOST: MpTune (기지 하드웨어 CF/SR 변경; 0=그 필드 유지)
    BEWE_MK_REC_REQ     = 0xFB,  // JOIN→Central→해당 HOST: MpRecReq (통화 녹음 WAV 온디맨드 요청)
    BEWE_MK_REC_DATA    = 0xFC,  // HOST→Central→구독 JOIN: MpRecData + 바이트 청크 (WAV 회신)
    BEWE_MK_CH_ADD      = 0xFD,  // JOIN→Central→해당 HOST: MpChEdit (새 채널 생성 — HOST 가 빈 슬롯 선택; ch 무시, lo/hi/mode 사용)
    BEWE_MK_CH_DEL      = 0xFE,  // JOIN→Central→해당 HOST: MpChEdit (채널 삭제 — ch 로 지정)
    BEWE_MK_VHIST_REQ   = 0xFF,  // JOIN→Central: MpVHistReq (단일 대상 전체 이력 온디맨드 요청; 응답=HIST_* stream_kind=1)
};
struct __attribute__((packed)) MpSet      { char station[24]; uint8_t ch; uint8_t on; };
struct __attribute__((packed)) MpState    { char station[24]; uint64_t mask; };
// det: 0=detect 아님, 1=armed(탐색 중), 2=locked(신호 잡음). demod 패널의 Mode/State 표시에 쓴다.
struct __attribute__((packed)) MpChEntry  { char station[24]; uint8_t ch; uint8_t mode; uint8_t decode_on; uint8_t hold; uint8_t dnum; float lo, hi; float cf_mhz, sr_msps; uint32_t dec_count; uint32_t dec_runtime_s; uint8_t det; }; // hold:1=Holding; dnum=주파수정렬 표시번호; cf/sr=기지 튜닝; dec_count/runtime=HOST 측정 디코드 통계
static_assert(sizeof(MpChEntry) == 54, "MpChEntry wire size changed — rebuild HOST+JOIN+Central in lockstep");
struct __attribute__((packed)) MpChEdit   { char station[24]; uint8_t ch; uint8_t mode; uint8_t _r[2]; float lo, hi; };
struct __attribute__((packed)) MpTune     { char station[24]; float cf_mhz; float sr_msps; }; // 0 = 그 필드 변경 안 함
struct __attribute__((packed)) MpRecv     { uint8_t on; };
// total_bytes = CHUNK 으로 운반될 (압축된) 바이트 수. raw_bytes = 압축해제 후 원본 크기.
// raw_bytes==0 → 비압축(구버전 호환 경로). >0 → zlib(deflate) 압축본.
// stream_kind: 0=구독(오늘 요약/전체) — 라이브 버퍼링 후 합류. 1=단일 대상 온디맨드 이력 — 즉시 append.
//              2=과거 날짜 아카이브(HFETCH 응답) — 압축해제 후 [station 24B][u32 len][JSONL] 블록 반복.
// req_id: kind==2 일 때 HFETCH.gen 에코 (클라 세대 매칭 → 옛 날짜의 늦게 온 스트림 폐기). 그 외 0.
struct __attribute__((packed)) MpHistMeta { uint32_t total_bytes; uint32_t raw_bytes; uint32_t stream_kind; uint32_t req_id; };
// ── 과거 데이터 아카이브 (HOST 00시 push + JOIN 과거 조회) ──
struct __attribute__((packed)) MpArchMeta { char date[9]; uint8_t _r[3]; uint32_t total_bytes; uint32_t raw_bytes; }; // date="YYYYMMDD"
// 통화 녹음 하루치 묶음: 본문 = ("BRA1"[4] u32 count) 뒤에 (u8 namelen, name, u32 size, 데이터)*count. date="YYYYMMDD"(KST)
struct __attribute__((packed)) MpRArchMeta { char date[9]; uint8_t _r[3]; uint32_t total_bytes; uint32_t count; };
// what: 0=JSONL 아카이브(ARCH_DONE 응답) 1=녹음 묶음(RARCH_DONE 응답). ok=1 저장 성공. count=저장한 파일 수(JSONL 은 1)
struct __attribute__((packed)) MpArchAck  { char date[9]; uint8_t what; uint8_t ok; uint8_t _r; uint32_t count; uint32_t bytes; };
struct __attribute__((packed)) MpHistDate { char date[9]; uint8_t stations; uint8_t _r[2]; uint32_t bytes; };        // 날짜별 보유 요약
struct __attribute__((packed)) MpHFetch   { char date[9]; uint8_t _r[3]; uint32_t gen; };   // gen=클라 요청 세대
struct __attribute__((packed)) MpVHistReq { uint32_t key; };  // 대상 키 (AIS=MMSI). 그 대상의 오늘 전체 이력 요청
struct __attribute__((packed)) MpData     { char station[24]; };  // 뒤에 모듈 payload
// 중복 판정 봉투: key 같고 |f|<=tol_hz, |t|<=win_ms 이고 기지가 다르면 같은 건 → score 큰 쪽만 남김.
// Central 은 hold_ms 보류 후 승자를 MpData+payload 로 바꿔 저장·팬아웃 (payload 는 여전히 opaque).
struct __attribute__((packed)) MpDData    { char station[24]; uint32_t key; uint32_t tol_hz; uint32_t win_ms; uint32_t hold_ms;
                                            double f_hz; int64_t t_ms; float score; uint32_t _r; uint64_t ref; };  // 뒤에 모듈 payload
struct __attribute__((packed)) MpDrop     { char station[24]; uint64_t ref; };  // ref = 진 쪽 MpDData.ref
struct __attribute__((packed)) MpRecReq   { char station[24]; uint8_t ch; uint8_t _r[3]; uint64_t rec_id; };  // WAV 요청
struct __attribute__((packed)) MpRecData  { uint64_t rec_id; uint32_t total; uint32_t offset; uint32_t n; };  // 뒤에 n 바이트(WAV 청크); total=0 → 파일없음
// Central 저장 파일 (.dat) 레코드: u32 len + (MpData+payload) 반복

// ── AUTH_REQ ──────────────────────────────────────────────────────────────
struct __attribute__((packed)) PktAuthReq {
    char    id[32];
    char    pw[64];
    uint8_t tier;
};

// ── AUTH_ACK ──────────────────────────────────────────────────────────────
struct __attribute__((packed)) PktAuthAck {
    uint8_t ok;          // 1=success
    uint8_t op_index;    // 1-based operator index (0 if fail)
    char    reason[48];  // fail reason or "OK"
};

// ── FFT_FRAME ─────────────────────────────────────────────────────────────
// header followed by float[fft_size] (dB values)
// fft_size 의 상위 2비트 = 압축 플래그, 하위 30비트 = 실제 fft_size.
//   bit31 FFT_FLAG_QUANT_U8: payload 가 uint8 quantized — 4배 압축.
//     uint8 value v → dB = power_min + (v/255.0) * (power_max - power_min).
//   bit30 FFT_FLAG_ZSTD: payload 가 uint8 양자화본을 ZSTD_compress 한 것 (무손실 추가압축).
//     ZSTD 는 QUANT_U8 위에만 얹힘 (uint8[fft_size] 를 압축) — 둘 다 set 이 정상.
//     수신측은 ZSTD_decompress → uint8[fft_size] → 기존 dequant. HOST+JOIN 만 관여
//     (Central 은 payload opaque 릴레이). 구 JOIN 은 이 프레임을 조용히 버림 → v12 major.
//   bit29 FFT_FLAG_QUANT_U6: uint8 양자화본을 다시 6bit 로 팩한 것 (v13.2).
//     8bit(0.39dB/step) → 6bit(1.6dB/step). 실측 오차 평균 0.59dB — 워터폴 시각 손실 무시가능.
//     zstd 가 6bit 팩본을 훨씬 잘 압축 (2.22x → 3.76x). QUANT_U8|ZSTD 와 항상 함께 set.
//     구 JOIN 은 이 flag 를 모르지만 payload 길이가 fft_size 와 달라 프레임을 조용히 버린다.
//   두 플래그 clear 시 기존 float32 payload (구버전 호환).
static constexpr uint32_t FFT_FLAG_QUANT_U8 = 0x80000000u;
static constexpr uint32_t FFT_FLAG_ZSTD     = 0x40000000u;
static constexpr uint32_t FFT_FLAG_QUANT_U6 = 0x20000000u;
static constexpr uint32_t FFT_FFT_SIZE_MASK = 0x1FFFFFFFu;

// ── 6bit 팩/언팩 (uint8 양자화본 ↔ 6bit 비트스트림) ───────────────────────
// HOST(송신) / JOIN(수신) / Central(HIST 아카이브) 공용.
// 팩: 각 uint8 의 상위 6bit 만 남겨 연속 비트스트림으로. n 개 → (n*6+7)/8 바이트.
// 언팩: 6bit v → uint8 로 되돌림 (v<<2 | v>>4) — 0..63 을 0..255 로 균등 신장.
static inline size_t u6_packed_bytes(size_t n){ return (n * 6 + 7) / 8; }

static inline void u6_pack(const uint8_t* src, size_t n, uint8_t* dst){
    memset(dst, 0, u6_packed_bytes(n));
    for(size_t i = 0; i < n; i++){
        uint32_t v = (uint32_t)(src[i] >> 2);          // 8bit → 6bit
        size_t   b = i * 6;
        for(int k = 0; k < 6; k++)
            if(v & (1u << (5 - k)))
                dst[(b + k) >> 3] |= (uint8_t)(0x80 >> ((b + k) & 7));
    }
}

static inline void u6_unpack(const uint8_t* src, size_t n, uint8_t* dst){
    for(size_t i = 0; i < n; i++){
        uint32_t v = 0;
        size_t   b = i * 6;
        for(int k = 0; k < 6; k++){
            v <<= 1;
            if(src[(b + k) >> 3] & (uint8_t)(0x80 >> ((b + k) & 7))) v |= 1u;
        }
        dst[i] = (uint8_t)((v << 2) | (v >> 4));       // 6bit → 8bit 균등 신장
    }
}

struct __attribute__((packed)) PktFftFrame {
    uint64_t center_freq_hz;
    uint32_t sample_rate;
    uint32_t fft_size;          // MSB = FFT_FLAG_QUANT_U8 flag, 하위 31bit = 실제 fft_size
    float    power_min;
    float    power_max;
    int64_t  wall_time;  // unix timestamp (time_t), 0=none
    int64_t  iq_write_sample;   // HOST tm_iq_write_sample at broadcast (0=N/A)
    int64_t  iq_total_samples;  // HOST tm_iq_total_samples (rolling buffer capacity)
    // payload 따라옴: FFT_FLAG_QUANT_U8 set 이면 uint8[fft_size], 아니면 float[fft_size]
};
// 이 구조체는 절대 확장하지 말 것 — 크기가 바뀌면 구 JOIN 이 모든 FFT 프레임을 조용히
// 버린다(엄격한 size 검사). 새 메타는 FFT_META 처럼 별도 패킷 타입으로 보낸다.
static_assert(sizeof(PktFftFrame) == 48, "PktFftFrame wire size is frozen at 48B");

// ── FFT_META ──────────────────────────────────────────────────────────────
// HOST 의 실제 입력 FFT 크기(zero-pad 제외). 헤드리스 HOST 는 pad=1 로 돌기 때문에
// JOIN 이 fft_size/FFT_PAD_FACTOR 로 역산하면 틀린다(행 레이트·시간 매핑이 4배 어긋남).
// PktFftFrame 을 확장하면 구 JOIN 이 전 프레임을 버리므로 별도 타입으로 보낸다 —
// 구 JOIN 은 미지 타입이라 default 로 무시하고 기존 역산 폴백을 계속 쓴다(무해).
// 송신: JOIN auth 직후 1회 + fft_size 변경 시 + STATUS 와 함께 1초마다(재동기 보험).
struct __attribute__((packed)) PktFftMeta {
    uint32_t fft_input_size;   // 실제 입력 샘플 수 (윈도우 길이)
    uint32_t fft_size;         // padded 크기 (검증용 — 불일치 시 JOIN 이 무시)
};

// ── AUDIO_FRAME ───────────────────────────────────────────────────────────
// header followed by float[n_samples] PCM mono (raw), 또는 Opus 프레임 (압축).
// n_samples 의 MSB(0x80000000) 가 set 이면 payload 가 Opus 인코딩본 (48kHz mono,
// 20ms/960샘플 프레임). 이때 하위 31비트 = 디코드 후 샘플 수(960), payload 바이트
// 길이 = PktHdr.len - sizeof(PktAudioFrame). 수신측이 opus_decode_float 로 복원.
// MSB clear 시 기존 float32 raw PCM (구버전 호환). ch_idx/pan 오프셋은 불변이라
// Central mute 필터(ch_idx offset0 검사)는 그대로 동작. HOST 인코드/JOIN 디코드만
// 관여 — v12 major (구 JOIN 은 이 프레임을 조용히 버림).
static constexpr uint32_t AUDIO_FLAG_OPUS   = 0x80000000u;
static constexpr uint32_t AUDIO_NSAMP_MASK  = 0x7FFFFFFFu;
struct __attribute__((packed)) PktAudioFrame {
    uint8_t  ch_idx;
    uint8_t  pan;        // -1(L) 0(both) 1(R) cast as int8
    uint32_t n_samples;  // MSB=AUDIO_FLAG_OPUS 이면 하위31=디코드 샘플수, payload=opus바이트
    // float[n_samples] 또는 opus bytes follows
};

// ── CMD ───────────────────────────────────────────────────────────────────
enum class CmdType : uint8_t {
    SET_FREQ     = 0x01,
    SET_GAIN     = 0x02,
    CREATE_CH    = 0x03,
    DELETE_CH    = 0x04,
    SET_CH_MODE  = 0x05,
    SET_CH_AUDIO = 0x06,  // set audio_mask for channel
    START_REC    = 0x07,
    STOP_REC     = 0x08,
    SET_CH_PAN      = 0x09,
    SET_SQ_THRESH   = 0x0A,  // set squelch threshold for channel
    SET_AUTOSCALE   = 0x0B,  // trigger autoscale
    TOGGLE_RECV     = 0x0C,  // JOIN: enable/disable receiving audio for channel
    UPDATE_CH_RANGE = 0x0D,  // update channel s/e (drag move/resize)
    TOGGLE_TM_IQ    = 0x0E,  // toggle TM IQ recording
    SET_CAPTURE_PAUSE  = 0x0F,
    SET_SPECTRUM_PAUSE = 0x10,
    REQUEST_REGION  = 0x11,  // JOIN: request region file transfer
    CHASSIS_RESET   = 0x12,  // JOIN → server: trigger chassis 1 reset on HOST
    DELETE_PUB_FILE = 0x13,  // JOIN → server: delete a public file (owner only)
    SET_FFT_SIZE    = 0x14,  // bidirectional: change FFT size
    SET_SR          = 0x15,  // bidirectional: change sample rate
    NET_RESET       = 0x16,  // JOIN → server: trigger chassis 2 (net-only) reset
    RX_STOP         = 0x17,  // JOIN → server: /rx stop
    RX_START        = 0x18,  // JOIN → server: /rx start
    START_IQ_REC    = 0x19,  // JOIN → server: start per-ch IQ recording
    STOP_IQ_REC     = 0x1A,  // JOIN → server: stop per-ch IQ recording + transfer
    SET_ANTENNA     = 0x1D,  // bidirectional: set HOST antenna free text (char[32])
    ADD_SCHED       = 0x1E,  // JOIN → server: add scheduled IQ recording
    REMOVE_SCHED    = 0x1F,  // JOIN → server: remove own scheduled entry
    SET_HW          = 0x21,  // JOIN → server: switch HOST SDR runtime ("bladerf"/"pluto"/"rtlsdr")
    TOGGLE_FFT_RECV = 0x22,  // JOIN → central: enable/disable FFT stream (audio/HB unaffected)
    SET_CH_DETECT   = 0x23,  // JOIN → server: toggle energy-detect mode on channel
    DF_MEASURE      = 0x24,  // JOIN → server: 표시번호 n 의 채널 필터를 방탐 측정.
                             // JOIN 에는 SDR 이 없으므로 HOST 가 대신 재고, 결과는
                             // 기존 채팅 브로드캐스트로 모두에게 돌아간다.
    DF_SET_SNR      = 0x25,  // JOIN → server: DF SNR 임계 변경 (HOST 소유 값)
};

struct __attribute__((packed)) PktCmd {
    uint8_t cmd;   // CmdType
    uint8_t pad[3];
    union {
        struct { float cf_mhz; }                           set_freq;
        struct { float db; }                               set_gain;
        struct { uint8_t idx; float s; float e; }          create_ch;
        struct { uint8_t idx; }                            delete_ch;
        struct { uint8_t idx; uint8_t mode; }              set_ch_mode;
        struct { uint8_t idx; uint32_t mask; }             set_ch_audio;
        struct { uint8_t ch_idx; }                         start_rec;
        struct { uint8_t idx; int8_t pan; }                set_ch_pan;
        struct { uint8_t idx; float thr; }                set_sq_thresh;
        struct { uint8_t dummy; }                          set_autoscale;
        struct { uint8_t idx; uint8_t enable; }            toggle_recv;
        struct { uint8_t idx; float s; float e; }          update_ch_range;
        struct { uint8_t dummy; }                          toggle_tm_iq;
        struct { uint8_t pause; }                          set_capture_pause;
        struct { uint8_t pause; }                          set_spectrum_pause;
        struct { int32_t fft_top; int32_t fft_bot;
                 float freq_lo; float freq_hi;
                 int64_t time_start_ms; int64_t time_end_ms;
                 int64_t samp_start; int64_t samp_end; }  request_region;
        struct { uint32_t size; }                          set_fft_size;
        struct { float msps; }                             set_sr;
        struct { uint8_t idx; }                            start_iq_rec;
        struct { uint8_t idx; }                            stop_iq_rec;
        struct { char    antenna[32]; }                    set_antenna;
        struct { int64_t start_time; float duration_sec; float freq_mhz; float bw_khz;
                 char target[32]; }                                add_sched;
        struct { int64_t start_time; float freq_mhz; }             remove_sched;
        struct { char    name[16]; }                       set_hw;
        struct { uint8_t enable; }                         toggle_fft_recv;
        struct { uint8_t idx; uint8_t enable; }            set_ch_detect;
        // origin: 0=수동(운용자가 눌렀다) 1=AUTO DF(스퀠치 상승 자동 발사).
        // PktCmd 는 raw[64] 유니온이라 크기가 안 변한다 — 구 JOIN 은 PktCmd{} 로
        // 0 을 보내고 그게 곧 "수동" 이라 하위호환이 자연스럽다.
        struct { uint8_t dnum; uint8_t origin; }           df_measure;   // 표시번호(1..10)
        struct { int8_t  snr_db; }                         df_set_snr;
        uint8_t raw[64];
    };
};

// ── CMD_ACK ───────────────────────────────────────────────────────────────
struct __attribute__((packed)) PktCmdAck {
    uint8_t ok;
    uint8_t cmd;
    char    msg[32];
};

// ── CHAT ──────────────────────────────────────────────────────────────────
struct __attribute__((packed)) PktChat {
    char from[32];
    char msg[256];
};

// ── STATUS ────────────────────────────────────────────────────────────────
struct __attribute__((packed)) PktStatus {
    float    cf_mhz;
    float    gain_db;
    uint32_t sample_rate;
    uint8_t  hw_type;  // 0=BladeRF, 1=RTL-SDR, 2=ADALM-Pluto, 3=KrakenSDR
                       // 값만 추가한다 — 구조는 그대로라 Central 재빌드 불필요.
                       // 구 JOIN 은 모르는 값을 0 처럼 다뤄 표시명만 빈다.
    uint8_t  pad[3];
};

// ── Operator entry ────────────────────────────────────────────────────────
struct __attribute__((packed)) OpEntry {
    uint8_t index;   // 1-based
    uint8_t tier;
    char    name[32];
};
static constexpr int MAX_OPERATORS = 16;

// ── OPERATOR_LIST ─────────────────────────────────────────────────────────
struct __attribute__((packed)) PktOperatorList {
    uint8_t  count;
    OpEntry  ops[MAX_OPERATORS];
};

// ── CHANNEL_SYNC entry ────────────────────────────────────────────────────
struct __attribute__((packed)) ChSyncEntry {
    uint8_t  idx;
    uint8_t  active;    // filter_active
    float    s, e;      // freq range MHz
    uint8_t  mode;      // DemodMode
    int8_t   pan;
    uint32_t audio_mask; // bitmask: bit i → operator (i+1) gets audio; bit0=host
    float    sq_threshold; // squelch threshold dB
    float    sq_sig;       // current signal level dB (for sq meter UI)
    uint8_t  sq_gate;      // squelch gate open (1=open)
    uint8_t  dem_paused;   // 1=Holding (out-of-range, demod paused)
    // det_state: 0=off, 1=armed(감시중, 회색), 2=locked(신호 검출 → s/e 좁힘, 핑크)
    // 구 _pad2[2] 자리 재사용 — 구조체 크기 불변이라 구버전 노드와 wire 호환 유지.
    uint8_t  det_state;
    uint8_t  _pad2;
    char     owner_name[32]; // channel creator ID
    // ── 녹음 상태 (HOST → JOIN 동기화) ──
    uint32_t iq_rec_secs;     // IQ 녹음 경과 시간 (초)
    uint32_t audio_rec_secs;  // 오디오 녹음 경과 시간 (초)
    uint8_t  iq_rec_on;       // IQ 녹음 활성 (0/1)
    uint8_t  audio_rec_on;    // 오디오 녹음 활성 (0/1)
    uint8_t  _pad3[2];
    // ── 디코드 통계 (HOST 측정 → Central → JOIN) ──
    uint32_t dec_count;       // 현 decode 세션 누적 수신건수
    uint32_t dec_runtime_s;   // decode 동작 경과 (초)
};

struct __attribute__((packed)) PktChannelSync {
    ChSyncEntry ch[50]; // == MAX_CHANNELS (config.hpp). net_server.cpp 에 동기 static_assert.
};

// 중앙 릴레이(central_proto.hpp)의 CH_SYNC_ENTRY_SIZE와 반드시 일치해야 함.
// 이 값이 바뀌면 central도 같이 고쳐야 함.
static_assert(sizeof(ChSyncEntry) == 80, "ChSyncEntry size must match central/central_proto.hpp CH_SYNC_ENTRY_SIZE");

// ── SCHED_SYNC: 예약 녹음 리스트 전체 스냅샷 (server → all) ───────────────
static constexpr int MAX_SCHED_ENTRIES = 32;
struct __attribute__((packed)) SchedSyncEntry {
    uint8_t  valid;            // 1=유효, 0=빈 슬롯
    uint8_t  status;           // SchedEntry::Status
    uint8_t  op_index;         // 0=HOST, 1..N=JOIN op_index
    uint8_t  _pad;
    int64_t  start_time;       // Unix epoch seconds
    float    duration_sec;
    float    freq_mhz;
    float    bw_khz;
    char     operator_name[32];
    char     target[32];       // free-form 식별 라벨
    // v4.0: mission context — set by HOST at schedule-add time so JOINs
    // can filter the list per mission. Empty for entries added outside a mission.
    uint16_t mission_year;
    char     mission_code[8];
    // 0 = 채널 IQ 녹음 (bw_khz 폭). >0 = 녹음 동안 SDR SR 을 이 값으로 바꾸고
    // CF=freq_mhz 로 맞춰 전대역 IQ 를 기록. 옛 _pad2 자리라 크기·구버전 호환 유지.
    uint32_t sr_hz;
    uint8_t  _pad2[2];
}; // 104 bytes
static_assert(sizeof(SchedSyncEntry) == 104, "SchedSyncEntry size");
struct __attribute__((packed)) PktSchedSync {
    uint8_t        count;
    uint8_t        _pad[3];
    SchedSyncEntry entries[MAX_SCHED_ENTRIES];
};

// ── BAND_PLAN: 주파수 할당 오버레이 (central → all) ──────────────────────
static constexpr int MAX_BAND_SEGMENTS = 128;
struct __attribute__((packed)) PktBandEntry {
    uint8_t  valid;            // 1=유효, 0=빈
    uint8_t  category;         // 0..10 (FFTViewer::BandSegment 카테고리)
    uint8_t  _pad[2];
    float    freq_lo_mhz;
    float    freq_hi_mhz;
    char     label[24];
    char     description[128];
}; // 164 bytes
static_assert(sizeof(PktBandEntry) == 164, "PktBandEntry size");
struct __attribute__((packed)) PktBandPlan {
    uint16_t     count;
    uint8_t      _pad[2];
    PktBandEntry entries[MAX_BAND_SEGMENTS];
};
struct __attribute__((packed)) PktBandRemove {
    float freq_lo_mhz;
    float freq_hi_mhz;
};

// ── BAND_CAT: 카테고리 목록 (host → all). 가변 크기. ───────────────────
// id 0~10 builtin, 11~255 user-defined. 빈 슬롯은 valid=0.
static constexpr int MAX_BAND_CATEGORIES = 64;
struct __attribute__((packed)) PktBandCategory {
    uint8_t  id;
    uint8_t  valid;
    uint8_t  r, g, b;        // RGB color
    uint8_t  _pad[3];
    char     name[24];
}; // 32 bytes
static_assert(sizeof(PktBandCategory) == 32, "PktBandCategory size");
struct __attribute__((packed)) PktBandCatSync {
    uint16_t        count;        // entries[0..count-1] valid
    uint8_t         _pad[2];
    PktBandCategory entries[MAX_BAND_CATEGORIES];
};
struct __attribute__((packed)) PktBandCatDelete {
    uint8_t id;
    uint8_t _pad[3];
};

// ── LWF: long-waterfall (host-owned image files) ─────────────────────────
static constexpr int MAX_LWF_FILES = 64;
struct __attribute__((packed)) LwfFileEntry {
    char     filename[64];     // basename only
    uint64_t size_bytes;
    uint64_t start_utc;        // header.start_utc_unix
    uint64_t center_freq_hz;
    uint64_t sample_rate_hz;
    uint32_t fft_size;
    uint32_t num_rows;         // (size_bytes - sizeof(FileHeader)) / fft_size
    char     station_name[32]; // v3: host station name
    float    station_lat;      // v3
    float    station_lon;      // v3
};
static_assert(sizeof(LwfFileEntry) == 144, "LwfFileEntry size");
struct __attribute__((packed)) PktLwfList {
    uint16_t     count;
    uint8_t      _pad[2];
    LwfFileEntry entries[MAX_LWF_FILES];
};
struct __attribute__((packed)) PktLwfDlReq {
    char filename[64];
};
struct __attribute__((packed)) PktLwfDlData {
    char     filename[64];
    uint64_t total_bytes;
    uint64_t offset;
    uint32_t chunk_bytes;
    uint8_t  is_first;
    uint8_t  is_last;
    uint8_t  _pad[6];
    // raw chunk bytes follow (chunk_bytes)
};

// ── LWF_LIVE_*: host의 누적 행을 JOIN에 실시간 push ─────────────────────
struct __attribute__((packed)) PktLwfLiveStart {
    char     filename[64];
    uint32_t fft_size;            // padded (디스크 row 폭)
    uint32_t fft_input_size;      // 사용자 설정 FFT
    uint64_t sample_rate_hz;
    uint64_t center_freq_hz;
    float    row_rate_hz;
    float    db_min;
    float    db_max;
    uint64_t start_utc_unix;
    float    station_lon;
    int32_t  utc_offset_hours;
    char     station_name[32];    // v3: host station name
    float    station_lat;         // v3
    // v13.3: Central 아카이브는 FFT_FRAME 을 행으로 기록하므로 행레이트가 FFT 행레이트다
    // (HOST 로컬 파일의 row_rate_hz=5Hz max-hold flush 와 다르다). SR/fft_size 에 따라
    // 변하는 실측값 — 0 이면 Central 은 row_rate_hz 로 폴백한다.
    float    fft_row_rate_hz;
};
struct __attribute__((packed)) PktLwfLiveRowHdr {
    char     filename[64];
    uint32_t row_index;
    // raw row bytes (fft_size 길이) follow
};
struct __attribute__((packed)) PktLwfLiveStop {
    char     filename[64];
};

// ── WF_EVENT ──────────────────────────────────────────────────────────────
struct __attribute__((packed)) PktWfEvent {
    int32_t  fft_idx_offset; // relative to current_fft_idx at time of send
    int64_t  wall_time;
    uint8_t  type;           // 0=time-tag, 1=IQ Start, 2=IQ Stop
    char     label[32];
};

// ── REGION_RESPONSE ────────────────────────────────────────────────────────
struct __attribute__((packed)) PktRegionResponse {
    uint8_t allowed;   // 1=allow, 0=deny
    uint8_t pad[3];
};

// ── FILE_META ──────────────────────────────────────────────────────────────
struct __attribute__((packed)) PktFileMeta {
    char     filename[128];
    uint64_t total_bytes;
    uint8_t  transfer_id;
};

// ── FILE_DATA ──────────────────────────────────────────────────────────────
struct __attribute__((packed)) PktFileData {
    uint8_t  transfer_id;
    uint8_t  is_last;        // 1 = final chunk
    uint32_t chunk_bytes;
    uint64_t offset;
    // uint8_t data[chunk_bytes] follows
};

// ── DISK_STAT (HOST/Central → all clients) ──────────────────────────────
// 5초 주기 broadcast. JOIN 측 미션창 좌측 트리에 Central / Host / Local 여유공간 표시.
// source: 0=HOST(자기 station 의 recordings/missions 디스크), 1=CENTRAL(DataBase 디스크)
struct __attribute__((packed)) PktDiskStat {
    uint8_t  source;       // 0=HOST, 1=CENTRAL
    uint8_t  _pad[7];
    uint64_t free_bytes;
    uint64_t total_bytes;
    char     station[64];  // HOST: 자기 station_name / Central: 빈문자열
};

// ── HEARTBEAT (server → all clients) ─────────────────────────────────────
// Sent every 3 seconds.
// host_state: 0=OK, 1=CHASSIS_RESETTING, 2=SPECTRUM_PAUSED
// sdr_state:  0=OK, 1=ERROR (stall/buffer problem)
// ── DF_CONFIG ─────────────────────────────────────────────────────────────
// 필드 추가는 반드시 말미에. 수신 측이 len 게이트로 구버전과 호환한다.
struct __attribute__((packed)) PktDfConfig {
    float    radius_m;        // 배열 반경 (m)
    float    heading_deg;     // 방위에 더할 오프셋
    float    snr_thr_db;      // 이 값 미만이면 "No signal"
    float    dc_guard_hz;     // LO 누설 배제 반폭
    float    c_papr;          // 통계적 바닥 상수 (고급)
    uint16_t target_looks;    // 프레임당 목표 look 수 = 연산 예산
    uint16_t fft_size;        // 세그먼트 FFT 크기 K (좁은 채널이면 엔진이 키운다)
    uint8_t  elements;        // UCA 소자 수
    uint8_t  algo;            // 0=Bartlett 1=Capon 2=MUSIC
    uint8_t  sense;           // 0=CW 1=CCW
    uint8_t  avg_frames;      // 평균낼 프레임 수
    uint8_t  max_frames;      // CAL 버스트를 만났을 때의 상한
    uint8_t  signal_dim;      // MUSIC 모델 차수
    uint8_t  enable_control;  // :5001 로 FREQ/GAIN 을 보낼지
    // KrakenSDR 튜너 게인. RTL 은 이산 스텝(29단계)이라 dB 가 아니라 그 표의
    // 인덱스를 싣는다 — 반올림 왕복으로 값이 흔들리지 않고 1 바이트에 들어간다.
    // 255 = 미지정(변경 요청 아님).
    uint8_t  gain_idx;

    // ── 배열 기하 (v15.0.0 에서 추가 — 구조체가 32 B 에서 커졌다) ──────────
    // 정본은 좌표다. array_type 은 그 좌표를 어떤 프리셋으로 만들었는지를 기억해
    // UI 가 반경/간격 위젯을 되살릴 수 있게 하는 값이며, Custom 이면 좌표만 쓴다.
    // radius_m 은 UCA 면 반경, ULA/ULA+1 이면 소자 간격으로 재해석된다.
    // _pad 는 8 배수 정렬용이다 — host_state 의 fingerprint 가 이 구조체를 u64 로
    // 나눠 섞으므로 크기가 8 의 배수여야 한다 (static_assert 로 강제됨). 32+8+64=104.
    uint8_t  array_type;             // df::ArrayType (0=UCA 1=ULA 2=ULA+1 3=Custom)
    // MRC(5채널 결합) on/off. _pad 에서 1 바이트를 떼어 썼으므로 구조체 크기와
    // 프로토콜 버전은 그대로다 — 구버전 JOIN 은 이 자리를 0 으로 채워 보내고,
    // 0 = off 라 안전하게 무시된다.
    uint8_t  mrc;
    uint8_t  _pad[6];
    float    elem_x[8];              // m, 배열 중심 기준 (동쪽 +)
    float    elem_y[8];              // m, (북쪽 +)
};
static_assert(sizeof(PktDfConfig) == 104, "PktDfConfig wire size changed - bump protocol");

// ── DF_CALIB (양방향) ─────────────────────────────────────────────────────
// 매니폴드 캘리브레이션의 제어 채널. 보정 계수는 HOST 소유이고 여기 싣지 않는다
// — JOIN 이 알아야 하는 건 "몇 점이 어느 방위에 잡혀 있고, 지금 걸려 있는가" 뿐이다.
//
// JOIN -> HOST 는 cmd 와 그 인자만 의미가 있고, HOST -> JOIN 은 cmd=0(요약)으로
// 나머지 필드를 채워 방송한다. DF_CONFIG 와 같은 정본 규약이다.
struct __attribute__((packed)) PktDfCalib {
    uint8_t  cmd;             // 0=요약(HOST->JOIN) 1=capture 2=clear 3=remove
    uint8_t  n;               // 측정점 수 (요약)
    uint8_t  elements;        // 그 세트의 소자 수 (요약)
    uint8_t  active;          // 지금 매니폴드에 실제로 걸려 있나 (요약)
    float    arg_deg;         // capture: 송신기 방위. remove: 인덱스를 실수로
    double   freq_hz;         // 세트가 묶인 주파수 (요약)
    float    worst_dev_db;    // 보정 크기 최댓값 — 배열이 모델과 얼마나 다른가
    float    bearing[36];     // 운용자가 신고한 참 방위 (요약)
    float    measured[36];    // 그때 배열이 보고한 방위 — 참값과의 차가 곧 보정량
    float    snr_db[36];      // 각 측정의 eig SNR (요약)
    char     err[64];         // capture 실패 사유 (HOST->JOIN, 비면 성공)
};

// ── DF_RESULT (HOST → JOIN) ───────────────────────────────────────────────
// GUI 는 JOIN 전용이라 DF 엔진을 링크하지 않는다. 그래서 v13.20 의 역할 분리
// 이후 JOIN 은 방위를 채팅 한 줄로만 받았고, 설정 패널의 결과 블록·극좌표
// 플롯·진행바가 전부 죽은 코드였다. 이 패킷이 그 구멍을 메운다.
//
// 필드 추가는 반드시 말미에 — 단 **의사스펙트럼은 payload 의 마지막 360 바이트**
// 다. 헤더에 필드를 덧붙여도 스펙트럼 오프셋이 안 밀리도록 앞이 아니라 뒤에서
// 센다 (수신 측: payload + len - 360).
//
// 스펙트럼은 uint8 로 양자화한다. 대역폭이 이유가 아니라(측정은 운용자 트리거고
// float 형이어도 FFT 스트림의 0.1%), (a) FFT 가 이미 uint8+zstd 라 집안 스타일이
// 같고 (b) 0.5 dB/LSB 가 220 px 극좌표 플롯의 시각 분해능(~0.2 dB/px) 아래이며
// (c) JOIN 쪽 이력 링이 4배 작아지기 때문이다.
//   q = 0..255,  dB_below_peak = -0.5 * q   (피크 = 0 dB)
struct __attribute__((packed)) PktDfResult {
    uint8_t  kind;            // 0=측정성공 1=측정거절 2=설정거절
    uint8_t  dnum;            // 표시번호 1..10 (0=채널 없음)
    uint8_t  elements;        // 측정에 실제로 쓴 소자 수
    uint8_t  algo;            // 0=Bartlett 1=Capon 2=MUSIC
    uint8_t  overdrive_mask;  // ADC 과입력 채널 비트마스크
    uint8_t  has_spectrum;    // 1 이면 payload 말미 360 B 가 유효
    uint8_t  frames_used;
    uint8_t  frames_discarded;
    uint8_t  origin;          // 0=수동(운용자) 1=AUTO DF. 채팅 방송 여부를 가른다
    uint8_t  imbalance;       // 소자 전력이 중앙값 대비 10배 밖 (죽은 채널 의심)
    uint8_t  alt_n;           // 유효한 대안 방위 개수 (0..2)
    uint8_t  _rsv;
    float    bearing_deg;     // heading offset 반영 (최종 보고값)
    float    bearing_rel_deg; // 안테나 0 기준
    float    snr_db;          // 고유값비 SNR
    float    conf_db;         // Bartlett PAPR
    float    algo_papr_db;    // 보고 알고리즘의 PAPR
    float    power_dbfs;
    float    cf_mhz, bw_khz, eff_bw_khz;
    float    n_eff_looks;
    float    ambiguity;       // >1 이면 격자엽 (ULA 휴리스틱이라 UCA 에선 못 믿는다)
    float    diag_spread_db;  // max/min diag(R)
    float    alt_deg[2];      // 주엽 밖 국소최대 (모호집합)
    float    alt_db[2];       // 피크 대비 dB (<=0)
    float    station_lat;     // 측정 순간의 배열 위치. 이동 기지(드론)라 결과마다 다르다
    float    station_lon;     // 동경 양수(E>0) — HOST 내부 규약(서경 양수)에서 반전해 실었다
    int64_t  t_end_ms;        // 측정 종료 wall clock (epoch ms)
    uint16_t dur_ms;          // t_end - t_start
    uint8_t  _rsv2[2];
    char     note[64];        // 거절 원문 / 진단 문구
};

// ── DF_STATUS (HOST → JOIN) ───────────────────────────────────────────────
// heimdall DAQ 판독. HOST 만 볼 수 있어 JOIN 의 DF 패널 좌측 열이 통째로 죽어
// 있었다 — 거절 이유를 설명하는 값들이 전부 여기 있는데 정작 조작하는 사람은
// 못 본다.
//
// 하트비트에 붙이지 않은 이유: 156 B 를 모든 JOIN 이 3초마다 파싱하게 만드는데
// 정작 패널은 보통 닫혀 있다. 대신 2초 주기 별도 방송을 hw.type==KRAKEN 으로
// 게이트한다 — 비-Kraken 기지(함대 대부분)는 아무것도 안 보낸다.
struct __attribute__((packed)) PktDfStatus {
    uint8_t  link;            // 0=down 1=calibrating 2=streaming
    uint8_t  usable;
    uint8_t  sync_state, delay_sync, iq_sync, noise_src;
    uint8_t  channels;        // DAQ 가 보고한 active_ant_chs
    uint8_t  overdrive;       // ADC 과입력 마스크
    uint8_t  measuring;
    uint8_t  progress_pct;
    uint8_t  meas_dnum;
    uint8_t  _rsv;
    float    daq_cf_mhz, daq_fs_msps;
    float    frame_rate_hz, recv_mbps;
    float    lambda_m, ambiguity;
    uint32_t frames_ok, frames_cal, frames_bad, gaps, reconnects;  // 표시용이라 32비트로 줄임
    uint16_t gain_tenths[8];
    char     hw_id[20];
    char     last_error[64];  // HOST 는 96 자를 쓰지만 앞 63 자면 원인을 안다
};

struct __attribute__((packed)) PktHeartbeat {
    uint8_t host_state;      // 0=OK, 1=CHASSIS_RESETTING, 2=SPECTRUM_PAUSED
    uint8_t sdr_temp_c;      // SDR 온도 (°C 정수, 0=미지원/미측정)
    uint8_t sdr_state;       // 0=OK 1=중단·SDR없음(빨강) 2=중단·SDR감지됨(노랑,/rx start 대기) 3=스트림에러(빨강)
                              // 구 JOIN 은 !=0 이면 전부 에러 취급 — 필드 크기 불변, 하위호환
    uint8_t iq_on;           // 0=IQ 롤링 off, 1=on
    uint8_t host_cpu_pct;    // HOST CPU % (0-100)
    uint8_t host_ram_pct;    // HOST RAM % (0-100)
    uint8_t host_cpu_temp_c; // HOST CPU 온도 °C
    uint8_t host_bat_pct;    // HOST 배터리 % (0-100). 254=UPS 는 붙어 있는데 게이지 무응답,
                             // 255=배터리 자체가 없음(데스크탑). 구 JOIN 은 >100 을 전부 "없음" 취급
    char    antenna[32];     // HOST 안테나 자유텍스트 (JOIN/HOST 모두에 표시)
    char    sdr_kind[16];    // HOST SDR 모델명 (BladeRF/Pluto/RTL-SDR/Unknown)
    uint32_t host_up_x100;   // HOST→Central 업로드 레이트 (0.01 KB/s 단위, 상한 ~41GB/s = 실질 무포화)
    uint8_t host_bat_ac;     // 0=방전 중, 1=AC 연결, 2=알 수 없음. 말미 추가 필드 —
                             // 구 JOIN 은 무시하고, 신 JOIN 은 len 게이트로 구 HOST 와도 동작
    int8_t  df_snr_thr;      // HOST 의 DF SNR 임계 (dB, 정수). HOST 소유이고 전원이
                             // 공유한다 — JOIN 은 이 값을 그대로 보여주고 쓴다.
                             // 같은 말미-추가 규칙 (len 게이트).
    uint8_t df_state;        // HOST 방탐 가용도: 0=불가 1=가능(캘리 완료) 2=준비중/측정중.
                             // 같은 말미-추가 규칙. JOIN 이 DF 램프를 HOST 와 같은 색으로
                             // 그리려면 sync_state 결과가 필요하다 — 그걸 한 바이트로 준다.
    uint8_t uplink_kind;     // HOST 상행 회선: 0=미상 1=LTE 2=WiFi 3=유선.
                             // 이동 기지(드론)는 LTE 가 끊기면 WiFi 로 넘어가므로 운용자가
                             // 지금 어느 경로인지 알아야 한다. 같은 말미-추가 규칙.
    uint8_t uplink_bars;     // 상행 신호 0~5, 255=해당 없음(회선이 세기를 알려주지 않음).
                             // LTE 동글만 채운다 — WiFi 는 종류만 보여주고 세기는 비운다.
    uint8_t fpga_state;      // BladeRF FPGA 스펙트럼 모드: 0=꺼짐 1=켜짐 2=전환중. 같은 말미-추가 규칙.
};

// ── IQ_CHUNK ──────────────────────────────────────────────────────────────
// HOST → JOIN (central MUX 경유): IQ 파일 청크 스트리밍
// seq==0: 전송 시작 (filename/filesize 유효), data_len>0: 데이터, data_len==0 && seq==0xFFFFFFFF: 완료
struct __attribute__((packed)) PktIqChunkHdr {
    uint32_t req_id;
    uint32_t seq;        // 0=START, 0xFFFFFFFF=END, 그 외=데이터 순번
    char     filename[128];
    uint64_t filesize;   // START 패킷에서만 유효
    uint32_t data_len;   // 뒤따르는 데이터 바이트 수 (END 패킷은 0)
    uint32_t sample_rate;// .sigmf-data(raw)는 헤더가 없어 JOIN이 메타 작성용 SR을 모름 → START에 동봉
    // uint8_t data[data_len] follows
};

// ── IQ_PROGRESS ───────────────────────────────────────────────────────────
// server → all: IQ 파일 전송 진행상황
// phase: 0=REC중, 1=Transferring, 2=Done
struct __attribute__((packed)) PktIqProgress {
    uint32_t req_id;
    char     filename[128];
    uint64_t done;
    uint64_t total;
    uint8_t  phase;  // 0=REC, 1=Transferring, 2=Done
};

// ── REPORT_ADD ────────────────────────────────────────────────────────────
// 운용사가 파일을 report → Central이 info_data를 파싱해 Signal Library에 ingest.
// 디스크에 .info 저장은 하지 않음 (Library가 단일 진실 원천).
struct __attribute__((packed)) PktReportAdd {
    char     filename[128];
    char     reporter[32];
    char     info_data[1024];    // full .info contents (parsed into Sighting fields)
};

// ── DB_SAVE ──────────────────────────────────────────────────────────────
struct __attribute__((packed)) PktDbSaveMeta {
    char     filename[128];
    uint64_t total_bytes;
    uint8_t  transfer_id;
    char     operator_name[32];
    char     info_data[1024];    // full .info contents
};
struct __attribute__((packed)) PktDbSaveData {
    uint8_t  transfer_id;
    uint8_t  is_last;
    uint32_t chunk_bytes;
    // uint8_t data[chunk_bytes] follows
};

// ── DB_LIST ──────────────────────────────────────────────────────────────
struct __attribute__((packed)) DbFileEntry {
    char     filename[128];
    uint64_t size_bytes;
    char     operator_name[32];
    char     info_data[1024];
};
struct __attribute__((packed)) PktDbList {
    uint16_t count;
    // DbFileEntry[count] follows
};

// ── DB_DOWNLOAD ──────────────────────────────────────────────────────────
struct __attribute__((packed)) PktDbDownloadReq {
    char     filename[128];
    char     operator_name[32];
};
struct __attribute__((packed)) PktDbDownloadData {
    char     filename[128];
    uint64_t total_bytes;   // valid in first chunk
    uint32_t chunk_bytes;
    uint8_t  is_first;
    uint8_t  is_last;
    // uint8_t data[chunk_bytes] follows
};
// .info contents delivered alongside DB download (sent before any DATA chunks)
struct __attribute__((packed)) PktDbDownloadInfo {
    char     filename[128];
    char     info_data[1024];
};

// ── DB_DELETE ─────────────────────────────────────────────────────────────
struct __attribute__((packed)) PktDbDeleteReq {
    char     filename[128];
    char     operator_name[32];
};

// ── DB_SET_NOTE ───────────────────────────────────────────────────────────
// client → central: DB 파일 note 갱신 (사이드카 Note 기입 후 list 재방송)
struct __attribute__((packed)) PktDbSetNote {
    char     filename[128];
    char     note[256];
};

// ── Signal Library / Emitter DB (0x41–0x47) ──────────────────────────────
// 운영자가 .info에 직접 적은 값 + 녹음 시점 자동 기재값만 매칭에 사용.
// 자동 검출 결과(PRI 등 SA 분석 산출물)는 .info 에 자동 stamp 되지 않으므로
// 본 패킷 페이로드에도 들어오지 않음.
constexpr int EMITTER_UID_LEN     = 16;     // "e_<8hex>"
constexpr int EMITTER_NAME_LEN    = 64;
constexpr int EMITTER_NOTES_LEN   = 512;
constexpr int EMITTER_MOD_LEN     = 16;
constexpr int EMITTER_PROTO_LEN   = 16;
constexpr int EMITTER_TAGS_LEN    = 32;
constexpr int STATIONS_LIST_LEN   = 128;    // 콤마 구분 contributing stations
constexpr int SIGHTING_ID_LEN     = 16;
constexpr int SIGHTING_FILE_LEN   = 128;
constexpr int SIGHTING_REPORTER_LEN = 32;
constexpr int SIGHTING_STATION_LEN  = 32;
constexpr int MAX_EMITTERS_PER_PKT  = 200;  // 페이지네이션 단위
constexpr int MAX_SIGHTINGS_PER_PKT = 200;

struct __attribute__((packed)) PktEmitterEntry {
    char     emitter_uid[EMITTER_UID_LEN];
    char     display_name[EMITTER_NAME_LEN];
    float    freq_center_mhz;
    float    freq_tolerance_khz;
    float    bw_khz;
    char     modulation[EMITTER_MOD_LEN];
    char     protocol[EMITTER_PROTO_LEN];
    char     tags_id[EMITTER_TAGS_LEN];
    int64_t  first_seen_utc;
    int64_t  last_seen_utc;
    uint32_t sighting_count;
    char     contributing_stations[STATIONS_LIST_LEN]; // 콤마 구분
    char     operator_notes[EMITTER_NOTES_LEN];
};

struct __attribute__((packed)) PktEmitterListReq {
    uint16_t offset;
    uint16_t limit;
};

struct __attribute__((packed)) PktEmitterList {
    uint16_t total_count;
    uint16_t offset;
    uint16_t count;
    uint8_t  _pad[2];
    // PktEmitterEntry[count] follows
};

// 신규(emitter_uid 빈) 또는 기존 갱신.
struct __attribute__((packed)) PktEmitterUpsert {
    char     emitter_uid[EMITTER_UID_LEN];
    char     display_name[EMITTER_NAME_LEN];
    float    freq_center_mhz;
    float    freq_tolerance_khz;
    float    bw_khz;
    char     modulation[EMITTER_MOD_LEN];
    char     protocol[EMITTER_PROTO_LEN];
    char     tags_id[EMITTER_TAGS_LEN];
    char     operator_notes[EMITTER_NOTES_LEN];
    char     editor[SIGHTING_REPORTER_LEN]; // 변경 stamp용
};

struct __attribute__((packed)) PktEmitterDelete {
    char emitter_uid[EMITTER_UID_LEN];
};

struct __attribute__((packed)) PktSightingEntry {
    char     sighting_id[SIGHTING_ID_LEN];
    char     filename[SIGHTING_FILE_LEN];
    char     reporter[SIGHTING_REPORTER_LEN];
    char     station[SIGHTING_STATION_LEN];
    float    freq_mhz;
    float    bw_khz;
    char     modulation[EMITTER_MOD_LEN];
    char     protocol[EMITTER_PROTO_LEN];
    int64_t  start_utc;
    uint32_t duration_s;
    char     emitter_uid[EMITTER_UID_LEN];
    uint8_t  match_status;          // MS_AUTO_HIGH..MS_MANUAL (emitter_db.hpp)
    uint8_t  _pad[3];
};

struct __attribute__((packed)) PktSightingListReq {
    char     emitter_uid[EMITTER_UID_LEN]; // 빈 = 전체
    uint16_t offset;
    uint16_t limit;
};

struct __attribute__((packed)) PktSightingList {
    char     emitter_uid_filter[EMITTER_UID_LEN];
    uint16_t total_count;
    uint16_t offset;
    uint16_t count;
    uint8_t  _pad[2];
    // PktSightingEntry[count] follows
};

struct __attribute__((packed)) PktSightingLink {
    char     sighting_id[SIGHTING_ID_LEN];
    char     emitter_uid[EMITTER_UID_LEN]; // move/split의 target (confirm/reject 시 빈)
    uint8_t  action;                       // 0=confirm 1=reject 2=move 3=split_to_new
    uint8_t  _pad[3];
    char     editor[SIGHTING_REPORTER_LEN];
};

// ── SIGINT Mission System ────────────────────────────────────────────────
static constexpr int MAX_MISSION_HISTORY_PER_PKT = 32;

// 한 미션의 wire-form representation (fixed POD)
// v4.0: removed name/purpose/target/notes. Added station/host/lat/lon/sdr/antenna
// captured automatically at mission start (no user-entered fields).
struct __attribute__((packed)) MissionSyncEntry {
    uint8_t  valid;          // 1=유효, 0=빈 슬롯
    uint8_t  state;          // Mission::State (0=IDLE,1=ACTIVE,2=CLOSING)
    uint8_t  op_index;       // 0=HOST, 1..N=JOIN
    uint8_t  rollover;       // 1=UTC0 자동 시작
    uint16_t year;
    uint16_t _pad;
    char     code[8];        // "A03"
    int64_t  start_utc;
    int64_t  end_utc;        // 0 = open
    char     started_by[32];
    // Auto-captured metadata
    char     station_name[64];
    char     host_name[32];
    float    lat;
    float    lon;
    char     sdr_kind[24];   // "BladeRF" / "RTL-SDR" / "Pluto"
    char     antenna[64];
};

// Central → all clients (handshake replay + broadcast)
struct __attribute__((packed)) PktMissionSync {
    uint8_t          active_valid;       // 1 = active entry below is meaningful
    uint8_t          _pad[3];
    uint16_t         history_count;      // entries[]의 유효 개수
    uint16_t         _pad2;
    MissionSyncEntry active;             // 현재 ACTIVE 미션 (없으면 valid=0)
    MissionSyncEntry entries[MAX_MISSION_HISTORY_PER_PKT];
};

// ── 크로스 스테이션 미션 메타 (v13.4) ─────────────────────────────────────
// JOIN → Central: 지정 station 의 미션 메타 요청. Central 은 missions_by_station_
// (HOST 가 보낸 MISSION_SYNC 캐시) 에서 그 station 항목을 꺼내 회신한다.
struct __attribute__((packed)) PktMissionSyncReq {
    char station[64];        // 조회할 station (빈 문자열이면 응답 안 함)
};

// Central → caller: 요청 station 과 그 station 의 MISSION_SYNC 내용.
// found=0 이면 sync 는 의미 없음 (그 station 의 캐시가 아직 없음).
struct __attribute__((packed)) PktMissionSyncFor {
    char           station[64];
    uint8_t        found;
    uint8_t        _pad[3];
    PktMissionSync sync;
};

// ── HIST 정합성 조회 (v13.12) ────────────────────────────────────────────
// HOST → Central. 정각 finalize 직후 그 파일 하나만 묻는다 (하루치 일괄 스캔 아님).
struct __attribute__((packed)) PktHistStatReq {
    char     station[64];
    uint32_t year;
    char     code[8];
    uint64_t start_utc_unix;   // 조회 키 — 파일 헤더의 start_utc (파일명 아님)
    uint8_t  req_id;           // 응답 매칭용
    uint8_t  _pad[7];
};

// Central → HOST. found=0 이면 그 시작시각의 파일이 아카이브에 아예 없다는 뜻.
struct __attribute__((packed)) PktHistStat {
    char     station[64];
    uint32_t year;
    char     code[8];
    uint64_t start_utc_unix;
    uint64_t num_rows;         // authoritative — v4 는 V4Ext.num_rows, v3 는 (size-128)/fft
    uint64_t size_bytes;
    uint32_t fft_size;
    float    row_rate_hz;
    uint16_t version;          // 0x0003 raw / 0x0004 zstd
    uint8_t  found;
    uint8_t  req_id;
    char     filename[128];    // Central 이 실제로 갖고 있는 이름 (HOST 와 다를 수 있음)
    uint8_t  _pad[4];
};
static_assert(sizeof(PktHistStatReq) == 92,  "PktHistStatReq size");
static_assert(sizeof(PktHistStat)    == 244, "PktHistStat size");

// JOIN/HOST → Central → HOST (relay) — v4.0: payload reduced to trigger only.
// started_by is filled by HOST from op_name; op_index is filled by central.
struct __attribute__((packed)) PktMissionStart {
    uint8_t op_index;         // central이 채움 (JOIN op_index)
    uint8_t _pad[3];
};

struct __attribute__((packed)) PktMissionEnd {
    uint8_t op_index;
    uint8_t _pad[3];
};

struct __attribute__((packed)) PktMissionUpdate {
    char    code[8];
    uint16_t year;
    uint8_t  _pad[2];
    char    name[64];
    char    purpose[128];
    char    target[64];
    char    notes[256];
    uint8_t op_index;
    uint8_t _pad2[3];
};

struct __attribute__((packed)) PktMissionListReq {
    uint8_t _pad[4];
};

struct __attribute__((packed)) PktMissionDelete {
    uint16_t year;          // e.g. 2026
    uint8_t  _pad[2];
    char     code[8];       // "A03"
    uint8_t  op_index;      // 누가 요청 (central이 채움)
    uint8_t  _pad2[3];
};

// ── Mission File Archive (Central-centric, station-keyed) ─────────────────
// Subdir codes (1 byte): 1=iq, 2=audio, 3=hist
static constexpr uint8_t MFS_IQ    = 1;
static constexpr uint8_t MFS_AUDIO = 2;
static constexpr uint8_t MFS_HIST  = 3;

// Mission station + dir + filename key. station[64] matches mission_station_name.
struct __attribute__((packed)) MissionFileKey {
    char     station[64];   // "DGS-1" 등 (mission_station_name과 동일 폭)
    uint16_t year;
    uint8_t  subdir;        // MFS_*
    uint8_t  _pad;
    char     code[8];       // "A03"
    char     filename[128]; // basename only (경로 분리자 금지)
};

// HOST → Central: 파일 업로드 시작
// total_bytes==0 이면 활성 미션 중 real-time append (close 시점 미정)
struct __attribute__((packed)) PktMissionFilePushMeta {
    MissionFileKey key;
    uint64_t       total_bytes;     // 0 = unknown / streaming
    uint8_t        transfer_id;     // HOST가 부여 (room 내 unique)
    uint8_t        mode;            // 0=replace (truncate), 1=append (offset 따름)
    uint8_t        _pad[2];
    char           info_data[1024];  // .info 사이드카 (없으면 빈)
};

// HOST → Central: 청크 (offset append 지원)
struct __attribute__((packed)) PktMissionFilePushData {
    uint8_t  transfer_id;
    uint8_t  is_last;       // 1: 마지막 청크 → Central은 파일 close 후 ack
    uint8_t  _pad[2];
    uint64_t offset;        // 목적 파일 내 쓰기 시작 위치
    uint32_t chunk_bytes;
    uint8_t  _pad2[4];      // 8-byte align before raw bytes
    // 뒤에 raw bytes [chunk_bytes]
};

// any → Central: 파일 목록 (station/year/code 필터)
struct __attribute__((packed)) PktMissionFileListReq {
    char     station[64];   // 빈 = 모든 station
    uint16_t year;          // 0 = 모든 year
    uint8_t  subdir;        // 0 = 모두 (iq+audio+hist)
    uint8_t  _pad;
    char     code[8];       // 빈 = 모든 code
};

static constexpr int MAX_MISSION_FILES_PER_PKT = 32;
struct __attribute__((packed)) MissionFileEntry {
    char     station[64];
    uint16_t year;
    uint8_t  subdir;
    uint8_t  _pad;
    char     code[8];
    char     filename[128];
    uint64_t size_bytes;
    int64_t  mtime_unix;
    char     operator_name[32];   // .info "Operator:" 필드 (Central 측 파싱)
    char     note[256];           // 파일별 메모 (Central 이 사이드카에서 파싱) — 호버 툴팁용
};

// Central → caller: 파일 목록 응답 (count > MAX → 다중 패킷)
struct __attribute__((packed)) PktMissionFileList {
    uint16_t           count;              // entries[] 유효 개수 (≤ MAX_*)
    uint8_t            is_last_page;       // 1: 더 없음
    uint8_t            _pad;
    MissionFileEntry   entries[MAX_MISSION_FILES_PER_PKT];
};

// any → Central: 다운로드 요청
// start_offset: 0 = 처음부터, n = n byte 이후부터 stream (resume 다운로드).
// LIVE HIST 같이 자라는 파일 이어받기.
struct __attribute__((packed)) PktMissionFileDlReq {
    MissionFileKey key;
    uint64_t       start_offset;
};

// Central → caller: 다운로드 청크 (첫 청크에 .info 동봉)
struct __attribute__((packed)) PktMissionFileDlData {
    MissionFileKey key;
    uint64_t       total_bytes;
    uint64_t       offset;
    uint32_t       chunk_bytes;
    uint8_t        is_first;        // 1: info_data 유효
    uint8_t        is_last;
    uint8_t        _pad[2];
    char           info_data[1024];  // is_first 일 때만
    // 뒤에 raw bytes [chunk_bytes]
};

// any → Central: 파일 삭제
struct __attribute__((packed)) PktMissionFileDelete {
    MissionFileKey key;
};

// any → Central: archive 파일 note 갱신 (Central 이 사이드카 Note 기입 후 list 재발송)
struct __attribute__((packed)) PktMissionFileSetNote {
    MissionFileKey key;
    char           note[256];
};

// any → Central: 파일 이름 변경 (subdir 내에서만)
struct __attribute__((packed)) PktMissionFileRename {
    MissionFileKey key;
    char           new_filename[128];
};

// Central → HOST: PUSH 완료 (or 실패) ACK
//   status: 0=ok (file fully committed), 1=io error, 2=protocol error, 3=key invalid
struct __attribute__((packed)) PktMissionFilePushAck {
    MissionFileKey key;
    uint8_t        transfer_id;
    uint8_t        status;
    uint8_t        _pad[2];
    uint64_t       total_bytes;     // 실제 디스크에 쓰인 바이트
    char           error_msg[64];
};

// any → Central: 미션 아카이브 파일을 DB 로 복사 (서버 내부 복사, 전송 없음)
// .info 사이드카가 있으면 같이 복사한다. DB 에 같은 이름이 이미 있으면
// 크기를 비교해 같으면 건너뛰고, 다르면 덮어쓴다.
struct __attribute__((packed)) PktDbSaveFromArchive {
    MissionFileKey key;
    char           operator_name[32];
};

// ── Wire helpers ──────────────────────────────────────────────────────────
inline std::vector<uint8_t> make_packet(PacketType type,
                                         const void* payload, uint32_t len){
    std::vector<uint8_t> pkt(PKT_HDR_SIZE + len);
    PktHdr* h = reinterpret_cast<PktHdr*>(pkt.data());
    memcpy(h->magic, BEWE_MAGIC, 4);
    h->type = static_cast<uint8_t>(type);
    h->len  = len;
    if(len && payload)
        memcpy(pkt.data() + PKT_HDR_SIZE, payload, len);
    return pkt;
}

inline bool send_all(int fd, const void* buf, size_t len){
    const uint8_t* p = static_cast<const uint8_t*>(buf);
    while(len > 0){
        ssize_t r = send(fd, p, len, MSG_NOSIGNAL);
        if(r <= 0) return false;
        p += r; len -= r;
    }
    return true;
}

// Returns:  1 = OK,  0 = timeout (EAGAIN),  -1 = error/disconnect
// On -1, errno is set: real recv() errno on syscall failure, or ECONNRESET on peer-close
// (r==0). Without this, callers would see stale errno from earlier syscalls (e.g. mkdir
// EEXIST=17), producing misleading "(File exists)" diagnostics.
inline int recv_all_ex(int fd, void* buf, size_t len, const std::atomic<bool>& alive){
    uint8_t* p = static_cast<uint8_t*>(buf);
    size_t remaining = len;
    while(remaining > 0){
        if(!alive.load(std::memory_order_relaxed)){ errno = ECONNRESET; return -1; }
        ssize_t r = recv(fd, p, remaining, 0);
        if(r > 0){ p += r; remaining -= r; continue; }
        if(r == 0){ errno = ECONNRESET; return -1; }  // peer closed
        if(errno == EAGAIN || errno == EWOULDBLOCK){
            if(remaining == len) return 0;             // nothing read yet → timeout
            continue;                                  // partial read → retry
        }
        return -1;                                     // real error (errno already set)
    }
    return 1;
}

// Legacy wrapper (blocking, used during AUTH handshake before timeout is set)
inline bool recv_all(int fd, void* buf, size_t len){
    uint8_t* p = static_cast<uint8_t*>(buf);
    while(len > 0){
        ssize_t r = recv(fd, p, len, 0);
        if(r <= 0) return false;
        p += r; len -= r;
    }
    return true;
}

inline bool send_packet(int fd, PacketType type, const void* payload, uint32_t len){
    auto pkt = make_packet(type, payload, len);
    return send_all(fd, pkt.data(), pkt.size());
}

