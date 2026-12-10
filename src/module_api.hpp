#pragma once
// ── BEWE 모듈 시스템 (선택 설치형 demod/프로토콜 해독 모듈) ────────────────
//
// src/modules/<id>/ 폴더가 존재하면 static-init 으로 자기등록. 폴더가 없으면
// 레지스트리가 비고 모든 hook 은 no-op — 코어는 모듈의 존재를 모른다.
// 코어는 모듈 헤더를 include 하지 않는다 (이 파일이 유일한 경계).
//
// 데이터/제어 흐름 (Central 컨트롤플레인):
//   런처(DEMOD 패널)에서 전 스테이션 채널 타깃 목록을 Central 에서 받아
//   원하는 채널에 디코드를 on/off (누구나, 전 유저 동기화).
//   HOST 가 복조 → BEWE_MK_DATA 로 Central 전송 → Central 이 일 단위 저장 +
//   Recv 구독 JOIN 에게 팬아웃. JOIN 이 Recv 켜면 오늘 히스토리 수신 후 라이브.
#include "net_protocol.hpp"
#include <cstdint>
#include <cstddef>
#include <functional>
#include <map>
#include <string>
#include <vector>

struct FFTViewer;

struct BeweModule {
    const char* id;        // wire id, 7자 이내 ("acars")
    const char* label;     // DEMOD 패널 표시 이름 ("ACARS")
    uint8_t target_modes;  // 적합 채널 demod 모드 비트 (1<<DM_AM 등). 0 = 채널타깃형 아님
    // 신호 규격이 요구하는 채널 대역폭 (Hz). 0 = 미지정(사용자가 그린 폭을 그대로 씀).
    // detect 채널이 신호를 잡으면 중심주파수는 검출값으로, **폭은 이 값으로** 필터를 잡는다
    // — 디코더가 원하는 통과대역과 화면의 필터가 어긋나지 않게 하고, 버스트마다 검출 폭이
    // 흔들려도 디코더 입력이 흔들리지 않게 한다.
    float spec_bw_hz;
    // true = 디코드가 켜진 채널의 필터 폭을 spec_bw_hz 로 고정한다. 켜는 순간 중심 기준으로
    // 맞추고, 켜져 있는 동안 리사이즈 요청은 폭을 되돌린다(이동은 허용).
    bool lock_bw;
    // ── GUI hooks (CLI 빌드에선 nullptr) ──
    void (*init)(FFTViewer& v);                            // 시작 시 1회 (DB 로드 등)
    void (*draw_content)(FFTViewer& v, bool just_opened);  // 데이터 뷰 탭 내용
    // ── HOST hooks ──
    bool (*host_start)(FFTViewer& v, int ch_idx);          // 워커 시작 (성공 여부)
    void (*host_stop)(FFTViewer& v, int ch_idx);           // 워커 정지
    void (*on_ch_stop)(FFTViewer& v, int ch_idx);          // 채널 demod 종료/모드변경 → 정리
    // HOST: 주기 호출(~1Hz, bewe_mod_reconcile 안). 운용자가 켜 주는 게 아니라 **채널 상태를
    // 보고 스스로 무장/해제**하는 모듈용 — 예: detect 채널이 생기면 자동으로 붙는 분류기.
    // 여기서 bewe_mod_set_target() 을 부르면 host_start/host_mask/ring공급/JOIN 표시가
    // 전부 기존 경로를 그대로 탄다. nullptr = 미사용.
    void (*host_poll)(FFTViewer& v);
    // ── 코어 STATUS 패널에 얹히는 것들 (GUI). 전부 nullptr 가능 ──
    // 코어는 모듈 id 를 모른 채 등록된 모듈을 훑어 그린다 — 그래야 모듈 폴더를
    // 지웠을 때 코어 바이너리에 그 이름이 안 남는다.
    const char* ch_btn;    // 채널 행 버튼 라벨 ("AMC"). nullptr = 버튼 없음
    // 그 버튼의 상태/토글. nullptr 이면 코어가 공유 host_mask(bewe_mod_ch_on)로 판단한다.
    // 운용자마다 다른 모듈은 이 둘을 채워 자기 로컬 상태를 쓴다.
    bool (*ch_btn_on)(int ch_idx);
    void (*ch_btn_set)(FFTViewer& v, int ch_idx, bool on);
    const char* panel;     // STATUS 접이식 섹션 제목. nullptr = 섹션 없음
    void (*draw_panel)(FFTViewer& v);   // 그 섹션 내용 (GUI 전용)
    // ── 데이터 수신 (JOIN/뷰어): 라이브 + 히스토리 레코드 공용 ──
    // station = 복조한 기지 station_id ("DGS-2_DGS-2" / "LOCAL")
    void (*on_data)(FFTViewer& v, const char* station, const uint8_t* d, size_t n);
    // ── 온디맨드 녹음(WAV) 페치 ──
    void (*on_rec_req)(FFTViewer& v, int ch, uint64_t rec_id);  // HOST: 요청 수신 → WAV 청크 회신
    void (*on_rec_data)(FFTViewer& v, uint64_t rec_id, uint32_t total, uint32_t off, const uint8_t* b, uint32_t n); // JOIN: 청크 수신
    // ── 단일 대상 온디맨드 전체 이력 (JOIN): d = 레코드 스트림(u32 len + MpData+payload)*.
    // 그 대상(예: MMSI) 기존 log 레코드를 이 전체 세트로 교체 (구독 요약과 중복 제거). nullptr=미지원.
    void (*on_vessel_hist)(FFTViewer& v, const uint8_t* d, size_t n);
    // ── 과거(전일) 데이터 조회 (JOIN, Hist 버튼) — 셋 다 구현해야 Hist 지원 ──
    // v 안 받음 (log/mtx 만 접근) → 재접속 리셋(set_my_station, v 없음) 에서도 복원 호출 가능.
    void (*log_stash)();     // 라이브 log → 임시버퍼 (Hist 진입; log 비움)
    void (*log_restore)();   // 임시버퍼 → log 복원 (Hist 종료; 과거 데이터 폐기)
    void (*on_hist_file)(const char* station, const char* data, size_t n); // 과거 JSONL 1개 파싱→log append
    // ── HOST: 주기 틱 (bewe_mod_reconcile 안, ~1Hz) + Central 저장 확인(ARCH_ACK) 수신 ──
    // 일 단위 데이터를 Central 로 올리고 확인을 받은 뒤 로컬을 정리하는 모듈용. nullptr = 미사용.
    void (*host_tick)(FFTViewer& v);
    void (*on_arch_ack)(const MpArchAck& a);
    // HOST: bewe_mod_emit_dedup 로 보낸 건이 다른 기지에 져서 버려졌다 → 로컬 사본(기록·파일) 삭제. nullptr = 미사용.
    void (*on_drop)(FFTViewer& v, uint64_t ref);
    // JOIN: 이 연결이 끊겼다 (NetClient recv 스레드에서 1회) → 연결별 진행 상태(청크 누적 등) 정리.
    // 프로세스 내부 API — 와이어 무관. nullptr = 미사용.
    void (*on_link_lost)(FFTViewer& v);
};

void bewe_register_module(const BeweModule& m);
const std::vector<BeweModule>& bewe_modules();

// ── 송신 백엔드 (코어가 연결; 인자 = PktModulePipe+payload 완성 버퍼) ──
void bewe_mod_set_send_up(std::function<bool(const void*, uint32_t)> f);    // JOIN→Central / (LAN 불사용)
void bewe_mod_set_broadcast(std::function<bool(const void*, uint32_t)> f); // HOST→relay(Central)
void bewe_mod_set_local_only(bool on);   // LOCAL 기지: Central 행 아카이브 push 차단

// ── 수신 라우팅 (코어 내부) ──
void bewe_mod_route(FFTViewer& v, bool host_side, const uint8_t* payload, size_t len);

// ── HOST 측 framework ──
void bewe_mod_host_announce(FFTViewer& v);                       // 전 모듈 STATE 브로드캐스트 (conn_open 등)
void bewe_mod_host_mask_clear(FFTViewer& v, const char* id, int ch); // 워커 자연 종료 → mask 정리+브로드캐스트
uint64_t bewe_mod_host_mask(const char* id);                     // HOST 자기 mask (ch 0~63)
bool bewe_mod_ch_decode_on(bool remote, int ch);                 // decode 활성 여부 (HOST=host_mask / JOIN=targets 미러)
// 이 채널에 켜진 디코더들이 요구하는 대역폭 (Hz). 없거나 전부 미지정이면 0.
// 여러 디코더가 동시에 켜져 있으면 가장 넓은 규격을 쓴다 (좁게 잡으면 신호가 잘린다).
// detect 가 신호를 잡을 때 필터 폭을 이 값으로 맞추는 데 쓴다 — 중심주파수는 검출값,
// 폭은 규격값.
float bewe_mod_ch_spec_bw(int ch);
bool  bewe_mod_ch_none_only(int ch);   // NONE 전용 디코더 동작 중 → 오디오 복조 생략
// 이 채널에 켜진 lock_bw 디코더의 규격 폭 (Hz). 없으면 0 → 리사이즈 자유.
float bewe_mod_ch_lock_bw(int ch);
void bewe_mod_reconcile(FFTViewer& v);                           // want↔host_mask 재조정 (HOST 주기 호출)
void bewe_mod_want_clear_ch(int ch);                             // 채널 진짜 삭제 시 그 ch want 해제
// ── 모듈 가용성 (그 기지에서 이 모듈이 실제로 동작 가능한가) ────────────────
// HOST 가 선언하고 STATE 로 전파된다. AMC 처럼 외부 의존(venv/모델)이 있는 모듈은
// 설치 안 된 기지에서 버튼을 눌러 봐야 아무 일도 안 나므로, 그걸 미리 보여준다.
// 전송은 MpState.mask 의 상위 비트를 쓴다 — MAX_CHANNELS(50) 위는 비어 있어서
// 와이어 크기도 Central 도 안 건드린다.
void bewe_mod_set_avail(const char* id, bool ok);                     // HOST 선언
bool bewe_mod_avail(const char* id, const char* station);             // 조회 (""=로컬)
// 그 기지 그 채널에서 이 모듈이 돌고 있나 (버튼 점등용). station "" = 로컬 host_mask.
bool bewe_mod_ch_on(const char* id, const char* station, int ch);
// HOST → Central: 모듈 패킷 1개 송신 (id=모듈, kind=BEWE_MK_*). 송신로가 없으면(JOIN/미접속) false.
bool bewe_mod_host_send(const char* id, uint8_t kind, const void* d, size_t n);
bool bewe_mod_host_ready();   // HOST 의 Central 송신로가 있나 (LOCAL 기지는 false)
// 모듈 기지 데이터 로컬 저장 폴더: data_dir/modules/<id>/<기지>/ (없으면 만든다).
// 기지는 cli_host 가 기지 선택 직후(채널 복원·워커 기동 전) 1회 설정. 미설정 = "LOCAL".
// 아카이브 push 도 이 폴더만 본다 — 같은 PC 에서 돌았던 다른 기지의 파일은 건드리지 않는다.
void        bewe_mod_set_store_station(const char* name);
std::string bewe_mod_store_dir(const char* id);
const char* bewe_mod_store_station();
void bewe_mod_rec_request(const char* id, const char* station, int ch, uint64_t rec_id);            // JOIN→HOST: 녹음 WAV 요청
void bewe_mod_rec_send(const char* id, uint64_t rec_id, uint32_t total, uint32_t off, const void* b, uint32_t n); // HOST→JOIN: WAV 청크 회신
// HOST 워커 → 디코드 1건 방출: Central 전송(+로컬 뷰 반영). payload = 모듈 정의 레코드
void bewe_mod_emit(FFTViewer& v, const char* id, const void* payload, size_t n);
// 기지 간 중복 판정 대상 1건 방출 (예: 여러 기지가 같이 받는 통화). Central 이 hold_ms 보류 후
// 다른 기지의 같은 건 (key 같고 |f|<=tol_hz, |t|<=win_ms) 과 score 를 비교해 큰 쪽만 저장·팬아웃하고,
// 진 기지엔 on_drop(ref) 를 부른다. 로컬 뷰 반영은 bewe_mod_emit 과 같다.
struct BeweDedup { uint32_t key, tol_hz, win_ms, hold_ms; double f_hz; int64_t t_ms; float score; uint64_t ref; };
void bewe_mod_emit_dedup(FFTViewer& v, const char* id, const void* payload, size_t n, const BeweDedup& dd);

// ── 채널별 디코드 통계 (코어 보관, 모듈이 on_data 에서 1건마다 bump) ──
// key = (id, station_raw, ch). 누적 건수 = DEMOD 테이블 Data 컬럼.
// 와이어 변경 없음 — 레코드가 보이는 곳(HOST 로컬 / Recv 구독 JOIN)에서만 집계.
void bewe_mod_stat_bump(const char* id, const char* station, int ch, int64_t t_ms);
// HOST: 채널 ch 에서 도는 디코더의 누적건수 + 동작경과(초) — ChSyncEntry/LOCAL 타깃 채움용
void bewe_mod_host_ch_decstat(int ch, uint32_t& count, uint32_t& runtime_s);
// HOST: 채널 ch Holding 진입(true)/이탈(false) — runtime 누적 freeze/resume (디코더 워커가 호출)
void bewe_mod_host_ch_hold(int ch, bool holding);

// ── JOIN/뷰어 측 framework (런처·뷰 UI 가 사용) ──
bool bewe_mod_recv(const char* id);                              // Recv 구독 상태
void bewe_mod_set_recv(FFTViewer& v, const char* id, bool on);   // 구독 토글 (on → 히스토리+라이브)
bool bewe_mod_hist_loading(const char* id);
// JOIN→Central: 단일 대상(key=AIS MMSI)의 오늘 전체 이력 온디맨드 요청. 응답 레코드는
// on_data 로 흘러 log 에 병합 (구독 요약이 보낸 최초/최근만 → 전체로 채워짐). 뷰가 배 활성화 시 호출.
void bewe_mod_req_vessel(const char* id, uint32_t key);
// ── 과거 데이터 조회 (Hist 버튼; HOST 가 00시 push 한 전일 아카이브를 Central 서 다운로드) ──
struct BeweHistDate { char date[9]; uint32_t bytes; uint8_t stations; };  // date="YYYYMMDD"
bool bewe_mod_hist_supported(const char* id);                    // 모듈이 Hist 훅 구현?
void bewe_mod_hist_list_req(const char* id);                     // 날짜 목록 요청 (Hist 팝업 열 때)
std::vector<BeweHistDate> bewe_mod_hist_dates(const char* id);   // 수신된 날짜 목록
bool bewe_mod_hist_list_loading(const char* id);
// Hist 진입/날짜 전환: 라이브 log 버퍼 대피(첫 진입) + Recv OFF + 그 날짜 데이터 다운로드→오버레이
void bewe_mod_hist_fetch(FFTViewer& v, const char* id, const char* date8);
// Hist 종료 (Recv ON 클릭): 과거 데이터 폐기 + 버퍼 복원 + 재구독 (clear 없음)
void bewe_mod_hist_exit(FFTViewer& v, const char* id);
bool bewe_mod_hist_mode(const char* id, char* date8_out /*[9], nullable*/);  // 현재 과거조회 모드?
bool bewe_mod_hist_fetching(const char* id);                     // 과거 데이터 다운로드 중?
void bewe_mod_req_ch_list(const char* id);                       // 타깃 목록 요청 (런처 폴링)
std::vector<MpChEntry> bewe_mod_targets(FFTViewer& v, const char* id); // 타깃 목록 (LOCAL 이면 로컬 채널)
void bewe_mod_set_target(FFTViewer& v, const char* id, const char* station, int ch, bool on); // 디코드 on/off
// 운용자별 on/off. ACARS/AIS 처럼 "한 번 복조해 모두가 같은 걸 본다" 가 맞는 모듈은
// 위 공유 버전을 쓰고, AMC 처럼 **각자 보고 싶은 채널이 다른** 모듈은 이쪽을 쓴다.
// HOST 는 채널마다 켠 운용자 집합을 들고 있다가 마지막 한 명이 끌 때만 워커를 내린다
// — 남이 껐다고 내 분류가 멈추면 안 되기 때문이다.
// 와이어는 MpSet 뒤에 owner[24] 를 덧붙일 뿐이라 구조체 크기·Central 무변경이고,
// 구/신 혼용도 안전하다 (구 HOST 는 뒤를 무시, 신 HOST 는 owner 없으면 공유로 취급).
void bewe_mod_set_target_owned(FFTViewer& v, const char* id, const char* station,
                               int ch, bool on, const char* owner);
// 채널필터 geometry/mode 변경 (어느 기지든): center/bw → lo/hi, mode=0/1/2. 원격은 Central
// 경유 해당 HOST 적용 + CHANNEL_SYNC 로 전 유저 동기화. LOCAL/HOST 는 즉시 적용.
void bewe_mod_edit_ch(FFTViewer& v, const char* station, int ch, int mode, float lo, float hi);
// 채널 생성/삭제 (어느 기지든). 원격은 Central 경유 해당 HOST 적용 + CHANNEL_SYNC 동기화.
// add: HOST 가 빈 슬롯 선택; lo/hi/mode 는 새 채널 초기값. del: ch 로 지정.
void bewe_mod_add_ch(FFTViewer& v, const char* station, int mode, float lo, float hi);
void bewe_mod_del_ch(FFTViewer& v, const char* station, int ch);
// HOST: 채널 geometry/SR 변경 시 그 채널서 도는 디코더를 새 band 로 재시작 (mask 유지).
// 디코더는 채널 audio 모드 무관(IQ 직접 탭). 채널 없으면 no-op.
void bewe_mod_ch_retune(FFTViewer& v, int ch);
bool bewe_mod_sdr_down(const FFTViewer& v);    // 워커 자연 종료가 SDR 탓인가 (mask 유지 판단)
void bewe_mod_host_suspend_all(FFTViewer& v);   // SDR 정지 전: 워커만 내림, mask 유지
void bewe_mod_host_resume_all(FFTViewer& v);    // SDR 재가동 후: mask 의 디코더 재기동
// 기지 하드웨어 튜닝 변경 (어느 기지든): cf_mhz / sr_msps. 0 = 그 필드 유지.
// 원격은 Central 경유 해당 HOST 적용, LOCAL/HOST 는 즉시. CF/SR 은 STATE 폴링으로 전 유저 반영.
void bewe_mod_tune(FFTViewer& v, const char* station, float cf_mhz, float sr_msps);
const char* bewe_mod_my_station();                               // 자기 station_id ("" = LOCAL)
void bewe_mod_set_my_station(const char* station_id);            // 코어가 접속 시 설정
// 코어가 JOIN 연결 끊김 시 호출 (recv 스레드): 구독/이력 전송 등 연결별 상태 해제 + 모듈 on_link_lost
void bewe_modules_link_lost(FFTViewer& v);
