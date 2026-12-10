#pragma once
// ── DMR 모듈 내부 공유 선언 (모듈 밖에서 include 금지) ──────────────────────
#include "dmr_meta.hpp"
#include "config.hpp"
#include <atomic>
#include <deque>
#include <mutex>
#include <string>
#include <vector>

struct FFTViewer;

namespace dmr_mod {

extern std::mutex              mtx;
extern std::deque<DmrRecord>   log;   // pop-front O(1) (vector 는 O(n))
extern char                    filter[64];
constexpr int LOG_MAX = 100000;

// 워커 슬롯 접근자 (dmr_module.cpp)
std::atomic<size_t>& worker_rp(int ch);
bool worker_stop_req(int ch);
void worker_natural_exit(FFTViewer& v, int ch);

// HOST 워커 (dmr_decode.cpp)
void worker(FFTViewer& v, int ch_idx);
// 워커 → 스탬프 + 호스트 아카이브 + framework emit
void host_emit(FFTViewer& v, DmrRecord m);

// 공통 (dmr_module.cpp)
void append_log(const DmrRecord& m);
void store_append(const DmrRecord& m);          // ~/BEWE/modules/dmr/<기지>/dmr_YYYYMMDD.jsonl
bool store_read_today(std::string& out);
void store_parse_jsonl(const char* data, size_t n, std::vector<DmrRecord>& out);

// 통화 녹음 일자 폴더: <data>/modules/dmr/YYYY-MM-DD (KST). ms = 통화 시작(rec_id).
std::string rec_day_dir_path(int64_t t_ms);   // 경로만 (만들지 않음 — 조회용)
std::string rec_day_dir_ms(int64_t t_ms);     // 만들고 반환 (녹음 시작용)

// 온디맨드 녹음 WAV 페치 (dmr_module.cpp) — 뷰에서 폴링/정리
int  dmr_rec_state(uint64_t rec_id, std::string& path);   // 0=대기, 2=ready(path), 3=파일없음
void dmr_rec_cleanup();                                   // bewe 종료 시 임시파일 제거
uint32_t dmr_rec_link_gen();                              // 연결 끊김마다 +1 — 뷰가 대기 중 재생요청 해제

#ifndef BEWE_HEADLESS
void draw_content(FFTViewer& v, bool just_opened);
void local_load_today(FFTViewer& v);
// 통화 네트워크 그래프 (dmr_net_view.cpp): 무전기(src) - TG(dst) force-directed
struct NetCall { uint32_t src, tg; bool priv, enc; int64_t talk_ms; };
void draw_net(const std::vector<NetCall>& calls, uint64_t gen, float w, float h);
#endif

} // namespace dmr_mod
