#pragma once
// ── ELRS 모듈 내부 공유 선언 (모듈 밖에서 include 금지) ─────────────────────
#include "elrs_meta.hpp"
#include "config.hpp"
#include <atomic>
#include <deque>
#include <mutex>
#include <string>
#include <vector>

struct FFTViewer;

namespace elrs_mod {

extern std::mutex              mtx;
extern std::deque<ElrsRecord>  log;   // pop-front O(1) (vector 는 O(n))
extern uint64_t                log_gen;
extern char                    filter[64];
constexpr int LOG_MAX = 50000;

// 워커 슬롯 접근자 (elrs_module.cpp)
std::atomic<size_t>& worker_rp(int ch);
bool worker_stop_req(int ch);
void worker_natural_exit(FFTViewer& v, int ch);

// HOST 워커 (elrs_decode.cpp)
void worker(FFTViewer& v, int ch_idx);
void host_emit(FFTViewer& v, ElrsRecord m);

// 공통 (elrs_module.cpp)
void append_log(const ElrsRecord& m);
void store_append(const ElrsRecord& m);
bool store_read_today(std::string& out);
void store_parse_jsonl(const char* data, size_t n, std::vector<ElrsRecord>& out);

#ifndef BEWE_HEADLESS
void draw_content(FFTViewer& v, bool just_opened);
void local_load_today(FFTViewer& v);
#endif

} // namespace elrs_mod
