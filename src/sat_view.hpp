#pragma once
#include <string>
#include <ctime>

class GlobeRenderer;
struct ImGuiIO;

// Refresh assets/tle/sot_tle.txt and assets/tle/starlink_tle.txt from
// celestrak.org via curl. Skips work if the local files are <1 week old.
// Refresh SOI_tle.txt only (per-satellite CATNR query, 24h throttle).
void sat_tle_refresh_soi(bool force = false);

void sat_view_init();                 // load sot_tle.txt + starlink_tle.txt + SOI_tle.txt
void sat_view_draw(GlobeRenderer& globe, ImGuiIO& io, time_t now_utc);

// 수동 TLE 갱신 (chat 명령 `/Update TLEs` 트리거용).
// Central 에 최근 all_ 스냅샷을 요청하고 sat list 재로드.
// 반환: 사람이 읽을 결과 문구 (성공/실패 이유). 채팅에 그대로 띄운다.
std::string sat_view_update_tle_status();
// Central 에서 새 카탈로그가 도착했을 때 다시 읽는다.
void sat_view_reload();

// Returns true if a satellite marker was hit (and selection updated).
// Caller should skip station/pick logic when true.
bool sat_view_handle_click(GlobeRenderer& globe, float mx, float my);
