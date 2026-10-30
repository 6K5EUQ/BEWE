#pragma once
#include <string>

// Boot args parsed from CLI in main.cpp.
// GUI: mode_set 이면 ui.cpp 가 globe 를 건너뛰고 바로 JOIN 에 들어간다.
// HOST: station_name 이 있으면 cli_host 가 위치 메뉴를 건너뛰고 이 값으로 기지를 연다 (임시 기지).
struct SessionArgs {
    bool        mode_set = false;
    std::string mode;          // "join"
    std::string station_id;    // Central room id (JOIN)
    std::string station_name;  // display name (both)
    float       station_lat = 0.f;
    float       station_lon = 0.f;   // East-positive (argv 그대로)
    bool        station_loc_set = false;  // --station-lat / --station-lon 이 주어짐
};

extern SessionArgs g_session_args;
