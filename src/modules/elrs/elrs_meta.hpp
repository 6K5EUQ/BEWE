#pragma once
// ── ELRS(ExpressLRS 2.4GHz) 수동 탐지 레코드 + wire 포맷 ─────────────────────
// SX1280 LoRa 조종링크를 수동 수신해 탐지·식별·텔레메트리 해독한다. 비행 중 전파간섭
// 현황 파악용. 레코드 1건 = "한 링크의 주기 요약"(1초): 복구 UID·레이트·홉수·CRC율·텔레메트리.
#include <cstdint>
#include <cstring>

struct ElrsRecord {
    int64_t  t_ms = 0;        // wall time (호스트 스탬프)
    float    freq = 0.f;      // 채널 중심 MHz (스탬프)
    int      ch   = 0;        // 채널필터 인덱스
    // ── 링크 식별 ──
    uint8_t  uid2=0, uid3=0, uid4=0, uid5=0;   // 복구 UID (UID0/1 은 전파로 불가)
    uint8_t  locked=0;        // 0=식별중 1=FHSS 시드 락 완료
    uint16_t lock_q=0;        // 홉 일치율 permille (0..1000)
    // ── 링크 규격 ──
    uint8_t  rate_idx=255;    // RATES 인덱스 (255=미상)
    uint16_t npkt=0;          // 이 창에서 관측한 버스트 수
    uint16_t nhop=0;          // 관측한 고유 홉 채널 수 (0..80)
    uint16_t crc_n=0, crc_ok=0;   // CRC 시도/통과
    // ── 텔레메트리 (DATA-DL MAVLink2 에서 추출; has_* 로 유효성) ──
    uint8_t  has_pos=0;  double lat=0, lon=0;  float alt=0;
    uint8_t  has_att=0;  float roll=0, pitch=0, yaw=0;
    uint8_t  has_bat=0;  float volt=0, cur=0;
    // ── 조종신호(RC, 상행 typ=0). 수신 전용 표시: 채널값·arm 상태 ──
    uint8_t  has_rc=0;   uint16_t rc_cnt=0;    // RC 버스트 수(이 창)
    uint16_t rc[4]={};   // AETR 아날로그 4채널 raw (0..2047 추정, hybrid8 언팩; 표시용)
    uint8_t  rc_arm=0;   // AUX1(arm) 추정
    // ── 비행상태 (HEARTBEAT) / 속도 (VFR_HUD) ──
    uint8_t  has_hb=0;   uint8_t armed=0, ap_type=0; uint32_t custom_mode=0;  // armed·오토파일럿·모드코드
    uint8_t  link_mode=0;   // 0=미상 1=MAVLink2 2=CRSF (DATA 페이로드 자동판별)
    uint8_t  has_vfr=0;  float gspd=0;   // 대지속도 m/s
    // ── 홈/이륙 지점 (HOME_POSITION) — 조종자 위치 근사 ──
    uint8_t  has_home=0; double home_lat=0, home_lon=0; float home_alt=0;
    // ── 의도(비행계획·목적지) ──
    uint8_t  has_mc=0;   uint16_t cur_wp=0;                       // MISSION_CURRENT: 현재 WP seq
    uint8_t  has_tgt=0;  double tgt_lat=0, tgt_lon=0; float tgt_alt=0;  // POSITION_TARGET_GLOBAL_INT: 명령 목적지
    uint8_t  has_nav=0;  int16_t nav_brg=0; uint16_t wp_dist=0;   // NAV_CONTROLLER_OUTPUT: 목표방위·거리
    uint8_t  has_wp=0;   uint8_t wp_n=0; double wp_lat[8]={}, wp_lon[8]={};  // MISSION_ITEM_INT: 경로점(앞 8개)
    // ── 메타 ──
    char     station[16] = {};   // 복조 기지 표시명
};

// 비행모드 코드 → 이름 (PX4 autopilot=12 전개, ArduCopter=3 기본, 그 외 숫자).
inline const char* elrs_mode_name(uint8_t ap_type, uint32_t cm){
    if(ap_type==12){   // MAV_AUTOPILOT_PX4
        unsigned main=(cm>>16)&0xFF, sub=(cm>>24)&0xFF;
        switch(main){
            case 1: return "MANUAL"; case 2: return "ALTITUDE"; case 3: return "POSITION";
            case 5: return "ACRO";   case 6: return "OFFBOARD"; case 7: return "STABILIZED"; case 8: return "RATTITUDE";
            case 4: switch(sub){ case 1: return "READY"; case 2: return "TAKEOFF"; case 3: return "HOLD";
                                 case 4: return "MISSION"; case 5: return "RTL"; case 6: return "LAND";
                                 case 8: return "FOLLOW"; case 10: return "VTOL TAKEOFF"; default: return "AUTO"; }
            default: return "?";
        }
    }
    if(ap_type==3){   // ArduCopter
        switch(cm){ case 0: return "STABILIZE"; case 1: return "ACRO"; case 2: return "ALTHOLD"; case 3: return "AUTO";
                    case 4: return "GUIDED"; case 5: return "LOITER"; case 6: return "RTL"; case 7: return "CIRCLE";
                    case 9: return "LAND"; case 16: return "POSHOLD"; case 17: return "BRAKE"; default: return "?"; }
    }
    return "?";
}

// RATES: name, interval_ms, SF, CR_den, OTA_bytes, NPRE (ELRS_UAV decoder/uavdetect.py 와 동기)
struct ElrsRate { const char* name; double iv_ms; int sf; int cr_den; int ota; int npre; };
static const ElrsRate ELRS_RATES[6] = {
    {"500Hz",   2.000, 5, 6,  8, 12},
    {"333Full", 3.003, 5, 8, 13, 12},
    {"250Hz",   4.000, 6, 8,  8, 14},
    {"150Hz",   6.666, 7, 8,  8, 12},
    {"100Full",10.000, 7, 8, 13, 12},
    {"50Hz",   20.000, 8, 8,  8, 12},
};
inline const char* elrs_rate_name(uint8_t i){ return i<6 ? ELRS_RATES[i].name : "?"; }

// wire 포맷 (framework BEWE_MK_DATA payload; station 은 MpData 봉투가 운반)
struct __attribute__((packed)) ElrsWireMsg {
    int64_t  t_ms; float freq; int32_t ch;
    uint8_t  uid2, uid3, uid4, uid5, locked;
    uint16_t lock_q;
    uint8_t  rate_idx;
    uint16_t npkt, nhop, crc_n, crc_ok;
    uint8_t  has_pos; double lat, lon; float alt;
    uint8_t  has_att; float roll, pitch, yaw;
    uint8_t  has_bat; float volt, cur;
    uint8_t  has_rc; uint16_t rc_cnt; uint16_t rc[4]; uint8_t rc_arm;
    uint8_t  has_hb; uint8_t armed, ap_type; uint32_t custom_mode;
    uint8_t  has_vfr; float gspd;
    uint8_t  has_home; double home_lat, home_lon; float home_alt;
    uint8_t  has_mc; uint16_t cur_wp;
    uint8_t  has_tgt; double tgt_lat, tgt_lon; float tgt_alt;
    uint8_t  has_nav; int16_t nav_brg; uint16_t wp_dist;
    uint8_t  has_wp; uint8_t wp_n; double wp_lat[8], wp_lon[8];
    uint8_t  link_mode;
};

inline void elrs_msg_to_wire(const ElrsRecord& m, ElrsWireMsg& w){
    memset(&w, 0, sizeof(w));
    w.t_ms=m.t_ms; w.freq=m.freq; w.ch=m.ch;
    w.uid2=m.uid2; w.uid3=m.uid3; w.uid4=m.uid4; w.uid5=m.uid5;
    w.locked=m.locked; w.lock_q=m.lock_q; w.rate_idx=m.rate_idx;
    w.npkt=m.npkt; w.nhop=m.nhop; w.crc_n=m.crc_n; w.crc_ok=m.crc_ok;
    w.has_pos=m.has_pos; w.lat=m.lat; w.lon=m.lon; w.alt=m.alt;
    w.has_att=m.has_att; w.roll=m.roll; w.pitch=m.pitch; w.yaw=m.yaw;
    w.has_bat=m.has_bat; w.volt=m.volt; w.cur=m.cur;
    w.has_rc=m.has_rc; w.rc_cnt=m.rc_cnt; for(int i=0;i<4;i++) w.rc[i]=m.rc[i]; w.rc_arm=m.rc_arm;
    w.has_hb=m.has_hb; w.armed=m.armed; w.ap_type=m.ap_type; w.custom_mode=m.custom_mode;
    w.has_vfr=m.has_vfr; w.gspd=m.gspd;
    w.has_home=m.has_home; w.home_lat=m.home_lat; w.home_lon=m.home_lon; w.home_alt=m.home_alt;
    w.has_mc=m.has_mc; w.cur_wp=m.cur_wp;
    w.has_tgt=m.has_tgt; w.tgt_lat=m.tgt_lat; w.tgt_lon=m.tgt_lon; w.tgt_alt=m.tgt_alt;
    w.has_nav=m.has_nav; w.nav_brg=m.nav_brg; w.wp_dist=m.wp_dist;
    w.has_wp=m.has_wp; w.wp_n=m.wp_n; for(int i=0;i<8;i++){ w.wp_lat[i]=m.wp_lat[i]; w.wp_lon[i]=m.wp_lon[i]; }
    w.link_mode=m.link_mode;
}
inline void elrs_wire_to_msg(const ElrsWireMsg& w, ElrsRecord& m){
    m = ElrsRecord{};
    m.t_ms=w.t_ms; m.freq=w.freq; m.ch=w.ch;
    m.uid2=w.uid2; m.uid3=w.uid3; m.uid4=w.uid4; m.uid5=w.uid5;
    m.locked=w.locked; m.lock_q=w.lock_q; m.rate_idx=w.rate_idx;
    m.npkt=w.npkt; m.nhop=w.nhop; m.crc_n=w.crc_n; m.crc_ok=w.crc_ok;
    m.has_pos=w.has_pos; m.lat=w.lat; m.lon=w.lon; m.alt=w.alt;
    m.has_att=w.has_att; m.roll=w.roll; m.pitch=w.pitch; m.yaw=w.yaw;
    m.has_bat=w.has_bat; m.volt=w.volt; m.cur=w.cur;
    m.has_rc=w.has_rc; m.rc_cnt=w.rc_cnt; for(int i=0;i<4;i++) m.rc[i]=w.rc[i]; m.rc_arm=w.rc_arm;
    m.has_hb=w.has_hb; m.armed=w.armed; m.ap_type=w.ap_type; m.custom_mode=w.custom_mode;
    m.has_vfr=w.has_vfr; m.gspd=w.gspd;
    m.has_home=w.has_home; m.home_lat=w.home_lat; m.home_lon=w.home_lon; m.home_alt=w.home_alt;
    m.has_mc=w.has_mc; m.cur_wp=w.cur_wp;
    m.has_tgt=w.has_tgt; m.tgt_lat=w.tgt_lat; m.tgt_lon=w.tgt_lon; m.tgt_alt=w.tgt_alt;
    m.has_nav=w.has_nav; m.nav_brg=w.nav_brg; m.wp_dist=w.wp_dist;
    m.has_wp=w.has_wp; m.wp_n=w.wp_n; for(int i=0;i<8;i++){ m.wp_lat[i]=w.wp_lat[i]; m.wp_lon[i]=w.wp_lon[i]; }
    m.link_mode=w.link_mode;
}
