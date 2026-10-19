#pragma once
// ── DMR 레코드 + wire 포맷 + 라벨 (ETSI TS 102 361) ─────────────────────────
// 메타데이터/시그널링만 (AMBE 음성 제외). Tier II 컨벤셔널 + 범용 LC/CSBK.
// ais_meta.hpp 구조 미러. station 은 Record 에만(MpData 봉투 운반), Wire 엔 없음.
#include <cstdint>
#include <cstdio>
#include <cstring>

struct DmrRecord {
    int64_t  t_ms = 0;          // 호스트 스탬프
    float    freq = 0.f;        // 채널 중심 MHz (호스트 스탬프)
    int      ch   = 0;          // 채널필터 인덱스
    bool     crc_ok = false;    // FEC/CRC 검증 통과
    int      slot = 0;          // 0=미상, 1/2 = TS1/TS2
    int      color_code = -1;   // 0..15 (-1=미상)
    int      data_type = -1;    // Slot Type DataType (0..11, -1=voice/미상)
    int      flco = -1;         // Full LC opcode (-1=n/a)
    int      csbko = -1;        // CSBK opcode (-1=n/a)
    uint32_t src_id = 0;        // 소스 주소 (radio id)
    uint32_t dst_id = 0;        // 목적 주소 (talkgroup / radio id)
    int      call_type = -1;    // 0=group, 1=individual, -1=n/a
    bool     is_voice = false;  // 음성 활동
    bool     enc = false;       // 암호화 콜 (PI Header 선행 → AMBE 스크램블)
    uint64_t rec_id = 0;        // 통화 녹음 식별자(=호스트 WAV 파일명 키, 0=녹음없음)
    // ── 확장 (v15.36): LC/CSBK 에서 버리던 필드 + PI/Data Header + 통화 품질 ──
    int      fid = -1;          // Feature set ID (제조사, 0x10=Motorola …)
    int      svc = -1;          // Full LC Service Options (bit7 비상, bit6 암호, bit3 방송, bit2 OVCM, bit1-0 우선순위)
    bool     has_raw = false;   // CSBK 원본 80비트 보유
    uint8_t  raw[10] = {};      // CSBK LB/PF/CSBKO/FID/데이터 64비트 (CRC 제외)
    int      alg = -1, key = -1;   // PI Header 암호 방식 / 키 번호
    int      dpf = -1, sap = -1, blocks = -1;   // Data Header: 패킷형식 / SAP / 뒤따를 블록수
    int      vframes = 0;       // 통화 종료 요약: 음성 프레임 수 (>0 = 요약 레코드)
    float    ambe_err = -1.f;   // 통화 종료 요약: AMBE 프레임당 평균 오류수
    float    sig_db = -999.f;   // 통화 종료 요약: 채널 신호 평균 (dBFS)
    float    snr_db = -999.f;   // 통화 종료 요약: 채널 대역 내 SNR 평균 (dB, sq_sig - sq_nf)
    char     station[16] = {};  // 복조 기지 표시명 (DGS-2 / LOCAL)
    char     station_id[24] = {};  // 복조 기지 full id (WAV 페치 라우팅용; JOIN 전용, wire 무)
};

// wire 포맷 (BEWE_MK_DATA payload; station 은 MpData 봉투가 운반)
struct __attribute__((packed)) DmrWireMsg {
    int64_t  t_ms; float freq; int32_t ch;
    uint8_t  crc_ok; int8_t slot; int8_t color_code; int8_t data_type;
    int8_t   call_type; uint8_t is_voice; uint8_t enc; int16_t flco; int16_t csbko;
    uint32_t src_id; uint32_t dst_id; uint64_t rec_id;
};
// 확장부: DmrWireMsg 뒤에 덧붙임. 구 HOST 는 안 보냄(=기본값), 구 JOIN 은 앞부분만 읽음.
struct __attribute__((packed)) DmrWireExt {
    int16_t fid, svc, alg, key; int8_t dpf, sap; int16_t blocks;
    uint8_t has_raw; uint8_t raw[10];
    int32_t vframes; float ambe_err, sig_db;
};
struct __attribute__((packed)) DmrWireMsg2 { DmrWireMsg b; DmrWireExt x; };
// 확장부 2: DmrWireMsg2 뒤. 구 JOIN 은 Msg2 까지만 읽고, 구 HOST 레코드는 snr 기본값.
struct __attribute__((packed)) DmrWireExt2 { float snr_db; };
struct __attribute__((packed)) DmrWireMsg3 { DmrWireMsg2 a; DmrWireExt2 y; };

inline void dmr_msg_to_wire(const DmrRecord& m, DmrWireMsg3& w3){
    memset(&w3,0,sizeof(w3));
    DmrWireMsg2& w2=w3.a;
    w3.y.snr_db=m.snr_db;
    DmrWireMsg& w=w2.b;
    w.t_ms=m.t_ms; w.freq=m.freq; w.ch=m.ch;
    w.crc_ok=m.crc_ok?1:0; w.slot=(int8_t)m.slot; w.color_code=(int8_t)m.color_code;
    w.data_type=(int8_t)m.data_type; w.call_type=(int8_t)m.call_type;
    w.is_voice=m.is_voice?1:0; w.enc=m.enc?1:0; w.flco=(int16_t)m.flco; w.csbko=(int16_t)m.csbko;
    w.src_id=m.src_id; w.dst_id=m.dst_id; w.rec_id=m.rec_id;
    DmrWireExt& x=w2.x;
    x.fid=(int16_t)m.fid; x.svc=(int16_t)m.svc; x.alg=(int16_t)m.alg; x.key=(int16_t)m.key;
    x.dpf=(int8_t)m.dpf; x.sap=(int8_t)m.sap; x.blocks=(int16_t)m.blocks;
    x.has_raw=m.has_raw?1:0; memcpy(x.raw,m.raw,sizeof(x.raw));
    x.vframes=m.vframes; x.ambe_err=m.ambe_err; x.sig_db=m.sig_db;
}
// n = 수신 길이. 확장부가 없으면(구 HOST) 확장 필드는 기본값.
inline void dmr_wire_to_msg(const uint8_t* d, size_t n, DmrRecord& m){
    m = DmrRecord{};
    const DmrWireMsg& w=*reinterpret_cast<const DmrWireMsg*>(d);
    m.t_ms=w.t_ms; m.freq=w.freq; m.ch=w.ch;
    m.crc_ok=w.crc_ok!=0; m.slot=w.slot; m.color_code=w.color_code;
    m.data_type=w.data_type; m.call_type=w.call_type;
    m.is_voice=w.is_voice!=0; m.enc=w.enc!=0; m.flco=w.flco; m.csbko=w.csbko;
    m.src_id=w.src_id; m.dst_id=w.dst_id; m.rec_id=w.rec_id;
    if(n < sizeof(DmrWireMsg2)) return;
    const DmrWireExt& x=reinterpret_cast<const DmrWireMsg2*>(d)->x;
    m.fid=x.fid; m.svc=x.svc; m.alg=x.alg; m.key=x.key;
    m.dpf=x.dpf; m.sap=x.sap; m.blocks=x.blocks;
    m.has_raw=x.has_raw!=0; memcpy(m.raw,x.raw,sizeof(m.raw));
    m.vframes=x.vframes; m.ambe_err=x.ambe_err; m.sig_db=x.sig_db;
    if(n < sizeof(DmrWireMsg3)) return;
    m.snr_db=reinterpret_cast<const DmrWireMsg3*>(d)->y.snr_db;
}

// ── DataType (Slot Type 4비트, ETSI 9.3.6) ──────────────────────────────────
inline const char* dmr_datatype_name(int dt){
    static const char* T[16]={"PI Hdr","Voice LC Hdr","Term LC","CSBK","MBC Hdr",
        "MBC Cont","Data Hdr","Rate1/2","Rate3/4","Idle","Rate1","USBD","?","?","?","?"};
    return (dt>=0&&dt<16)?T[dt]:"";
}
// ── FLCO (Full LC opcode 6비트) ──────────────────────────────────────────────
inline const char* dmr_flco_name(int f){
    switch(f){
        case 0x00: return "Grp Voice";       // Group Voice Channel User
        case 0x03: return "UU Voice";        // Unit-Unit Voice Channel User
        case 0x04: return "Talker Alias Hdr";
        case 0x05: case 0x06: case 0x07: return "Talker Alias Blk";
        case 0x08: return "GPS Info";
        case 0x30: return "Term Data LC";
        default: return "";
    }
}
inline const char* dmr_calltype_name(int c){
    return c==0?"Group":c==1?"Individual":"";
}
// ── FID (Feature set ID = 제조사) ────────────────────────────────────────────
inline const char* dmr_fid_name(int f){
    switch(f){
        case 0x00: return "ETSI";
        case 0x04: return "Flyde";
        case 0x05: return "Prod-El";
        case 0x06: return "Trident";
        case 0x08: return "Hytera";
        case 0x0A: return "Kirisun";
        case 0x10: return "Motorola";
        case 0x20: return "Kenwood";
        case 0x58: return "Tait";
        case 0x68: return "Hytera";
        case 0x77: return "Vertex";
        default:   return "";
    }
}
// ── PI Header 암호 방식 (DMRA 값) ────────────────────────────────────────────
inline const char* dmr_alg_name(int a){
    switch(a){
        case 0x21: return "RC4";
        case 0x22: return "DES";
        case 0x24: return "AES128";
        case 0x25: return "AES256";
        default:   return "";
    }
}
// ── Data Header SAP / DPF ────────────────────────────────────────────────────
inline const char* dmr_sap_name(int s){
    switch(s){
        case 0:  return "UDT";
        case 2:  return "TCP Comp";
        case 3:  return "UDP Comp";
        case 4:  return "IP";
        case 5:  return "ARP";
        case 9:  return "Prop";
        case 10: return "Short Data";
        default: return "";
    }
}
inline const char* dmr_dpf_name(int d){
    switch(d){
        case 0:  return "UDT";
        case 1:  return "Response";
        case 2:  return "Unconfirmed";
        case 3:  return "Confirmed";
        case 13: return "SD Defined";
        case 14: return "SD Raw";
        case 15: return "Proprietary";
        default: return "";
    }
}
// Service Options → "EMG PRIV BCAST OVCM P2" (없으면 빈 문자열)
inline void dmr_svc_str(int so, char* o, size_t n){
    o[0]=0; if(so<0||n==0) return;
    size_t k=0;
    auto add=[&](const char* s){ int w=snprintf(o+k,n-k,"%s%s",k?" ":"",s); if(w>0) k+=(size_t)w; if(k>=n) k=n-1; };
    if(so&0x80) add("EMG");
    if(so&0x40) add("PRIV");
    if(so&0x08) add("BCAST");
    if(so&0x04) add("OVCM");
    if(so&0x03){ char p[4]; snprintf(p,sizeof(p),"P%d",so&0x03); add(p); }
}

// flco → call_type (group/individual)
inline int dmr_flco_calltype(int flco){
    if(flco==0x00) return 0;   // group voice
    if(flco==0x03) return 1;   // unit-to-unit
    return -1;
}
