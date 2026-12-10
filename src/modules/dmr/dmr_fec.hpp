#pragma once
// ── DMR FEC 원시함수 (ETSI TS 102 361-1 Annex B) — header-only, zero-dep ─────
// 클린룸: 패리티 방정식/생성다항식은 ETSI 규격 및 dsd(GPLv2)/dsdcc(GPLv3)/
// ok-dmrlib 에서 교차검증한 "수식·상수"만 반영. 소스 verbatim 복사 없음.
//
// 비트 표현: uint8_t 배열, 각 원소 0/1, 인덱스 0 = MSB(전송 선두).
// 디코드는 가능한 한 brute-force(전수 비트반전 → syndrome==0 / 최근접) 로 구현 —
// 손으로 옮긴 syndrome-위치 테이블의 오타 위험 제거. (코드워드 작아 비용 무시가능)
//
// ⚠ VALIDATE 표시: 생성다항식/행렬이 출처마다 달라 실신호로 적합성 확정 필요한 항목.
#include <array>
#include <cstdint>
#include <cstring>

namespace dmr {

// ── 비트 유틸 ───────────────────────────────────────────────────────────────
inline uint32_t bits_to_uint(const uint8_t* b, int n){      // MSB-first
    uint32_t v=0; for(int i=0;i<n;i++) v=(v<<1)|(b[i]&1); return v;
}

// ════════════════════════ Hamming 계열 (단일오류정정, d=3) ════════════════════
// 패리티 방정식(ETSI Annex B). 각 코드는 [데이터 | 패리티] 체계적 배치.
// 디코드: 패리티 재계산→불일치시 각 비트 1개 반전해 syndrome==0 찾기(brute).

// Hamming(13,9,3): 9 data + 4 parity
inline void h13_9_par(const uint8_t* d, uint8_t* p){
    p[0]=d[0]^d[1]^d[3]^d[5]^d[6];
    p[1]=d[0]^d[1]^d[2]^d[4]^d[6]^d[7];
    p[2]=d[0]^d[1]^d[2]^d[3]^d[5]^d[7]^d[8];
    p[3]=d[0]^d[2]^d[4]^d[5]^d[8];
}
// Hamming(15,11,3): 11 data + 4 parity
inline void h15_11_par(const uint8_t* d, uint8_t* p){
    p[0]=d[0]^d[1]^d[2]^d[3]^d[5]^d[7]^d[8];
    p[1]=d[1]^d[2]^d[3]^d[4]^d[6]^d[8]^d[9];
    p[2]=d[2]^d[3]^d[4]^d[5]^d[7]^d[9]^d[10];
    p[3]=d[0]^d[1]^d[2]^d[4]^d[6]^d[7]^d[10];   // ETSI(ok-dmrlib): d8 항 없음
}
// 범용 brute 단일오류정정: par(data)=parity 체계. n_total = n_data+n_par.
template<int NDATA,int NPAR>
inline bool hamming_decode(uint8_t* cw, void(*par)(const uint8_t*,uint8_t*)){
    const int N=NDATA+NPAR;
    uint8_t p[NPAR];
    auto syn0=[&](const uint8_t* w)->bool{
        uint8_t pp[NPAR]; par(w,pp);
        for(int i=0;i<NPAR;i++) if((w[NDATA+i]&1)!=pp[i]) return false;
        return true;
    };
    (void)p;
    if(syn0(cw)) return true;                 // 무오류
    for(int f=0; f<N; f++){                    // 1비트 반전 시도
        cw[f]^=1; if(syn0(cw)) return true; cw[f]^=1;
    }
    return false;                              // 정정실패(>1 오류)
}
inline bool h13_9_decode (uint8_t* cw){ return hamming_decode<9,4>(cw,h13_9_par); }
inline bool h15_11_decode(uint8_t* cw){ return hamming_decode<11,4>(cw,h15_11_par); }

// Hamming(16,11,4): 11 data + 5 parity (Embedded LC 행). 앞 4개는 (15,11) 과 같고 전체 패리티 1개 추가.
inline void h16_11_par(const uint8_t* d, uint8_t* p){
    h15_11_par(d,p);
    p[4]=d[0]^d[2]^d[5]^d[6]^d[8]^d[9]^d[10];
}
inline bool h16_11_decode(uint8_t* cw){ return hamming_decode<11,5>(cw,h16_11_par); }

// ════════════════════════ Embedded LC (BPTC 128,77) ═════════════════════════
// 음성 슈퍼프레임 B–E 의 EMB 사이 32비트 조각 4개(전송순) = 128비트.
// 열 방향 전송 → 8행×16열 행렬. 행0..6 Hamming(16,11), 행7 = 열 패리티.
// 정보 72비트(LC 9바이트) + 5비트 체크섬(9바이트 합 mod 31). 성공 시 lc[9] 채우고 true.
inline bool embedded_lc_decode(const uint8_t raw[128], uint8_t lc[9]){
    uint8_t M[8][16];
    for(int a=0;a<128;a++) M[a%8][a/8]=raw[a]&1;
    for(int r=0;r<7;r++) if(!h16_11_decode(M[r])) return false;
    for(int c=0;c<16;c++){ int x=0; for(int r=0;r<8;r++) x^=M[r][c]; if(x) return false; }
    uint8_t b[72]; int o=0;
    for(int c=0;c<11;c++) b[o++]=M[0][c];
    for(int c=0;c<11;c++) b[o++]=M[1][c];
    for(int r=2;r<7;r++) for(int c=0;c<10;c++) b[o++]=M[r][c];
    int crc=(M[2][10]<<4)|(M[3][10]<<3)|(M[4][10]<<2)|(M[5][10]<<1)|M[6][10];
    int sum=0; for(int i=0;i<9;i++){ lc[i]=(uint8_t)bits_to_uint(b+8*i,8); sum+=lc[i]; }
    return sum%31==crc;
}

// ════════════════════════ CRC / Checksum ════════════════════════════════════
// CRC-16/CCITT (poly 0x1021, init 0, non-reflected) + 타입 마스크 XOR. CSBK/Data hdr.
inline uint16_t crc16_ccitt(const uint8_t* bits, int nbits){
    uint16_t crc=0;
    for(int i=0;i<nbits;i++){
        uint16_t b=((crc>>15)&1) ^ (bits[i]&1);
        crc<<=1; if(b) crc^=0x1021;
    }
    return crc;
}
enum CrcMask : uint16_t { CRCM_CSBK=0xA5A5, CRCM_DATAHDR=0xCCCC, CRCM_MBC=0xAAAA, CRCM_PI=0x6969 };

// ════════════════════════ Golay(20,8,7) — Slot Type ═════════════════════════
// 8 info([CC:4][DataType:4] MSB-first) → 20비트 체계적 [data8|parity12]. 최근접 디코드.
// 생성행렬 G(8×20) ETSI TS 102 361-1 B.3.1 (ok-dmrlib Golay2087, dsdcc 교차검증).
inline uint32_t golay20_8_encode(uint8_t v){
    static const uint8_t GPAR[8][12]={      // G 의 패리티부 (열 8..19)
        {0,0,1,1,1,1,0,1,1,0,1,0},
        {1,1,0,1,1,0,0,1,1,0,0,1},
        {0,1,1,0,1,1,0,0,1,1,0,1},
        {0,0,1,1,0,1,1,0,0,1,1,1},
        {1,1,0,1,1,1,0,0,0,1,1,0},
        {1,0,1,0,1,0,0,1,0,1,1,1},
        {1,0,0,1,0,0,1,1,1,1,1,0},
        {1,0,0,0,1,1,1,0,1,0,1,1}};
    uint8_t d[8]; for(int r=0;r<8;r++) d[r]=(v>>(7-r))&1;
    uint32_t cw=0;
    for(int r=0;r<8;r++) cw=(cw<<1)|d[r];                       // data8 (MSB=CC msb)
    for(int j=0;j<12;j++){ int p=0; for(int r=0;r<8;r++) p^=d[r]&GPAR[r][j]; cw=(cw<<1)|p; }
    return cw;                                                  // 20비트, bit19=CC msb
}
// 최근접 디코드 → data8, 반환=비트오류수(>3 이면 신뢰불가)
inline int golay20_8_decode(uint32_t cw20, uint8_t& out){
    static const auto T=[]{ std::array<uint32_t,256> t{}; for(int i=0;i<256;i++) t[i]=golay20_8_encode((uint8_t)i); return t; }();
    int best=99; out=0;
    for(int d=0; d<256; d++){
        uint32_t c=T[d];
        int dist=__builtin_popcount((c^cw20)&0xFFFFF);
        if(dist<best){ best=dist; out=(uint8_t)d; }
    }
    return best;
}

// ════════════════════════ BPTC(196,96) ══════════════════════════════════════
// Data/CSBK/Voice-LC-hdr/Term 버스트 페이로드. on-air 196비트(SYNC/EMB 제외한
// INFO 양반 108+108 중 196) → 디인터리브 → 13행×15열 → 행 H(15,11)·열 H(13,9)
// → 96 info. ⚠ 디인터리브 방향은 round-trip 으로 확정.
//
// 입력 onair[196] = 버스트 INFO 비트(앞 98 + 뒤 98 결합). R(3) 무시.
inline bool bptc196_96(const uint8_t onair[196], uint8_t out96[96]){
    // 1) 디인터리브: deint[i] = onair[(i*181) mod 196]   (ETSI; 방향 round-trip 검증)
    uint8_t m[196];
    for(int i=0;i<196;i++) m[i]=onair[(i*181)%196];
    // 2) 13행×15열 행렬. 196 = 1(R 예약) + 195(13*15). m[0]=R, m[1..195]→매트릭스.
    uint8_t M[13][15];
    for(int r=0;r<13;r++) for(int c=0;c<15;c++) M[r][c]=m[1 + r*15 + c];
    // 3) 열 디코드 Hamming(13,9): 각 열 = 13비트(행0..12), data=행0..8 par=행9..12
    for(int c=0;c<15;c++){
        uint8_t col[13]; for(int r=0;r<13;r++) col[r]=M[r][c];
        h13_9_decode(col);            // col[0..8]=data, [9..12]=par
        for(int r=0;r<13;r++) M[r][c]=col[r];
    }
    // 4) 행 디코드 Hamming(15,11): 각 행 = 15비트, data=0..10 par=11..14
    for(int r=0;r<13;r++){
        uint8_t row[15]; for(int c=0;c<15;c++) row[c]=M[r][c];
        h15_11_decode(row);
        for(int c=0;c<15;c++) M[r][c]=row[c];
    }
    // 5) 96 info 추출: ETSI — 행0 열3..10(8비트) + 행1..8 열0..10(88비트) = 96
    int o=0;
    for(int c=3;c<=10;c++) out96[o++]=M[0][c];
    for(int r=1;r<=8;r++) for(int c=0;c<=10;c++) out96[o++]=M[r][c];
    return o==96;
}

// ════════════════════════ RS(12,9) GF(256)  ⚠VALIDATE ═══════════════════════
// Voice LC hdr/Term 의 96비트 BPTC 페이로드 = LC[0:72] ‖ RS_parity[72:96].
// GF(256) prim 0x11D. 3 패리티 바이트. 타입 마스크 XOR.
struct GF256 {
    uint8_t exp[512], logt[256];
    GF256(){
        int x=1; for(int i=0;i<255;i++){ exp[i]=(uint8_t)x; logt[x]=(uint8_t)i; x<<=1; if(x&0x100)x^=0x11D; }
        for(int i=255;i<512;i++) exp[i]=exp[i-255]; logt[0]=0;
    }
    uint8_t mul(uint8_t a,uint8_t b)const{ return (a&&b)?exp[logt[a]+logt[b]]:0; }
};
// Full LC 12바이트(LC 9 + RS 패리티 3) 검사 — g(x) 계수 {64,56,14,1} (MMDVMHost RS129 와 동일).
// mask: Voice LC Hdr 0x96, Term LC 0x99 (패리티 3바이트 각각에 XOR). 실신호로 검증됨.
inline bool rs12_9_ok(const uint8_t b[12], uint8_t mask){
    static const GF256 gf;
    static const uint8_t POLY[3]={64,56,14};
    uint8_t p[3]={0,0,0};
    for(int i=0;i<9;i++){
        uint8_t fb=b[i]^p[2];
        p[2]=p[1]^gf.mul(POLY[2],fb);
        p[1]=p[0]^gf.mul(POLY[1],fb);
        p[0]=gf.mul(POLY[0],fb);
    }
    return (uint8_t)(b[9]^mask)==p[2] && (uint8_t)(b[10]^mask)==p[1] && (uint8_t)(b[11]^mask)==p[0];
}

// ── CACH TACT → 타임슬롯 (중계기 하향 버스트 앞 12심볼). raw = 전송순 24비트.
//    디인터리브 후 TACT 7비트 Hamming(7,4) (H 행 = {1110100, 0111010, 1101001}, dmr_voice 와 동일).
//    반환: 1/2 = TS1/TS2, 0 = 판정 실패.
inline int cach_slot(const uint8_t* raw){
    static const int CI[24]={0,7,8,9,1,10,11,12,2,13,14,15,3,16,4,17,18,19,5,20,21,22,6,23};
    uint8_t c[24]; for(int i=0;i<24;i++) c[CI[i]]=raw[i]&1;
    static const uint8_t H[3][7]={{1,1,1,0,1,0,0},{0,1,1,1,0,1,0},{1,1,0,1,0,0,1}};
    int s=0; for(int r=0;r<3;r++){ int x=0; for(int i=0;i<7;i++) x^=c[i]&H[r][i]; s=(s<<1)|x; }
    if(s){ int k=-1; for(int i=0;i<7;i++) if(((H[0][i]<<2)|(H[1][i]<<1)|H[2][i])==s){ k=i; break; }
           if(k<0) return 0; c[k]^=1; }
    return c[1]+1;
}

} // namespace dmr
