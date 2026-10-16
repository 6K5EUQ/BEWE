#pragma once
// ── DMR 통화 녹음 압축 (WAV 8kHz/16bit/모노 ↔ Opus 컨테이너 "BDO1") ───────────────
// DMR 원음은 AMBE 보코더 음성(약 2.4 kbps)이라 6 kbps Opus 로도 들리는 차이가 거의 없다.
// 컨테이너: "BDO1"[4] u32 nframes, 뒤에 프레임마다 (u8 len, Opus 패킷). 프레임은 20ms 고정이라
// 무음 구간(DTX)도 1바이트짜리 프레임으로 자리를 지켜 재생 길이가 원본과 같다.
#include <opus/opus.h>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

namespace dmr_mod {

constexpr int REC_SR = 8000, REC_FRAME = 160;   // 20 ms @ 8 kHz

// WAV 바이트 → BDO1. 반환 false = 형식 불일치/인코더 실패.
inline bool wav_to_bdo(const std::vector<uint8_t>& wav, std::string& out){
    if(wav.size() < 44 || memcmp(wav.data(),"RIFF",4) || memcmp(wav.data()+8,"WAVE",4)) return false;
    uint16_t fmt, ch, bits; uint32_t sr;
    memcpy(&fmt, wav.data()+20, 2); memcpy(&ch, wav.data()+22, 2);
    memcpy(&sr, wav.data()+24, 4);  memcpy(&bits, wav.data()+34, 2);
    if(fmt!=1 || ch!=1 || sr!=(uint32_t)REC_SR || bits!=16) return false;
    // data 청크는 44바이트 헤더 바로 뒤. 헤더 크기가 비어 있으면(닫히지 않은 파일) 파일 길이를 쓴다.
    uint32_t dsz; memcpy(&dsz, wav.data()+40, 4);
    size_t avail = wav.size()-44;
    size_t bytes = (dsz>0 && dsz<=avail) ? dsz : avail;
    size_t ns = bytes/2;
    int err = 0;
    OpusEncoder* enc = opus_encoder_create(REC_SR, 1, OPUS_APPLICATION_VOIP, &err);
    if(!enc || err!=OPUS_OK) return false;
    opus_encoder_ctl(enc, OPUS_SET_BITRATE(6000));
    opus_encoder_ctl(enc, OPUS_SET_VBR(1));
    opus_encoder_ctl(enc, OPUS_SET_COMPLEXITY(10));
    opus_encoder_ctl(enc, OPUS_SET_SIGNAL(OPUS_SIGNAL_VOICE));
    opus_encoder_ctl(enc, OPUS_SET_DTX(1));
    size_t nframes = (ns + REC_FRAME-1) / REC_FRAME;
    out.clear(); out.reserve(8 + nframes*16);
    out.append("BDO1", 4);
    uint32_t nf = (uint32_t)nframes; out.append((const char*)&nf, 4);
    const int16_t* pcm = reinterpret_cast<const int16_t*>(wav.data()+44);
    std::vector<int16_t> fr(REC_FRAME);
    unsigned char pk[400];
    for(size_t i=0; i<nframes; i++){
        size_t left = ns - i*REC_FRAME;
        size_t take = left < (size_t)REC_FRAME ? left : (size_t)REC_FRAME;
        memcpy(fr.data(), pcm + i*REC_FRAME, take*2);
        if(take < (size_t)REC_FRAME) memset(fr.data()+take, 0, ((size_t)REC_FRAME-take)*2);
        int n = opus_encode(enc, fr.data(), REC_FRAME, pk, sizeof(pk));
        if(n < 1 || n > 255){ opus_encoder_destroy(enc); return false; }
        out.push_back((char)(uint8_t)n); out.append((const char*)pk, (size_t)n);
    }
    opus_encoder_destroy(enc);
    return true;
}

// BDO1 → WAV 바이트 (재생용). 반환 false = 형식 오류.
inline bool bdo_to_wav(const uint8_t* d, size_t n, std::vector<uint8_t>& wav){
    if(n < 8 || memcmp(d,"BDO1",4)) return false;
    uint32_t nf; memcpy(&nf, d+4, 4);
    if(nf > 200000) return false;                      // 비정상 길이 방어 (약 66분)
    int err = 0;
    OpusDecoder* dec = opus_decoder_create(REC_SR, 1, &err);
    if(!dec || err!=OPUS_OK) return false;
    std::vector<int16_t> pcm; pcm.reserve((size_t)nf*REC_FRAME);
    size_t pos = 8; int16_t fr[REC_FRAME];
    for(uint32_t i=0; i<nf; i++){
        if(pos >= n){ break; }
        size_t len = d[pos++];
        if(pos+len > n) break;
        int r = opus_decode(dec, d+pos, (opus_int32)len, fr, REC_FRAME, 0);
        pos += len;
        if(r != REC_FRAME) memset(fr, 0, sizeof(fr));
        pcm.insert(pcm.end(), fr, fr+REC_FRAME);
    }
    opus_decoder_destroy(dec);
    uint32_t dbytes = (uint32_t)(pcm.size()*2);
    wav.assign(44 + dbytes, 0);
    auto w32=[&](size_t o,uint32_t v){ memcpy(wav.data()+o,&v,4); };
    auto w16=[&](size_t o,uint16_t v){ memcpy(wav.data()+o,&v,2); };
    memcpy(wav.data(),"RIFF",4); w32(4, 36+dbytes); memcpy(wav.data()+8,"WAVE",4);
    memcpy(wav.data()+12,"fmt ",4); w32(16,16); w16(20,1); w16(22,1);
    w32(24,REC_SR); w32(28,REC_SR*2); w16(32,2); w16(34,16);
    memcpy(wav.data()+36,"data",4); w32(40,dbytes);
    memcpy(wav.data()+44, pcm.data(), dbytes);
    return true;
}

} // namespace dmr_mod
