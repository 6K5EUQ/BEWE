#pragma once
// ── DMR AMBE 디인터리브 스케줄 테이블 ───────────────────────────────────────
// DMR 음성프레임(72b)→mbelib ambe_fr[4][24] 디인터리브용 rW/rX/rY/rZ 테이블.
// 디인터리브/디코드는 dmr_voice.hpp 가 이 테이블로 직접 수행(mbelib 링크는 거기서).
// 출처: DSD(szechyjs/dsd)·dsd-fme dmr_const.h, byte-identical 검증.
#include <cstdint>

namespace dmr {

// DMR AMBE 디인터리브 스케줄 (DSD/dsd-fme dmr_const.h, byte-identical 검증)
static const int AMBE_rW[36] = {0,1,0,1,0,1,0,1,0,1,0,1,0,1,0,1,0,1,0,1,0,1,0,2,0,2,0,2,0,2,0,2,0,2,0,2};
static const int AMBE_rX[36] = {23,10,22,9,21,8,20,7,19,6,18,5,17,4,16,3,15,2,14,1,13,0,12,10,11,9,10,8,9,7,8,6,7,5,6,4};
static const int AMBE_rY[36] = {0,2,0,2,0,2,0,2,0,3,0,3,1,3,1,3,1,3,1,3,1,3,1,3,1,3,1,3,1,3,1,3,1,3,1,3};
static const int AMBE_rZ[36] = {5,3,4,2,3,1,2,0,1,13,0,12,22,11,21,10,20,9,19,8,18,7,17,6,16,5,15,4,14,3,13,2,12,1,11,0};

} // namespace dmr
