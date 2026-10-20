#pragma once
// ── 위성 녹음 스펙트로그램 PNG (HOST 전용) ───────────────────────────────────
// 재절단 전에 1차 녹음 전체(캡처 폭 그대로)를 한 장으로 그린다: 가로 = 주파수
// (1024 bin, 왼쪽 낮은 쪽), 세로 = 시간 (1행 = 1초, 위가 시작). 그 1초의 FFT 를
// 전부 평균한 dB 에서 bin 별 시간축 10% 분위(채널 필터 모양)를 빼고, 파일 전체의
// 5% ~ 99.9% 분위(최소 6 dB 폭)를 색에 맞춘다.
#include <string>

namespace SatSpec {

// sigmf_data_path 를 읽어 png_path 에 쓴다. 실패하면 false (녹음 처리는 그대로 계속).
bool write_png(const std::string& sigmf_data_path, const std::string& png_path);

} // namespace SatSpec
