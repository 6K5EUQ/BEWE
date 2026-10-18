# BEAE/uav — ExpressLRS 2.4 GHz 신호 역산·해독

## 목표

2.4 GHz ExpressLRS 조종 링크를 **바인드 문구 모름 + 조종기 제어 불가** 상태에서
수동 관측만으로 분석한다. 광대역 IQ(61.44 MSPS, ~50 MHz 커버)를 오프라인 처리.

- **1단계**: FHSS 호핑 시퀀스 재구성 → LCG 시드 역산 → UID 확정 (에너지 검출 기반, LoRa 복조 불필요)
- **2단계**: SX1280 LoRa 심볼 복조 → SYNC 패킷에서 UID[4:5] 평문 추출 + 페이로드 디코드

## 근거 (ExpressLRS 소스에서 확정, `~/SHADE01/ExpressLRS`)

- ISM2G4: 2400.4~2479.4 MHz, **80채널, 1.000 MHz 간격**, sync 채널 = ch40 = 2440.4 MHz
- FHSS 시퀀스: LCG `seed=(214013·seed+2531011) mod 2^31`, 출력 `seed>>16`
- 시드 = `OtaGetUidSeed()` = `(UID[2]<<24)|(UID[3]<<16)|(UID[4]<<8)|(UID[5]^4)` — **UID 바이트 2~5만**
- sync 채널은 freq_count(80)당 정확히 1회, 블록 시작마다 등장 → 위상 앵커
- SYNC 패킷이 UID[4], UID[5]를 **평문 송출** (UID5는 model-id 마스크 0x3f로 XOR 가능)
- 암호화 없음. LoRa sync word 없음, 라디오 CRC off. UID가 사실상 유일한 열쇠
- 패킷 레이트별 LoRa 파라미터: SF5~8, BW 812.5 kHz, **LI(long-interleaved) 코딩레이트** — 표준 LoRa 디코더 불가
- CRC: 커스텀 14/16bit, init = `(UID[4]<<8|UID[5]) ^ (4<<8) ^ nonce`

## 디렉터리 구조 (기존 BEAE 관례 따름)

```
BEAE/uav/
  PLAN.md                  ← 이 문서
  README.md                ← 사용법·근본 한계·실측 상태 (단일 출처)
  requirements.txt
  end_to_end.py            ← 합성 전체 파이프라인 데모
  .venv/  data/            ← gitignore
  uav_elrs/
    fhss.py  uid.py  crc.py  packet.py      ← 소스 1:1 포팅
    detect.py  solve.py                     ← 1단계 (IQ → 호핑 → UID)
    lora.py  sync_packet.py                 ← 2단계 (LoRa 복조 → SYNC)
    ELRS_DECODE_PROGRESS.md                 ← 실측 진행 기록
  tests/
    test_fhss.py  test_uid.py  test_crc.py  test_lora.py  test_solve_sim.py
    xcheck.c  compare_xcheck.py             ← ExpressLRS C 와 바이트 대조
```

## 구현 상태

- **Phase A/B/C 합성 검증 완료** (2026-08-03): 소스 포팅 C 크로스체크 바이트 동일,
  solve 유일성 게이트 통과, 채널라이저·심볼 복조·SYNC→UID 왕복 통과. 테스트 25개.
- **실측** (2026-10-05): 탐지·UID 블라인드 복구·FHSS 락·전채널 복조 완료.
  telem payload 바이트 해독(CR_LI 전역 W 역산)만 남음.

근본 한계와 실측 세부는 `README.md` 에만 적는다 (중복 금지).

## 위험·불확실성 (명시)

- **LI 코딩레이트**: 공개 디코더 없음. 선형이라 known-plaintext GF(2) 역산으로
  풀리지만, DATA 버스트↔평문 정렬이 벽.
- **50/79 MHz 커버**: 30채널은 못 봄 (합성 실험상 UID 복원엔 지장 없음).
- **저장량**: 61.44 MSPS 복소 = ~246 MB/s. 오프라인 배치 전제.
- **BEWE 코어와 무관**: 독립 오프라인 도구다. C++ 모듈·IPC·모듈등록 없음.
  기존 BEAE(amc)처럼 BEWE 가 소켓으로 부르는 구조가 아니라 순수 CLI 분석기.
