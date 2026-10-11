# dsd-fme (vendored, DMR 전용)

DMR 복조·AMBE+2 음성 디코드를 dsd-fme 원본 코드로 수행한다. BEWE 프로세스 안에서
채널마다 디코더 스레드 1개로 돈다 (`src/modules/dmr/dmr_dsd.cpp`).

- 업스트림: https://github.com/lwvmobile/dsd-fme @ `4fe32db7f5affb0484aa0e4f8bbc50eabe3c8531`
- 라이선스: 업스트림 `COPYRIGHT` 참고 (GPL 계열 포함). BEWE 배포 전 라이선스 검토 필요.
- 제외: `dsd_ncurses_*.c`, `pulse_devices.c`, `pa_devs.c`, `rtl_sdr_fm.cpp` (터미널 UI·오디오장치·RTL 입력),
  DMR 외 프로토콜 소스 `p25*` (`p25p1_heuristics.c` 제외), `nxdn*`, `dstar*`, `ysf`, `m17`, `edacs*`,
  `dpmr*`, `provoice`, `x2tdma*`.
- `stub/`: libsndfile·PulseAudio·ncurses 헤더 대체, `src/bewe_stubs.c`: 그 함수 no-op.
- `src/bewe_proto_stubs.c`: 제외한 프로토콜의 진입점 no-op (DMR 디코드 중엔 호출되지 않음).
- `bewe/bewe_dsd.h`, `src/bewe_dsd.c`: BEWE 경계 (입력 훅·음성 훅·DMR 전용 구동).
- `bewe/bewe_dsd_quiet.h`: C 소스에 강제 include. 콘솔 출력 제거, `exit()` → `bewe_dsd_run` 복귀(longjmp),
  `localtime()` → 스레드별 버퍼.

업스트림 대비 수정 (`BEWE` 주석·`BEWE_TLS`):

- `src/dsd_symbol.c`: `audio_in_type == 99` → `bewe_dsd_read_sample()` 입력.
- `src/dsd_mbe.c`: slot1/slot2 AMBE 합성 직후 `bewe_dsd_voice()` 호출.
- `src/dsd_main.c`: 빌드 시 `main` → `dsd_fme_main` 리네임 (CMake).
- 실행 중 바뀌는 전역·정적 변수에 `BEWE_TLS` (스레드별) — 디코더 여러 개가 상태를 공유하지 않는다.
  `dsd_opts`/`dsd_state` 는 `bewe_dsd_run` 호출마다 힙에 잡고 끝나면 해제한다.
- `libs/mbelib`: `mbe_rand` 를 스레드별 생성기로 (glibc `rand()` 와 같은 수열), `ecc.c` 정적 지역변수 제거.
