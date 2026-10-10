# dsd-fme (vendored)

DMR 복조·AMBE+2 음성 디코드를 dsd-fme 원본 코드로 수행한다.

- 업스트림: https://github.com/lwvmobile/dsd-fme @ `4fe32db7f5affb0484aa0e4f8bbc50eabe3c8531`
- 라이선스: 업스트림 `COPYRIGHT` 참고 (GPL 계열 포함). BEWE 배포 전 라이선스 검토 필요.
- 제외: `dsd_ncurses_*.c`, `pulse_devices.c`, `pa_devs.c`, `rtl_sdr_fm.cpp` (터미널 UI·오디오장치·RTL 입력).
- `stub/`: libsndfile·PulseAudio·ncurses 헤더 대체, `src/bewe_stubs.c`: 그 함수 no-op.
- `bewe/bewe_dsd.h`, `src/bewe_dsd.c`: BEWE 경계 (입력 훅·음성 훅·DMR 전용 구동).

업스트림 대비 수정 (`BEWE` 주석):

- `src/dsd_symbol.c`: `audio_in_type == 99` → `bewe_dsd_read_sample()` 입력.
- `src/dsd_mbe.c`: slot1/slot2 AMBE 합성 직후 `bewe_dsd_voice()` 호출.
- `src/dsd_main.c`: 빌드 시 `main` → `dsd_fme_main` 리네임 (CMake), `cleanupAndExit` 끝에서 `bewe_dsd_exit()`.
