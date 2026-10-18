# KrakenSDR DF (방향탐지) 기지 구축

BEWE 의 DF 기능은 KrakenSDR 5채널 코히런트 수신기를 쓴다. BEWE 자체는 SDR 을
직접 열지 않고, **heimdall DAQ 체인이 TCP `:5000` 으로 내주는 IQ 스트림의
소비자**다 (`src/kraken_io.cpp`). 따라서 KrakenSDR 을 연결한 기지라면 heimdall 을
따로 설치해야 한다.

이 문서는 Pi5 / Ubuntu 24.04 aarch64 기지에서의 실측 기록이자, 다른 기지로 옮길
때의 절차다.

```
KrakenSDR (RTL2838 x5)
   └─ heimdall DAQ chain  (rtl_daq -> rebuffer -> decimate -> delay_sync)
        ├─ iq_server.out    :5000  IQ 스트림     ─┐
        └─ hw_controller.py :5001  제어(주파수/게인)│
                                                  ▼
                                   BEWE  --sdr kraken
                                     ch0        -> 스펙트럼/워터폴/복조
                                     ch0..ch4   -> DF 엔진
```

**BEWE 는 부팅 시 DAQ 를 띄우지 않는다.** 이미 떠 있는 `:5000` 에 붙기만 한다
(DAQ 유닛 정지·기동은 `/rx stop`·`/rx start`·`/chassis 1 reset` 이 한다 — §4).
그리고 `--sdr kraken` 은 **자동 감지 대상이 아니다** — 명시 지정해야 한다.

---

## 0. 전제 — 전원 (여기서 제일 크게 데였다)

**KrakenSDR 은 반드시 독립 전원을 받아야 한다.** 공식 문서:

> "DC power from a 5V 2.4A capable USB-C power supply" — 통상 소비 5V 2.2A (11W)
>
> "Please note that this data port is not connected to power, so you cannot power
> the device from the data cable."

| 포트 | 방향 | 연결 대상 |
|---|---|---|
| Kraken **USB-C 전원** | 입력 | **독립 5V 2.4A+ 어댑터** (호스트 USB 포트 금지) |
| Kraken **USB-C 데이터** | 데이터 전용, 전원 안 흐름 | 호스트 USB-A |

**bias-tee(노이즈 소스)를 쓰면 2.2A 위에 전류가 더 붙는다.** DF 는 위상
캘리브레이션에 노이즈 소스를 쓰므로 항상 해당된다 — **3A 급 이상**으로 잡아라.

### 전원이 부족할 때의 증상 (실측)

노이즈 소스를 켜는 그 순간 USB 가 통째로 무너진다:

```
Noise source turned on              <- rtl_daq.c rtlsdr_set_bias_tee_gpio(dev,0,1)
cb transfer status: 1, canceling... <- 5채널 전부
rtlsdr_demod_write_reg failed with -1
rtlsdr_demod_read_reg  failed with -4
... (로그가 분당 수 GB 로 폭주, rtl_daq CPU 190%+)
```

**평상시 스트리밍은 멀쩡한데 노이즈 소스에서만 죽는 게 특징이다.** USB 대역·
`usbfs_memory_mb`·librtlsdr 심볼 충돌·rebuffer 역압·동글 불량은 모두 실측으로
기각됐다. 결정적 실험은 **hw_controller 를 뺀 체인**이다:

| 실험 | 전원 부족 시 |
|---|---|
| 동글 1개 / 5개 동시 2.4 Msps, `rtl_daq.out` 단독 | 정상 (손실 0) |
| rtl_daq + rebuffer + decimate + delay_sync (**hw_controller 제외**) | 정상 |
| 풀 체인 | **붕괴** |
| 풀 체인 + `en_noise_source_ctr = 0` | 정상 (단 캘리브 불가) |

`en_noise_source_ctr=0` 은 `Correlation peak dynamic range is insufficient`
(실측 15~17 dB, 최소 20 dB) 를 낸다 — **진단 수단으로만 써라.**

시도마다 오류가 달라지거나(`-4`→`-6`→`-1`) `dmesg -T | grep over-current` 가
늘면 전원 문제다. 재시작으로는 안 고쳐진다.

---

## 1. 설치 (기지 1대 기준)

전제: Ubuntu/Raspbian 64bit, `~/BEWE` 클론 및 `build-cli` 빌드 완료.
소요 시간 Pi5 기준 약 30~40분 (conda env 생성이 대부분).

### 1-1. 빌드 의존성

```bash
sudo apt update
sudo apt install -y build-essential git cmake libusb-1.0-0-dev lsof libzmq3-dev
```

### 1-2. krakenrf 커스텀 librtlsdr (**재부팅 필요**)

배포판 `librtlsdr` 로는 안 된다.

```bash
cd ~
git clone https://github.com/krakenrf/librtlsdr
cd librtlsdr
sudo cp rtl-sdr.rules /etc/udev/rules.d/rtl-sdr.rules
mkdir -p build && cd build
cmake ../ -DINSTALL_UDEV_RULES=ON
make -j$(nproc)
sudo ln -sf ~/librtlsdr/build/src/rtl_test /usr/local/bin/kraken_test

echo 'blacklist dvb_usb_rtl28xxu' | sudo tee /etc/modprobe.d/blacklist-dvb_usb_rtl28xxu.conf
sudo reboot
```

재부팅 후 `lsmod | grep dvb_usb_rtl28xxu` 가 비어야 한다.

### 1-3. Ne10 (ARM64 전용)

x86_64 기지라면 이 단계 대신 KFR 을 깐다 (heimdall README 참조).

```bash
cd ~
git clone https://github.com/krakenrf/Ne10
cd Ne10 && mkdir -p build && cd build
cmake -DNE10_LINUX_TARGET_ARCH=aarch64 -DGNULINUX_PLATFORM=ON \
      -DCMAKE_C_FLAGS="-mcpu=native -Ofast -funsafe-math-optimizations" ..
make -j$(nproc)
```

### 1-4. miniforge + conda env `kraken`

heimdall 의 python 단(`delay_sync.py`, `hw_controller.py`)은 numba 를 쓴다.
ARM 에서 pip numba 가 제대로 안 붙어 conda 가 공식 권장이다.

```bash
cd ~
wget -O /tmp/miniforge.sh \
  https://github.com/conda-forge/miniforge/releases/latest/download/Miniforge3-Linux-aarch64.sh
bash /tmp/miniforge.sh -b -p ~/miniforge3     # x86_64 면 파일명만 바꾼다
~/miniforge3/bin/conda config --set auto_activate_base false

export PATH="$HOME/miniforge3/bin:$PATH"
conda create -n kraken python=3.9.7 -y
conda install -n kraken -y scipy==1.9.3 numba==0.56.4 configparser pyzmq scikit-rf
```

버전을 그대로 고정할 것 — heimdall 이 그 조합에서 검증돼 있다.

### 1-5. heimdall 빌드

```bash
mkdir -p ~/krakensdr_doa && cd ~/krakensdr_doa
git clone https://github.com/krakenrf/heimdall_daq_fw.git

CORE=~/krakensdr_doa/heimdall_daq_fw/Firmware/_daq_core
cd "$CORE"
cp ~/librtlsdr/build/src/librtlsdr.a .
cp ~/librtlsdr/include/rtl-sdr.h .
cp ~/librtlsdr/include/rtl-sdr_export.h .
cp ~/Ne10/build/modules/libNE10.a .            # ARM 만

export PATH="$HOME/miniforge3/envs/kraken/bin:$PATH"
make
ls *.out    # rtl_daq / rebuffer / decimate / iq_server 4개
```

`Makefile` 의 `PIGPIO=` 줄은 주석 상태로 둔다.

**`krakensdr_doa` 웹 UI / DoA DSP 는 설치하지 않는다.** DF 데이터 경로에 없고,
`app.py` 가 `:5001` 을 무조건 열어 BEWE 와 정면 충돌한다.

### 1-6. BEWE DF 스크립트 배치

`bewe_df_start.sh` / `bewe_df_stop.sh` / `bewe_df_run.sh` / `bewe_df/` 는 repo 에
없고, 이미 구축된 Kraken 기지의 `~/krakensdr_doa/` 에 있다. 거기서 복사한다:

```bash
ssh <기존 Kraken 기지> \
  'cd ~/krakensdr_doa && tar czf - bewe_df bewe_df_start.sh bewe_df_stop.sh bewe_df_run.sh' \
  | ssh <새 기지> 'mkdir -p ~/krakensdr_doa && tar xzf - -C ~/krakensdr_doa'
ssh <새 기지> 'chmod +x ~/krakensdr_doa/bewe_df_*.sh'
```

스크립트는 기지 독립적이다 (`KROOT` 는 `BASH_SOURCE` 파생, conda 는 설치경로
탐색, `usbfs_memory_mb` 가드, 상주 래퍼 `bewe_df_run.sh` — §2). 손댈 것 없다.
`KROOT` 가 하드코딩된 구버전 사본이면 새 사본으로 덮을 것.

`bewe_df/daq_chain_config.ini` 는 stock 대비 2줄만 다르고 전 기지 동일하다:

| 항목 | stock | BEWE |
|---|---|---|
| `cpi_size` | 1048576 | **262144** |
| `out_data_iface_type` | shmem | **eth** |

`ctr_channel_serial_no = 1000` 은 노이즈 소스가 물린 동글의 SN 이다.
**함부로 바꾸지 마라** — 다른 SN 을 넣으면 USB 는 안정되지만 노이즈 소스가 실제로
안 켜져 캘리브레이션이 미달한다. 개체가 다르면 그때 실측한다.

### 1-7. systemd 유닛

**DAQ 유닛 이름은 고정 규칙이다** — BEWE 가 station 이름에서 하이픈·언더바를 빼고
소문자로 만든 `bewe-<station>-daq` 를 찾는다 (`cli_host.cpp` `kraken_daq_unit`).
예: `DGS-N` → `bewe-dgsn-daq.service`. 이름이 다르면 `/rx stop`·`/chassis 1 reset`
이 DAQ 를 못 찾는다. 검증본: `assets/systemd/bewe-dgsx-daq.service`,
`assets/systemd/bewe-dgsx.service` (계정·station·위치번호는 바꿔 쓴다).

**(a) DAQ 유닛** — `/etc/systemd/system/bewe-<station>-daq.service`

```ini
[Unit]
Description=KrakenSDR heimdall DAQ chain (BEWE DF)
After=systemd-udev-settle.service
Wants=systemd-udev-settle.service
Before=shutdown.target
Conflicts=shutdown.target

[Service]
Type=simple
User=<account>
WorkingDirectory=/home/<account>/krakensdr_doa
ExecStart=/home/<account>/krakensdr_doa/bewe_df_run.sh
ExecStop=/home/<account>/krakensdr_doa/bewe_df_stop.sh
KillMode=mixed
Restart=on-failure
RestartSec=15
TimeoutStartSec=300
TimeoutStopSec=120
StandardOutput=append:/var/log/bewe-<station>-daq.log
StandardError=append:/var/log/bewe-<station>-daq.log

[Install]
WantedBy=multi-user.target
```

**(b) BEWE 유닛 수정** (`bewe-station.service`) — 두 곳:

```ini
# [Unit] 에 추가 — DAQ 가 :5000 을 연 뒤에 뜨되, DAQ 를 내려도 BEWE 는 살아 있게
After=bewe-<station>-daq.service
Wants=bewe-<station>-daq.service
```

**`Requires=` 를 쓰지 마라.** 그러면 DAQ 를 내리는 순간 BEWE 까지 내려가
`/rx stop` 으로 기지(NetServer·Central 룸·채널필터·미션)를 유지한 채 SDR 만
교체하는 것이 불가능해진다.

```ini
# ExecStart 에 --sdr kraken 추가 (자동감지 대상이 아니다)
ExecStart=/bin/bash -c 'exec ./BEWE --sdr kraken < <(printf "<ID>\n1\n1\n<PRESET>\n"; while :; do cat /run/bewe-<station>.cmd; done)'
```

BEWE 가 DAQ 유닛을 직접 정지·기동하므로 그 계정에 **NOPASSWD sudo** 가 필요하다
(`sudo -n systemctl stop|start|restart bewe-<station>-daq`). 없으면 로그에
`DAQ ... FAILED (rc=..) - need NOPASSWD sudo` 가 찍힌다.

```bash
sudo systemctl daemon-reload
sudo systemctl enable --now bewe-<station>-daq.service
sudo systemctl restart bewe-station.service
```

### 1-8. 검증

```bash
systemctl is-active bewe-<station>-daq bewe-station     # 둘 다 active
ps -eo pcpu,args --sort=-pcpu | grep _daq_core | grep -v grep
#   rtl_daq / rebuffer / decimate / delay_sync / hw_controller  5개가 CPU 를 먹어야 한다
ls /dev/shm/     # decimator_in_A/B, decimator_out_A/B, delay_sync_iq_A/B, delay_sync_hwc_A/B  8개
grep -c "cb transfer" ~/krakensdr_doa/heimdall_daq_fw/Firmware/_logs/rtl_daq.log   # 0 이어야 한다
grep -a "Kraken\|SDR=" /var/log/bewe-<station>.log | tail -3
#   [Kraken] kraken5  5 ch  ... (adopted from DAQ)
#   SDR=OK ... Drops=0
```

`SDR STALL: total_ffts frozen` 이 반복되면 BEWE 는 `:5000` 에 붙었지만 프레임이
안 오는 것이다 — DAQ 체인 쪽을 본다.

---

## 2. 겪은 문제와 원인 (재발 시 바로 참조)

### 2-1. `log_level = 5` 라 heimdall 로그가 아무것도 안 보인다

`_daq_core/log.h`: `{TRACE=0, DEBUG=1, INFO=2, WARN=3, ERROR=4, FATAL=5}`.
운용 기본값 5 는 **FATAL 만** 찍는다. 진단할 땐 `bewe_df/daq_chain_config.ini` 를
백업하고 `log_level = 2` 로 바꿔 쓰고, **끝나면 반드시 5 로 되돌린다** (2 로 두면
`delay_sync.log` 가 numba DEBUG 로 폭주한다).

### 2-2. `usbfs_memory_mb = 0` — 커널 6.8 에서는 무제한이 아니다

`daq_start_sm.sh` 는 0 을 써 넣는다. 옛 커널에선 0 = 무제한이지만 **6.8(raspi)
에서는 0 MB 제한**이다. `start_sm` 이 쓰는 시점이 rtl_daq 기동보다 앞이라,
`bewe_df_start.sh` 는 기동이 끝날 때까지 값을 되돌리는 백그라운드 루프를 돈다.

### 2-3. systemd 로 띄우면 `delay_sync` / `hw_controller` 가 죽는다

`daq_start_sm.sh` 는 체인 5개를 백그라운드로 띄우고 곧바로 반환한다.
`Type=oneshot` 으로 감싸면 반환 순간 systemd 가 cgroup 을 정리해 python 2개가
죽는다 (`delay_sync.log` 의 `Shared memory not exist` 반복, BEWE 쪽 `SDR STALL ...
forcing recovery` 무한 반복). `KillMode=process` 로도 안 잡힌다. 해결책이 **상주
래퍼** `bewe_df_run.sh` (`Type=simple` + `KillMode=mixed`).

### 2-4. `conda: command not found`

systemd·비대화식 SSH 에는 conda 가 PATH 에 없다. `bewe_df_start.sh` 는 설치
경로를 직접 탐색한다 (`miniforge3` / `miniconda3` / `anaconda3` / `/opt/miniforge3`).

### 2-5. 종료 후 잔여 shmem / 프로세스

```bash
sudo systemctl stop bewe-station bewe-<station>-daq
cd ~/krakensdr_doa && ./bewe_df_stop.sh
sudo pkill -f "_daq_core/"
sudo rm -f /dev/shm/decimator_* /dev/shm/delay_sync_*
```

`pkill -f "_daq_core/"` 는 BEWE 와 패턴이 겹치지 않아 안전하다. **BEWE
프로세스에는 절대 `pkill -f` 를 쓰지 마라** (자기 쉘을 죽이고 대상은 못 잡는다).

### 2-6. `daq_start_sm.sh` 의 포트 게이트가 영구 행

`lsof -i:5000` 은 클라이언트 소켓도 매칭한다. BEWE 가 접속만 하고 있어도 "포트
사용 중"으로 보고 게이트 루프가 `daq_stop.sh` 만 무한 반복한다.
`bewe_df_start.sh` 가 사전 `bewe_df_stop.sh` + `lsof` 검사로 막는다 — **DAQ 를
다시 띄우기 전에 BEWE 의 소켓이 먼저 닫혀야 하는 이유**다. `/rx stop` →
`/rx start`, `/chassis 1 reset` 은 이 순서를 지킨다.

### 2-7. BEWE 만 재시작하면 :5000 에 못 붙는다

**`iq_server` 는 한 번에 클라이언트를 하나만 받는다** (`src/df/heimdall_client.hpp`).
BEWE 를 내리면 구 소켓이 `CLOSE_WAIT` 로 남는 경우가 있어 새 BEWE 의 접속이
`SYN_SENT` 에서 영영 대기한다:

```
[Kraken] no DAQ on 127.0.0.1:5000 (connect 127.0.0.1:5000: Operation now in progress)
```

```bash
sudo lsof -nP -i:5000
#   iq_server ... 127.0.0.1:5000->127.0.0.1:44608 (CLOSE_WAIT)   <- 구 세션 잔재
#   BEWE      ... 127.0.0.1:56508->127.0.0.1:5000 (SYN_SENT)     <- 새 BEWE 가 못 붙는다
```

유닛이 `Wants=` 라 DAQ 재시작이 BEWE 를 같이 재시작하지 **않는다**. 이 상태면
`/chassis 1 reset` 으로 DAQ 를 재시작한다 — iq_server 가 새로 뜨며 소켓이 정리되고
BEWE 가 자동 재접속한다. 정상 복귀는 `ESTABLISHED` 두 줄이다.

---

## 3. 기지별로 반드시 바꿔야 하는 것

| 항목 | 위치 |
|---|---|
| 계정명 / `WorkingDirectory` | DAQ 유닛 |
| 유닛 이름 `bewe-<station>-daq` (§1-7 규칙) | 파일명 + BEWE 유닛의 `After=`/`Wants=` |
| 로그 경로 `/var/log/bewe-<station>-daq.log` | DAQ 유닛 |
| `--sdr kraken` | BEWE 유닛 `ExecStart` |
| NOPASSWD sudo (DAQ 유닛 systemctl) | sudoers |
| Ne10(ARM) vs KFR(x86_64), miniforge 아키텍처 | §1-3, §1-4 |

바꾸지 말 것: `daq_chain_config.ini`, `ctr_channel_serial_no = 1000`, conda 패키지
버전.

---

## 4. 운용 명령 요약

| 상황 | 명령 (FIFO `/run/bewe-<station>.cmd`) |
|---|---|
| SDR 물리 교체 (v15.9.1+) | `/rx stop` → 교체 → `/rx start`. stop 이 DAQ 유닛까지 내리고 start 가 다시 올린다 (캘리브 ~40초). 기지는 유지 |
| DAQ 는 살아 있는데 IQ 가 안 옴, 또는 §2-7 | `/chassis 1 reset` — DAQ 재시작, BEWE 자동 재접속 |
| 동글이 아예 안 보임 (`lsusb \| grep -c 2838` = 0) | 소프트 조치 무의미. 케이블·허브 전원 물리 확인 |

`rtl_daq.log` 의 `FATAL ... Resource temporarily unavailable` 를 "다른 프로세스
점유"로 읽지 마라 — `pgrep rtl_daq` 0건이고 `lsusb` 에도 없으면 **부재**다.
강한 RF(무전기 등)로 USB 허브가 리셋되면 `dmesg -T | grep "usb .*disconnect"` 에
흔적이 남고 DAQ 가 옛 핸들을 붙든 채 `Failed to submit transfer` 를 반복한다 —
`/chassis 1 reset` 으로 복구한다.

```bash
# 상태
systemctl is-active bewe-<station>-daq bewe-station
tail -20 /var/log/bewe-<station>-daq.log
grep -a "Kraken\|SDR=" /var/log/bewe-<station>.log | tail -5
sudo lsof -nP -i:5000          # ESTABLISHED 두 줄이 정상
```

### 새 버전 배포

```bash
cd ~/BEWE && git pull --ff-only && cmake --build build-cli -j$(nproc)
./build-cli/BEWE --df-selftest            # DF DSP 회귀
sudo systemctl restart bewe-station
# :5000 에 못 붙으면 (§2-7) FIFO 로 /chassis 1 reset
```

와이어 포맷이 바뀐 배포는 **Central 을 먼저** 올린다.
