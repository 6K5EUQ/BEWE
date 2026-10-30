# BEWE — Installation and Deployment

This document covers system requirements, dependency installation, receiver
permissions, build procedures for the operator workstation and headless
collection node, and Central Server provisioning.

For operator-facing material (key bindings, daily workflows, troubleshooting),
see [`OPERATOR.md`](OPERATOR.md).

---

## 1. Supported Platforms

| Role | Tested Platform | Build Profile |
|---|---|---|
| Operator workstation (JOIN, GUI) | Ubuntu 24.04 LTS, x86_64 | Full GUI + analyzer; opens no SDR |
| Collection node (HOST) | Ubuntu 24.04 LTS, x86_64 | Headless CLI only (`-DCLI=ON`); the only build that drives an SDR |
| Central Server | Ubuntu 24.04 LTS, x86_64 | Server binary only |

GPU acceleration (OpenGL 3+) is required on the operator workstation for the
waterfall renderer. Software-rendered fallback (`llvmpipe`) is detected and
warned at startup.

---

## 2. Dependencies (Ubuntu 24.04)

### Operator workstation (JOIN GUI)

```bash
sudo apt install -y build-essential cmake pkg-config \
  libfftw3-dev libasound2-dev libmpg123-dev libpng-dev \
  libopus-dev libzstd-dev zlib1g-dev \
  libglew-dev libglfw3-dev libgl-dev libstb-dev
```

### Headless collection node (HOST CLI, no GPU)

```bash
sudo apt install -y build-essential cmake pkg-config \
  libfftw3-dev libasound2-dev libmpg123-dev libpng-dev \
  libopus-dev libzstd-dev zlib1g-dev \
  libbladerf-dev librtlsdr-dev libiio-dev libad9361-dev libvolk-dev
```

---

## 3. Receiver Permissions (HOST only)

On a clean Linux install, USB device nodes are root-owned. The receiver drivers
will fail to open the device with *insufficient permissions* until udev rules
are installed and the operator account is added to the `plugdev` group.

```bash
# BladeRF (2.0 micro PID 5250 and original PID 5246)
sudo tee /etc/udev/rules.d/88-bladerf.rules >/dev/null <<'EOF'
ATTR{idVendor}=="2cf0", ATTR{idProduct}=="5250", MODE="0660", GROUP="plugdev"
ATTR{idVendor}=="2cf0", ATTR{idProduct}=="5246", MODE="0660", GROUP="plugdev"
EOF

# ADALM-Pluto
sudo tee /etc/udev/rules.d/53-adalm-pluto.rules >/dev/null <<'EOF'
SUBSYSTEM=="usb", ATTR{idVendor}=="0456", ATTR{idProduct}=="b673", MODE="0660", GROUP="plugdev"
EOF

# RTL-SDR — also blacklist the kernel DVB driver that claims the dongle
sudo tee /etc/udev/rules.d/20-rtlsdr.rules >/dev/null <<'EOF'
SUBSYSTEM=="usb", ATTRS{idVendor}=="0bda", ATTRS{idProduct}=="2838", MODE="0660", GROUP="plugdev"
SUBSYSTEM=="usb", ATTRS{idVendor}=="0bda", ATTRS{idProduct}=="2832", MODE="0660", GROUP="plugdev"
EOF
echo "blacklist dvb_usb_rtl28xxu" | sudo tee /etc/modprobe.d/blacklist-rtlsdr.conf

# Apply
sudo udevadm control --reload-rules && sudo udevadm trigger
sudo usermod -aG plugdev $USER
```

Log out and back in (or reboot) for the group change to take effect, then
re-plug the receiver.

---

## 4. Build Procedure

### 4.1 Operator workstation (JOIN GUI)

```bash
git clone https://github.com/6K5EUQ/BEWE.git
cd BEWE && mkdir build && cd build
cmake -DCMAKE_BUILD_TYPE=Release ..
make -j$(nproc)
./BEWE
```

### 4.2 Headless collection node (HOST CLI)

```bash
git clone https://github.com/6K5EUQ/BEWE.git
cd BEWE
cmake -S . -B build-cli -DCLI=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build-cli -j$(nproc)
```

The CLI binary runs without a display server. At startup it reads four lines
on stdin: operator ID, password, tier, and site preset (`1`=DGS-1, `2`=DGS-2).
A temporary station (DGS-T) skips the preset line and takes its position from
the command line (longitude East-positive):

```bash
./BEWE --station-name=DGS-T --station-lat=35.1786 --station-lon=128.5553
```

In production these are supplied by the systemd unit, which also wires a
command FIFO to stdin:

```bash
sudo scripts/install-station-unit.sh <STATION> <TIER> <PRESET>     # e.g. DGS-2 1 2
sudo scripts/install-station-unit.sh DGS-T <TIER> <LAT> <LON>      # e.g. DGS-T 1 35.1786 128.5553
```

The unit (`bewe-station.service`) runs `~/BEWE/build-cli/BEWE`, reads commands
from `/run/bewe-<station>.cmd` and logs to `/var/log/bewe-<station>.log`.
Commands (`/status`, `/tle update`, `/ch add ...`) are listed in
[`CLI.md`](CLI.md); any other input is broadcast as chat to connected analyst
workstations.

---

## 5. Central Server

The Central Server is a separate executable that relays HOST↔JOIN traffic,
maintains the permanent archive, and hosts the cross-station emitter database.

```bash
cd central && mkdir -p build && cd build
cmake -DCMAKE_BUILD_TYPE=Release ..
make -j$(nproc)
./bewe_central
```

The server runs in the foreground and logs to stdout. For unattended operation
(systemd unit, HIST compression, fleet SSH strategy, and machine migration) see
the detailed runbook: [`CENTRAL_SETUP.md`](CENTRAL_SETUP.md).

### Storage layout

The Central Server creates the following on first run under `~/BEWE/DataBase/`:

| Directory | Purpose |
|---|---|
| `missions/<station>/<year>/<code>/{iq,audio,hist}/` | Per-mission archive (permanent) |
| `iq/`, `audio/`, `hist/` | Operator-uploaded shared library |
| `_emitters/`, `_sightings/` | Cross-station emitter database |
| `tle/` | Dated orbital-element snapshots (`leo_`/`all_YYYYMMDD.txt`) |
| `satframe/` | Shared satellite reference frames |
| `schedules.json` | Persisted recording schedule |
| `missions.json` | Mission metadata index |

Sizing guidance: storage requirement is dominated by continuous HIST capture.
A single collection node at 20 MS/s produces approximately 7–9 GB per 24 hours
of waterfall archive (post-quantization). Plan retention accordingly.

---

## 6. Verification

After installation, confirm the following:

1. The JOIN GUI (`build/BEWE`) starts without an `llvmpipe` warning.
   Software rendering will produce a usable but slow waterfall.
2. The HOST log shows the receiver at startup (`HW: BladeRF detected` /
   `HW: ADALM-Pluto detected` / `HW: RTL-SDR detected`).
3. The Central Server logs `[Central] listening on port 7700` and accepts the
   first HOST connection.
4. From an operator workstation, the 3D globe view populates with the live
   station marker(s).

---

## 7. Network Considerations

- **Single port**: The Central Server uses one TCP port (default 7700) for all
  HOST and JOIN traffic. No additional port forwarding is required.
- **Mesh VPN recommended**: For multi-site deployments across public networks,
  a mesh VPN (Tailscale, WireGuard) provides stable site-to-Central
  connectivity without static IP allocation.
- **Bandwidth**: A single station consumes approximately 145 KB/s of
  continuous traffic to Central after quantization (configurable). Operator
  workstation bandwidth scales with the number of stations under observation.

---

## 8. Build Options

| CMake option | Purpose |
|---|---|
| `-DCLI=ON` | Headless HOST build (no GPU, no GUI; the only build with SDR drivers) |
| `-DCMAKE_BUILD_TYPE=Release` | Optimized build (default for deployment) |
| `-DCMAKE_BUILD_TYPE=Debug` | Symbols and asserts for development |

