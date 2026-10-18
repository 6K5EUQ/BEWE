# BEWE — Operator Guide

This document covers operator workflows, the complete keybinding reference,
and resolution of common operational issues. For installation and platform
provisioning, see [`INSTALL.md`](INSTALL.md).

---

## 1. First-Time Login

1. Launch the workstation client (`build/BEWE`). The GUI is JOIN-only;
   collection runs on headless HOST nodes (see [`CLI.md`](CLI.md)).
2. Provide operator ID and password.
3. Select operator tier (`Ctrl+1` / `Ctrl+2` / `Ctrl+3`). Tier governs the set
   of commands the operator is permitted to issue to a remote HOST (re-tune,
   change FFT size, change receiver, delete archive, etc.).
4. The 3D globe view loads. Live station markers populate as collection nodes
   announce themselves to Central.

Click a globe marker to **JOIN** that site — observe and operate it
(multiple operators may join the same site concurrently).

Each operation opens in a separate OS window. The globe remains available as
the master station selector.

---

## 2. Standard Operating Procedure

### 2.1 Site Selection

- The globe shows all active collection nodes as illuminated markers with
  station labels.
- Hover for live coordinates.
- Multiple operation windows may be open simultaneously and dragged to
  separate monitors.

### 2.2 Channel Deployment

In the operation window:

- Right-click on the waterfall to deploy a demodulator channel at that
  frequency.
- Up to 50 channels may run concurrently (AM / FM, or a raw filter for
  decode modules).
- Re-tune off a channel and it slides into a **Holding** list; the squelch
  timer is preserved. Return to the same frequency to reattach.
- Channels and re-tune commands originating from an authorized JOIN are
  applied at the HOST.

### 2.3 Mission Workflow

Press **`M`** to open the Mission archive modal.

- **Start** — A new mission is created with an auto-generated code
  (alphabetical month + day; for example `J15` = October 15).
- **Active operation** — All IQ captures, demodulated audio, and waterfall
  segments produced during the mission are tagged with the mission code and
  consolidated under
  `recordings/missions/<station>/<year>/<code>/{iq,audio,hist}/`.
- **End** — On mission end (manual `End` button, `Ctrl+C` on the host, or
  midnight KST rollover), remaining files are pushed to Central archive
  automatically.
- **Recovery** — Past missions are visible in the left tree of the Mission
  modal. The tree consolidates host-local missions, in-memory history, and
  the Central archive. Selecting a past mission populates the right pane with
  the full file inventory, available for download.

### 2.4 Recording and Export

| Action | Method |
|---|---|
| Rolling IQ (60-second buffer on the HOST) | Press `I` (or the top-bar IQ lamp) to start / stop |
| Region IQ export | `Ctrl+Right-drag` on waterfall to mark a time-frequency region; box displays live `BW / Duration`; press `R` to save |
| Time Machine | `Space` to freeze the waterfall and scroll back |
| File metadata | The **File Info** modal auto-populates frequency, bandwidth, modulation, recorder identity, and UTC up/down times for every recording |

### 2.5 Forensic Inspection (Signal Analyzer)

Press **`E`** to open the Signal Analyzer on the most recent recording, or
right-click any archived file → **Signal Analysis**.

Domain views (`1`–`9` keys to switch):

| Key | View | Use |
|---|---|---|
| `1` | Spectrogram | FFT-vs-time with region select |
| `2` | Amp | Envelope / burst structure |
| `3` | Freq | Instantaneous frequency; auto PRI/PRF/PD/Baud |
| `4` | Phase | Instantaneous phase; carrier sweep |
| `5` | I/Q | Raw baseband |
| `6` | Const | Constellation with carrier recovery |
| `7` | Audio | Demodulated playback |
| `8` | Power | M-th power spectrum (cyclostationary analysis) |
| `9` | Bits | Demodulated bit stream (BIN / HEX / 2D bitmap) |

### 2.6 Cross-Station Emitter Library

Press **`L`** to open the Signal Library overlay.

- On any recording, **Report** ships the `.info` metadata to Central.
- Central aggregates sightings by operator-entered fields (frequency within
  tolerance, modulation, protocol, explicit ID tokens such as `MMSI:...` or
  `callsign:...`).
- Sightings without identifying tags drop into a **Pending** queue for human
  confirm/reject — no silent merges.
- The overlay provides sortable lists, full-text filter, an editable detail
  pane, and a sightings timeline with per-row confirm / reject / split
  actions.

### 2.7 HISTORY Overlay (Long-Term Waterfall Archive)

Press **`H`** to open the HISTORY overlay.

- A continuous waterfall archive is recorded per site, segmented by hour (KST),
  from the HOST's FFT stream. Central is the authoritative store under
  `DataBase/missions/<station>/<year>/<code>/hist/`. The HOST keeps a local
  copy only until Central is proven to hold every row; a file whose Central
  link broke while recording is retained locally until `/hist check` uploads
  the missing part (see §4.4).
- Files are mission-coded and embed station name, lat/lon, and UTC range in
  the header.
- Frequency changes automatically rotate to a fresh segment so each file
  represents a single center frequency.
- `Ctrl+Right-drag` measures any region (`BW / Duration`).
- An opt-in live mode lets a JOIN operator observe the archive grow row-by-row
  on a remote site.
- Finalized files on Central may be losslessly compressed; viewers read both
  formats transparently (see [`CENTRAL_SETUP.md`](CENTRAL_SETUP.md) §5).

---

## 3. Key Bindings Reference

Overlays (`E`, `H`, `L`, `M`, `D`) are mutually exclusive — opening one closes
whichever is currently up.

| Key | Action |
|---|---|
| `Space` | Time Machine on / off (freeze waterfall, scroll back) |
| `Ctrl+Right-drag` | Mark region on waterfall; press `R` to save as IQ |
| `Scroll wheel` | Zoom frequency axis |
| `I` | Start / stop rolling IQ on the HOST |
| `P` | Pause / resume spectrum display (FFT freeze) |
| `E` | Toggle Signal Analyzer overlay |
| `H` | Toggle HISTORY (long-waterfall archive) |
| `L` | Toggle Signal Library overlay |
| `M` | Toggle Mission archive modal |
| `D` | Toggle DEMOD module panel (only when a decode module is installed) |
| `F` | Toggle DF panel |
| `S` | Toggle STATUS right panel |
| `B` | Toggle BAND overlay (or baud-mode lines when SA is open) |
| `RightShift` | Toggle chat panel |
| `1`–`9` | Switch domain inside the Signal Analyzer |
| `F11` | Fullscreen / windowed |
| `←` / `→` | Carrier sweep ±1 Hz (SA Phase / Freq) |
| `↑` / `↓` | Carrier sweep ±10 Hz (SA Phase / Freq) |
| `Ctrl+1` / `Ctrl+2` / `Ctrl+3` | Select operator tier at login |

---

## 4. Troubleshooting

### 4.1 Waterfall stutters when joining over WiFi

WiFi power saving aggressively suspends the radio between packets, dropping
spectrum frames.

```bash
sudo iwconfig <interface> power off

# Permanent
sudo tee /etc/NetworkManager/conf.d/wifi-powersave-off.conf <<'EOF'
[connection]
wifi.powersave = 2
EOF
sudo systemctl restart NetworkManager
```

### 4.2 Receiver not detected

Receivers attach to HOST nodes only. Install the udev rules and DVB blacklist
from [`INSTALL.md`](INSTALL.md) §3, then re-plug. For ADALM-Pluto,
`iio_info -s` confirms enumeration (`Bad URI: 'usb:'` with no device attached
is normal output).

### 4.3 GPU reports `llvmpipe` (software renderer)

The waterfall will render but at degraded performance.

```bash
# NVIDIA
sudo apt install nvidia-driver-535

# Intel / AMD
sudo apt install mesa-vulkan-drivers
```

### 4.4 Central connection drops periodically

The HOST automatically reconnects every 5 seconds on disconnect. During the
disconnected interval:

- All IQ, demodulated audio, and waterfall data continue recording to local
  disk without interruption.
- The currently active HIST file is flagged as "dirty". On finalize, a clean
  file (link healthy throughout) is deleted locally because Central already
  holds it; a dirty file is retained on the HOST.
- Recovery is manual: send `/hist check` (chat or HOST FIFO). The HOST compares
  its retained files with Central, uploads only the missing rows, and deletes
  each local copy once Central is proven to cover it. It never runs
  automatically, so recovery traffic does not compete with the live stream.

To diagnose persistent disconnects, inspect the HOST log for repeated
`Central auto-reconnect attempt N` lines. A growing attempt count indicates
the Central Server is unreachable.

### 4.5 HOST disk space exhausted

The HOST local archive (IQ and demodulated audio; HIST only while awaiting
`/hist check` — see §4.4) uses a 2-month rotating policy keyed to the mission code
(alphabetic month). On the first mission of month `C`, all month `A` mission
directories are purged from the local disk. The Central archive retains the
data permanently.

If the disk fills before the auto-purge cycle (for example, after extended
high-bandwidth collection), purge older missions manually:

```bash
rm -rf ~/BEWE/recordings/missions/<station>/<year>/A*
```

This affects only the local copy; the Central archive is unaffected.

### 4.6 Mission archive shows no past missions

If the left tree is empty after a fresh HOST or Central restart:

1. Confirm the operator's site selection matches the station whose missions
   are sought (the tree filters by current station).
2. Wait 30 seconds for the Central archive broadcast to populate the tree.
3. If the tree remains empty, manually press **Refresh** on the file-list
   tab. The tree consolidates host-local missions, in-memory history, and
   the Central archive.

---

## 5. Operator Tiers

Operator tiers govern the privileges an analyst can exert against a HOST.

| Tier | Privileges |
|---|---|
| 1 | Full command (re-tune, change FFT size, swap receiver, delete archive, end mission) |
| 2 | Operational command (re-tune, channel deployment, mission start/end, recording) |
| 3 | Observation only (view waterfall, listen to demodulated channels) |

Tier is selected at login (`Ctrl+1` / `Ctrl+2` / `Ctrl+3`) and is enforced at
the HOST. Unauthorized commands are silently dropped.
