# Central Server — Provisioning & Migration Runbook

> **Purpose.** Reproducible, copy-paste runbook to stand up (or migrate) the
> BEWE Central Server so it behaves **exactly** like the current node. Written
> to be read and executed by an operator *or an AI agent* with shell access.
> For the higher-level overview see [`INSTALL.md`](INSTALL.md) §5; ports and
> networking are in [`INSTALL.md`](INSTALL.md) §7.
>
> **Context: this is a single-operator development deployment.** One person runs
> the whole fleet over a private Tailscale mesh, so this manual uses the *real*
> hosts and IPs below. When a machine is rebuilt its account name may change;
> always prefer `~`/`$HOME` and the Tailscale IP over hardcoded absolute paths.
>
> **Current Central:** host `CENTRAL`, user `central`, Tailscale
> `100.87.138.109`, Ubuntu 24.04 LTS x86_64 (headless laptop, Wi-Fi only).
> Host-agnostic — aarch64 works identically.

## Fleet map & SSH

| Node | Role | Tailscale IP | SSH (`user@ip`) | Build dir | Binary |
|---|---|---|---|---|---|
| **Central** | relay + archive (systemd, always on) | `100.87.138.109` | `central@100.87.138.109` (systemd: `root@`) | `~/BEWE/central/build` | `bewe_central` |
| **DGS-1** | HOST | `100.99.120.110` | `ku@100.99.120.110` | `~/BEWE/build-cli` | `BEWE` |
| **DGS-2** | HOST | `100.126.69.82` | `dsa@100.126.69.82` | `~/BEWE/build-cli` | `BEWE` |

SSH rules:

- **Identity by Tailscale IP, never hostname** (`tailscale ip -4`). If a target's
  IP equals your own machine's, run locally — never self-SSH (it fails).
- **Key auth, no password, port 22.** Quick check:
  `timeout 8 ssh -o BatchMode=yes -o ConnectTimeout=5 -o StrictHostKeyChecking=accept-new <user@ip> 'echo ok'`.
  On `Permission denied (publickey)` register the key once:
  `ssh-copy-id -i ~/.ssh/id_ed25519.pub <user@ip>`.
- **Central systemd/reboot:** `root@100.87.138.109` works without a password
  (Tailscale SSH), so no sudo secret is needed. Builds run as `central@`.
- **All git remotes are SSH** (`git@github.com:6K5EUQ/BEWE.git`) with each
  machine's key added as a repo Deploy Key, so `git pull` runs non-interactively.

Every HOST and JOIN connects **to Central over Tailscale**; moving Central (§7)
means re-pointing that address on each client.

Central has **two** stateful trees, and nothing else: `~/BEWE/DataBase/`
(mission archive, emitter DB, TLE snapshots) and `~/BEWE/modules/`
(decode-module archives: `<id>_YYYYMMDD.dat` plus `archive/<station>.jsonl`).
HOST nodes do **not** re-send module data (`.pushed` markers make
`module_registry.cpp` skip it), so omitting `modules/` in a migration loses
that history permanently.

---

## 1. Prerequisites (packages)

Central has no SDR, no audio, no GUI:

```bash
sudo apt update
sudo apt install -y build-essential cmake pkg-config git libzstd-dev zlib1g-dev
```

`libzstd-dev` is **required** (CHANNEL_SYNC wire compression and HIST on-disk
compression; the build fails at `pkg_check_modules(ZSTD REQUIRED ...)` without
it). `zlib1g-dev` satisfies `find_package(ZLIB REQUIRED)`. Opus, SDR, FFTW,
ALSA and OpenGL packages are not needed.

---

## 2. Get the source

```bash
cd ~
git clone git@github.com:6K5EUQ/BEWE.git      # or: cd ~/BEWE && git pull --ff-only
cd ~/BEWE && git checkout main
```

Unattended `git pull` needs an SSH remote (HTTPS fails with
`could not read Username`):

```bash
ssh-keygen -t ed25519 -N "" -f ~/.ssh/id_ed25519    # if none
cat ~/.ssh/id_ed25519.pub                            # add as a read-only Deploy Key
git -C ~/BEWE remote set-url origin git@github.com:6K5EUQ/BEWE.git
git -C ~/BEWE ls-remote >/dev/null && echo "pull OK"
```

---

## 3. Build

```bash
cd ~/BEWE/central && mkdir -p build && cd build
cmake -DCMAKE_BUILD_TYPE=Release ..
make -j"$(nproc)"
# artifact: ~/BEWE/central/build/bewe_central  (not BEWE — that is the HOST/JOIN client)
```

> **Stale-cache trap.** If cmake errors with a path referencing an old source
> tree, regenerate: `rm -rf ~/BEWE/central/build` and repeat the block above.

---

## 4. systemd service

The unit file is **not** in the repo — it is provisioned per node:

```bash
USER_NAME="$(whoami)"
REPO="$HOME/BEWE"
sudo tee /etc/systemd/system/bewe-central.service >/dev/null <<EOF
[Unit]
Description=BEWE Central relay (port 7700)
After=network-online.target
Wants=network-online.target

[Service]
Type=simple
User=${USER_NAME}
WorkingDirectory=${REPO}/central/build
ExecStart=${REPO}/central/build/bewe_central
Restart=always
RestartSec=5
StandardOutput=append:/var/log/bewe-central.log
StandardError=append:/var/log/bewe-central.log

[Install]
WantedBy=multi-user.target
EOF
```

Central resolves `~/BEWE/DataBase/` from the service user's `$HOME`, so keep
`User=` the account that owns `~/BEWE`.

---

## 5. Enable HIST on-disk compression — do this before first start

Off by default; enable with a drop-in:

```bash
sudo mkdir -p /etc/systemd/system/bewe-central.service.d
printf '[Service]\nEnvironment=BEWE_HIST_COMPRESS=1\n' \
  | sudo tee /etc/systemd/system/bewe-central.service.d/hist-compress.conf
```

When a HIST segment is finalized (hourly rollover, CF/SR change, mission end) a
background worker rewrites it losslessly (per-block zstd + frequency-delta,
format v4). Files still recording stay raw. Unset = raw v3; rollback is delete
the drop-in, `daemon-reload`, `restart`.

- Optional `Environment=BEWE_HIST_ZSTD_LEVEL=N` (default 3; avoid ≥9 on a Pi).
- **Lockstep:** every HIST reader (JOIN GUI) must understand v4 before Central
  starts writing it — deploy readers first, then flip this flag.

---

## 6. Start & enable

```bash
sudo touch /var/log/bewe-central.log && sudo chown "$(whoami)" /var/log/bewe-central.log
sudo systemctl daemon-reload
sudo systemctl enable --now bewe-central.service
```

---

## 7. Migrating from an existing Central (data move)

Copy **both** stateful trees. Never rsync `~/BEWE` wholesale — `central/build/`
holds an arch-specific binary and overwriting it puts the service into a
`Restart=always` crash loop.

1. Provision the new node through §1–§6 but **do not** point clients at it yet.
2. On the old node: `sudo systemctl stop bewe-central.service`.
3. From the **new** node (large — ~100 GB; run over Tailscale):
   ```bash
   rsync -aH --info=progress2 --exclude '*.zst.tmp' <old>:~/BEWE/DataBase/ ~/BEWE/DataBase/
   rsync -aH --info=progress2 --exclude '*.zst.tmp' <old>:~/BEWE/modules/   ~/BEWE/modules/
   ```
   Without direct SSH trust, stream through a workstation:
   `ssh <old> 'tar -C ~/BEWE/DataBase -cf - .' | ssh <new> 'tar -C ~/BEWE/DataBase -xf -'`.
   Verify with `find . -type f -printf "%s %p\n" | LC_ALL=C sort` on both sides
   (path+byte equality, not just `du`). v3 and v4 HIST files copy verbatim.
4. Start the new node and run §8.
5. Re-point every HOST and JOIN to the new Tailscale IP, restart each, and
   confirm its globe marker repopulates.
6. Update the fleet map above; decommission the old node once archive counts
   match.

---

## 8. Verification

```bash
echo "== service ==";      systemctl is-active bewe-central.service; systemctl is-enabled bewe-central.service
echo "== port ==";         ss -tlnp 2>/dev/null | grep 7700 || echo "NOT LISTENING"
echo "== zstd link ==";    ldd ~/BEWE/central/build/bewe_central | grep -i zstd || echo "MISSING libzstd"
echo "== compress env ==";  PID=$(systemctl show bewe-central.service -p MainPID --value); \
  tr '\0' '\n' </proc/$PID/environ 2>/dev/null | grep BEWE_HIST_COMPRESS || echo "compress OFF"
echo "== archive ==";      du -sh ~/BEWE/DataBase ~/BEWE/modules 2>/dev/null
echo "== git remote ==";   git -C ~/BEWE remote get-url origin; git -C ~/BEWE branch --show-current
echo "== log ==";          tail -5 /var/log/bewe-central.log
```

Expected: `active` + `enabled`; port 7700 LISTEN; libzstd linked;
`BEWE_HIST_COMPRESS=1`; both trees present; remote `git@...` on `main`; log
shows `[Central] listening on port 7700`. Then the 3D globe on a JOIN
repopulates, and `grep -a "HIST compress OK" /var/log/bewe-central.log`
confirms v4 files after the next finalize.
