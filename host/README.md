# fsd-hybrid host tools (M2b): C3 / C3X operations guide

Everything in `host/` runs on the device's bare `/usr/bin/python3` (AGNOS 20.1, Python 3.12) with
**no pip packages**: Python stdlib, `ctypes` + the system `libusb-1.0.so.0` for USB, and `ioctl` on
`/dev/spidev0.0` (Tres) and `/dev/video*`. The host has no CAN TX path. A
crash, restart or unplug never affects the Panda's CAN forwarding (see `docs/firmware-protocol.md`).

| Module | Role |
|---|---|
| `protocol.py` | `FsdFwStatusV1` / `FsdTelemetryV1` / `FsdSteerEventV1` / `FsdHybridConfig` parsers (CRC32-checked), `CANPacket_t` stream reassembly, enum names |
| `panda_client.py` | USB (`libusb` via ctypes), SPI (spidev framing + reply cache) and mock transports; read-only `PandaMonitorClient` |
| `monitor_daemon.py` | Polls the Panda, records sessions, keeps a 60 s live buffer, reconnects on its own |
| `web_ui.py` | Offline dashboard: live view, session replay, lateral / longitudinal / ADAS plots, synchronized video |
| `video_recorder.py` | Separate dashcam process: segmented MJPEG-in-AVI + `video_index.jsonl` on `CLOCK_MONOTONIC` |
| `flash_panda.py` | Flashes a signed image through the stock bootstub softloader, with board and signature checks |
| `scripts/` | `install_on_c3.sh`, `rollback_openpilot.sh`, `run_services.sh`, `panda_users.sh` (stop + prove no Panda holder), `trim_agnos.sh` (AGNOS service + `/data` trimming) |

## Data layout (`/data/fsd-hybrid`)

```
sessions/<YYYYMMDD_HHMMSS>/   one per Panda connection
  can.canlog                  FSDCANL1, replay: python3 tools/rlog_replay.py can.canlog --passthrough-only
  telemetry.csv               10 Hz, mono_ns + wall_ns + every FsdTelemetryV1 field
  steer_events.csv            50 Hz, mono_ns + wall_ns + every FsdSteerEventV1 field
  status.jsonl                2 Hz FsdFwStatusV1
  session.json                clock anchor {start_mono_ns, start_wall_ns, panda_ts_us, hw_type, fw_version, uid}
  video_*.avi (+ .ts)         when the recorder runs during the session
  video_index.jsonl
video_sessions/<id>/          video recorded while no Panda session was active
logs/                         monitor.log, web_ui.log, video.log (rotated at 5 MB, 3 kept)
active_session                id of the session being recorded
video_status.json             recorder state
```

All `mono_ns` values (CSV rows, video segments and frames) use `CLOCK_MONOTONIC`, so plots, video
and `can.canlog` (`ts_us` = monotonic µs mod 2³²) line up without wall-clock trust. When free space
drops below `--min-free-mb` (default 1024), the oldest finished sessions are deleted first. Pruning
only touches real `YYYYMMDD_HHMMSS[_N]` directories (never symlinks, never a symlinked data dir),
is serialized by `.prune.lock`, and skips any session whose `.active_monitor` / `.active_video`
marker is still locked by a running writer. The video recorder re-checks free space while it
records and cuts a segment at `--max-segment-mb` (default 128).

## Install on the device

```sh
# from a PC: copy the repo (or git clone it on the device), then on the device:
ssh comma@<device-ip>
cd /data/fsd-hybrid-src && bash host/scripts/install_on_c3.sh
```

The installer re-executes itself as root (`adb shell` is already root) and:
1. creates `/data/fsd-hybrid/{sessions,video_sessions,logs,params_backup,firmware}`, copies `host/`,
   `firmware/tools/` and any `firmware/build/*.bin.signed` into it, `chown -R comma:comma` it (the
   services run as `User=comma`) and checks it is writable **as comma**;
2. backs up `/data/continue.sh` once to `/data/continue.sh.openpilot.bak`;
3. backs up `AdbEnabled`, `SshEnabled`, `GithubSshKeys`, `GithubUsername` from `/data/params/d/`
   into `params_backup/`. Only valid values are saved (`1` for the two flags, non-empty for the
   others), so a re-install never overwrites a good backup with a bad value;
4. refuses to continue unless `AdbEnabled` = `1`, `SshEnabled` = `1`, `GithubSshKeys` is non-empty
   and the openpilot backup exists. Then it installs a `/data/continue.sh` that forces `AdbEnabled`
   and `SshEnabled` to `1` and restores `GithubSshKeys` at every boot, and execs
   `host/scripts/run_services.sh`. That script supervises `monitor_daemon` (`--alive-ping`, for
   bootkick), `web_ui` and `video_recorder`; each restarts on its own;
5. stops `comma.service`, the comma user's `tmux` session and every Panda user (the openpilot Panda
   daemon, `boardd`, `manager.py`, `launch_openpilot`, `launch_chffrplus`, the fsd-hybrid services),
   waits until no process holds the Panda's USB node, then starts `comma.service`.

Options: `--no-restart` installs only (openpilot runs until the next boot). `--no-start` does steps
1–5 except the final start: `comma.service` stays **stopped**, for flashing (below).

## Dashboard

```sh
adb forward tcp:8088 tcp:8088
open http://localhost:8088/
```

The web UI binds `127.0.0.1` by default. To serve the LAN, set `FSD_HTTP_HOST=0.0.0.0` for
`run_services.sh` (or pass `--host 0.0.0.0`); it has no authentication. It serves at most 16
requests at once (503 beyond that), with a 10 s socket timeout and at most 5000 points per series.
When the monitor is disconnected or its snapshot is older than 3 s, `/api/live` returns
`connected: false, stale: true, status: null` and the page greys out and shows
`DISCONNECTED / STALE`.

**Live** shows the last 60 s, the status bar (state, hw_type, steer protocol, faults, relay, voltage,
uptime, CAN rx/fwd rates, host rejections, recorder state), the ADAS signal table and a CAN summary.
**Session replay** loads a recorded session. Use the wheel to zoom, drag to pan, click to move the
cursor and double-click to reset. Play/scrub moves the cursor and the video together.

Run a module by hand (e.g. for debugging):

```sh
cd /data/fsd-hybrid
python3 -m host.monitor_daemon --data-dir /data/fsd-hybrid --port 8088   # embedded web UI
python3 -m host.video_recorder --backend synthetic --segment-s 10        # test without a camera
```

### Camera caveat (important)

The comma 3 / 3X road and driver cameras are Qualcomm CSI sensors behind `cam-req-mgr` (Spectra
ISP). They are **not** plain V4L2 capture nodes, and they cannot be read without the openpilot camera
stack. `video_recorder` therefore records only a **UVC USB camera** with MJPEG output (pure-Python
V4L2, or `ffmpeg -c:v copy` when `ffmpeg` is installed). Without one it stays in standby and reports
`no_uvc_camera_csi_detected` together with the V4L2 nodes it found. The dashboard shows that state.
The browser shows MJPEG-in-AVI segments frame by frame through the server (`?at_mono_ns=`), because
browsers cannot play AVI in `<video>`. VLC and ffmpeg play the files directly.

## Flash the Panda

Flashing needs the Panda to itself. Run it in the exclusive window that `--no-start` leaves:

```sh
cd /data/fsd-hybrid-src && bash host/scripts/install_on_c3.sh --no-start   # stop everything, prove no holder
cd /data/fsd-hybrid
ls firmware/build/*.bin.signed                    # staged by the installer from the source checkout
python3 -m host.flash_panda firmware/build/fsd_hybrid_dos_f4.bin.signed --dry-run   # checks only
python3 -m host.flash_panda firmware/build/fsd_hybrid_dos_f4.bin.signed             # C3  (Dos, USB)
python3 -m host.flash_panda firmware/build/fsd_hybrid_tres_h7.bin.signed            # C3X (Tres, SPI)
sudo systemctl start comma
```

Signed images are staged only when the source checkout has `firmware/build/*.bin.signed` (build
them with `make -C firmware` on the PC, or copy them by hand into `/data/fsd-hybrid/firmware/build/`).

`--transport auto` (default) tries USB first and uses SPI only when no USB Panda is attached and
`/dev/spidev0.0` answers as a Tres (hw_type 9). A comma 3 has `/dev/spidev0.0` too, but its Dos
Panda is USB-only. With more than one Panda attached the flasher refuses to guess: pass
`--uid <24 hex>` (the MCU UID, which is also the USB serial). It records the target's UID before
`0xD1` and reconnects only to the bootstub (and later the app) with that UID and hw_type.

The flasher checks the signed image offline (length, multiple of 4, `VERS` ≥ 2, `Reset_Handler`
inside the app, RSA-1024/SHA-1 against `--pub`, default `firmware/tools/certs/debug.pub`). It refuses
an image built for another board. [Black Panda](../docs/black-panda.md) (USB, hw_type 3) and Dos
(hw_type 6) share base `0x08004000`. The signed Black image contains the `fsd-hybrid-black-` version
prefix. Tres (hw_type 9) uses base `0x08020000`.
It only erases sectors 1..6 (never the bootstub sector 0 or provisioning), checks every 12-byte
flasher reply and that the unlock moved `prog_ptr` to the app base. Erase gets a 5 s timeout, unlock
and each write 2 s. Flash only on the bench or while parked. In M3.2.7, `0xD1` and `0xD8` reject
active or returning coop and recheck at the next tick. Desktop boot with no CAN is allowed.
Pass-through also allows reset while moving, so acceptance alone does not establish standstill. When flashing
ends, the tool waits for the same Panda's app and checks that `0xD6` starts with `--expect-version`
(default `fsd-hybrid-`) and that `0xA2` is CRC-valid with the right hw_type. If the Panda is already
in the bootstub, use `--skip-bootstub-enter`. The debug key works only with `ALLOW_DEBUG` bootstubs.

**C3 Dos bench recovery** — add `--gpio-bootstub` when the running Dos app can report its
identity and status but cannot enter the softloader via `0xD1`. This option bypasses the
firmware reset sequence and invalidates the installed app. Keep power connected. The tool
checks the signed Dos image and refuses active or returning coop. It asserts BOOT0 (sysfs
gpio134), pulses gpio124 high then low, and waits for ST ROM DFU `0483:df11` on the same USB
port. The only ROM erase is DfuSe Page Erase `0x41` at `0x08004000` (Sector 1). Sector 0
holds the bootstub and is never erased. The tool lowers BOOT0, pulses reset again, restores
both pins to input and waits for `3801:ddee`. Normal UID-pinned flashing and verification
then run. If interrupted after the erase, retry from the bootstub with `--skip-bootstub-enter`.
`--dry-run` leaves GPIOs and flash untouched.

## Trim AGNOS (services and old openpilot data)

```sh
bash /data/fsd-hybrid/host/scripts/trim_agnos.sh                 # dry run (default): targets, sizes, services
sudo bash /data/fsd-hybrid/host/scripts/trim_agnos.sh --apply    # clean /data + /cache and trim services
```

The rootfs stays read-only: the script never remounts `/` and never writes `/etc` or `/usr`.
Flags: `--dry-run` (default), `--apply`, `--services-only`, `--data-only`, `--keep-realdata` (keep
`/data/media/0/realdata`), `--non-blocking`, `-h`. It prints `df -h`, the `AdbEnabled`/`SshEnabled`/
`GithubSshKeys` params (read only), the state of `ssh`, `adbd`, `NetworkManager`, `wifi`,
`power_drop_monitor`, `brightnessd`, `varwatch`, `comma` and `systemctl --failed` before and after.

- **Services**: `magic` is stopped synchronously (3 s max); `power_monitor`, `lte`, `modem`, `bluetooth`,
  `c3-ble-hci` and `apport*` are stopped with `--no-block`. After their stop jobs end (so
  `c3-ble-hci`'s `ExecStopPost` powers Bluetooth off cleanly) they get `systemctl mask --runtime` (in
  `/run`, gone at reboot) and `reset-failed`. `run_services.sh` runs
  `trim_agnos.sh --apply --services-only --non-blocking` at every boot; `FSD_TRIM_AGNOS_SERVICES=0`
  turns that off, and a reboot undoes every runtime mask.
- **Data**: only an allowlist is removed: `media/0/{realdata,models,osm}`, the children of `local/tmp`
  and `log`, `community`, old experiment dirs (`bench-*`, `bigmodeld-*`, `c3-dev-sp-npu-*`,
  `dev-sp-npu-*`, `companion-*`, `route-advice-*`, `xlink-*`, `deploy-*`, `codex-install-*`,
  `model-repair-*`), `openpilot`, `pythonpath`, `scons_cache`, `safe_staging`, `stats*` and
  `/cache/starpilot`. Deleting `/data/openpilot` means `rollback_openpilot.sh` needs openpilot reinstalled.
- **Never touched**: `/data/fsd-hybrid`, `continue.sh*`, `params` (never chowned or touched: the
  param watchers would drop ADB/SSH), `etc`, `persist` (Wi-Fi firmware via `tftp_server`), `ssh`,
  `misc`, `data`, `tmp`, `c3-ble`, `media/0/ut3g-factory-*` (hardware flash backup), `/cache/debug`,
  `/cache/params`, and the services `ssh`, `adbd`, the param watchers, `NetworkManager`,
  `wpa_supplicant`, `wifi`, `avahi*`, `power_drop_monitor`, `brightnessd`, `varwatch`, `comma`. A guard
  also refuses any target whose path or symlink target lands in a protected path (exit code 3).

## Roll back to openpilot

```sh
bash /data/fsd-hybrid/host/scripts/rollback_openpilot.sh
```

The script stops `comma.service`, the comma user's `tmux` session and every Panda user, restores
`/data/continue.sh.openpilot.bak` and starts `comma.service` (`--no-restart` leaves it stopped). Recorded sessions stay in `/data/fsd-hybrid`.

## Read-only driver view

Tap **VIEW OFF** on the SYSTEM card or **Driver view** in Live mode. Both use the local
`driver_view.json` preference (off by default). POST a JSON boolean object
`{"enabled":true}` or `{"enabled":false}` to `/api/driver-view`. Read `driver_view` in
`GET /api/live`. The display setting never writes Panda configuration, changes CAN forwarding
or disables factory alerts. Normal session recording is independent of this setting.

HANDS is the EPAS level. DAS shows the raw reminder state and its label. LAST COOP EXIT
is the latest observed transition out of active/returning on this connection, not a diagnosis
of why the vehicle ended FSD. Missing or expired signals display as unknown. Bus 1 / 3FD
reports only recent frame activity. DMS remains unknown without a verified camera status.

## Tesla hands-on nag switches (KillNag / SLNag)

Two mutually exclusive switches select the Panda-side Tesla hands-on nag mode: **KillNag** and
**SLNag** (both off = stock behaviour). Tap `KILL …` / `SL …` on the C3 SYSTEM card, or the
**KillNag** / **SLNag** buttons in Live mode. Both write `nag_control.json` (`off` / `kill` / `sl`);
POST `{"mode":"off"|"kill"|"sl"}` to `/api/nag` (same JSON content-type guard as `/api/coop`). Read
`nag_view` in `GET /api/live`.

`monitor_daemon` sends changed COOP and nag selections together at the next status poll
using `0xA6` (M3.2.7+), and syncs the optional direct relay arming test toggle (`arm_policy.json`,
`POST /api/arm-policy`) using `0xA7` (M3.2.8+). Black M3.4.8+ stores COOP, nag and assist settings on the device and updates the host on connection and touch changes. Wait for Flash confirmation in the driving settings panel before disconnecting power. The direct arming test flag remains volatile on the device. On older models these runtime selections live in
RAM (reset restores build defaults), while `monitor_daemon` persists the user's selections in
`coop_control.json`, `nag_control.json`, and `arm_policy.json` and re-applies them across
reconnects and drives until turned off. Older firmware without `0xA7` replies with 0 bytes;
`monitor_daemon` detects this per connection and locks the direct-arm toggle (`FW OLD`) without
counting protocol errors. The UI shows syncing until the Panda confirms the selection.
This works while driving. Full config writes (`0xA4`/`0xA5`) still require `MAINT_UNLOCKED`.
Turning COOP off during intervention starts a bounded steering return. Switching away from
active SLNag takes 320 ms to restore live torque while injection remains eligible. The
switch never writes CAN itself. M2a pass-through images reject any non-`off` mode (`M2A LOCK`). The
firmware only rewrites the forwarded Bus 0 → Bus 2 copy of `0x370`; it never touches Bus 1 and never
sends `TeslaDisableDriverMonitoring`.
