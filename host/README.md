# fsd-hybrid host tools (M2b): C3 / C3X operations guide

Everything in `host/` runs on the device's bare `/usr/bin/python3` (AGNOS 20.1, Python 3.12) with
**no pip packages**: Python stdlib, `ctypes` + the system `libusb-1.0.so.0` for USB, and `ioctl` on
`/dev/spidev0.0` (Tres) and `/dev/video*`. The host is **read-only**: it has no CAN TX path, and a
crash, restart or unplug never affects the Panda's CAN forwarding (see `docs/firmware-protocol.md`).

| Module | Role |
|---|---|
| `protocol.py` | `FsdFwStatusV1` / `FsdTelemetryV1` / `FsdSteerEventV1` / `FsdHybridConfig` parsers (CRC32-checked), `CANPacket_t` stream reassembly, enum names |
| `panda_client.py` | USB (`libusb` via ctypes), SPI (spidev framing + reply cache) and mock transports; read-only `PandaMonitorClient` |
| `monitor_daemon.py` | Polls the Panda, records sessions, keeps a 60 s live buffer, reconnects on its own |
| `web_ui.py` | Offline dashboard: live view, session replay, lateral / longitudinal / ADAS plots, synchronized video |
| `video_recorder.py` | Separate dashcam process: segmented MJPEG-in-AVI + `video_index.jsonl` on `CLOCK_MONOTONIC` |
| `flash_panda.py` | Flashes a signed image through the stock bootstub softloader, with board and signature checks |
| `scripts/` | `install_on_c3.sh`, `rollback_openpilot.sh`, `run_services.sh` |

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
drops below `--min-free-mb` (default 1024), the oldest finished sessions are deleted first.

## Install on the device

```sh
# from a PC: copy the repo (or git clone it on the device), then on the device:
ssh comma@<device-ip>
cd /data/fsd-hybrid-src && bash host/scripts/install_on_c3.sh
```

The installer:
1. copies `host/` and `firmware/tools/` to `/data/fsd-hybrid`;
2. backs up `/data/continue.sh` once to `/data/continue.sh.openpilot.bak`;
3. snapshots `AdbEnabled`, `SshEnabled`, `GithubSshKeys`, `GithubUsername` from `/data/params/d/`. The
   new `/data/continue.sh` restores them at every boot if they are missing. `/usr/comma/comma.sh`
   needs `/data/continue.sh`, and losing these params locks SSH/ADB out;
4. installs a `/data/continue.sh` that execs `host/scripts/run_services.sh`, which supervises
   `monitor_daemon` (`--alive-ping`, for bootkick), `web_ui` and `video_recorder`. Each restarts on
   its own;
5. stops the openpilot tmux session and restarts `comma.service` (skip with `--no-restart`).

## Dashboard

```sh
adb forward tcp:8088 tcp:8088     # or use http://<device-ip>:8088/ on the same network
open http://localhost:8088/
```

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

Stop anything else that uses the Panda first (the installer already stopped openpilot).

```sh
cd /data/fsd-hybrid
python3 -m host.flash_panda firmware/build/fsd_hybrid_dos_f4.bin.signed --dry-run   # checks only
python3 -m host.flash_panda firmware/build/fsd_hybrid_dos_f4.bin.signed             # C3  (Dos, USB)
python3 -m host.flash_panda firmware/build/fsd_hybrid_tres_h7.bin.signed --transport spi  # C3X (Tres)
```

The flasher checks the signed image offline (length, `VERS` ≥ 2, `Reset_Handler` inside the app,
RSA-1024/SHA-1 against `--pub`, default `firmware/tools/certs/debug.pub`). It refuses an image built
for the other board (Dos base `0x08004000` = hw_type 6, Tres `0x08020000` = hw_type 9). It only
erases sectors 1..6 (never the bootstub sector 0 or provisioning). The fsd-hybrid firmware enters
the bootloader only when maintenance is unlocked: park, ignition off. Otherwise `0xD1` returns
`LOCKED_DRIVING` and nothing is erased. When flashing ends, the tool waits for the app and checks
`0xD6` and a CRC-valid `0xA2` status. If the Panda is already in the bootstub, use
`--skip-bootstub-enter`. The debug key works only with `ALLOW_DEBUG` bootstubs.

## Roll back to openpilot

```sh
bash /data/fsd-hybrid/host/scripts/rollback_openpilot.sh
```

The script stops the services, restores `/data/continue.sh.openpilot.bak` and restarts
`comma.service`. Recorded sessions stay in `/data/fsd-hybrid`.
