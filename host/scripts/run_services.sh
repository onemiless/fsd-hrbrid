#!/usr/bin/env bash
# Supervise the three independent fsd-hybrid host processes with auto-restart and log rotation.
# Launched by /data/continue.sh (see install_on_c3.sh). Each process restarts on its own; none of them
# can affect the Panda's CAN forwarding.
set -u

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
DATA="${FSD_DATA_DIR:-/data/fsd-hybrid}"
LOGS="${DATA}/logs"
PORT="${FSD_HTTP_PORT:-8088}"
HOST="${FSD_HTTP_HOST:-127.0.0.1}"  # loopback: use `adb forward tcp:8088 tcp:8088`; 0.0.0.0 serves the LAN
MAX_LOG_BYTES=$((5 * 1024 * 1024))
PY=/usr/bin/python3
[ -x "${PY}" ] || PY="$(command -v python3)"

# install_on_c3.sh creates ${DATA} owned by comma; if something left it root-owned, still run (logs to /tmp)
if ! mkdir -p "${LOGS}" 2>/dev/null || [ ! -w "${LOGS}" ] || [ ! -w "${DATA}" ]; then
  echo "run_services: ${LOGS} or ${DATA} not writable by $(id -un); fix with: sudo chown -R comma:comma ${DATA}" >&2
  LOGS="/tmp/fsd-hybrid-logs"
  mkdir -p "${LOGS}"
fi
export PYTHONPATH="${ROOT}" PYTHONUNBUFFERED=1
# Keep the 2 Hz live snapshot on tmpfs (no eMMC wear) when available
if [ -z "${FSD_LIVE_STATE:-}" ] && [ -d /dev/shm ] && [ -w /dev/shm ]; then
  export FSD_LIVE_STATE=/dev/shm/fsd-hybrid-live.json
fi

rotate() {  # copytruncate, so the >> writer keeps its descriptor
  local f="$1"
  if [ -f "${f}" ] && [ "$(stat -c %s "${f}" 2>/dev/null || echo 0)" -gt "${MAX_LOG_BYTES}" ]; then
    mv -f "${f}.2" "${f}.3" 2>/dev/null || true
    mv -f "${f}.1" "${f}.2" 2>/dev/null || true
    cp -f "${f}" "${f}.1" && : > "${f}"
  fi
}

supervise() {
  local name="$1"; shift
  local log="${LOGS}/${name}.log"
  while true; do
    rotate "${log}"
    echo "$(date -Is) [run_services] start: $*" >> "${log}"
    "$@" >> "${log}" 2>&1
    echo "$(date -Is) [run_services] ${name} exited ($?), restarting in 2 s" >> "${log}"
    sleep 2
  done
}

trap 'trap - TERM INT; kill 0; exit 0' TERM INT

# On Comma 3/3X (AGNOS read-only rootfs), stop unneeded vendor services at runtime without mutating /:
# - power_monitor.service: otherwise forces `sudo poweroff` after 1h without a driving watchdog
# - magic.service: comma splash broker; screen_ui opens /dev/dri/card0 directly instead
# - lte/modem/bluetooth/c3-ble-hci: unused cellular & BLE stacks
# Kept intact: ssh, adbd, NetworkManager/wifi, avahi, power_drop_monitor (12V loss), brightnessd, varwatch.
if [ "${FSD_TRIM_AGNOS_SERVICES:-1}" = "1" ] && [ -f /AGNOS ] && command -v systemctl >/dev/null 2>&1; then
  {
    echo "$(date -Is) [run_services] trimming unneeded AGNOS user-space services"
    for svc in power_monitor.service magic.service lte.service modem.service c3-ble-hci.service bluetooth.service; do
      sudo -n systemctl stop "${svc}" 2>&1 || true
    done
    # Ensure GPU/DRM nodes stay accessible to group gpu after magic.service stops
    sudo -n chgrp gpu /dev/ion /dev/kgsl-3d0 2>/dev/null || true
    sudo -n chmod 660 /dev/ion /dev/kgsl-3d0 2>/dev/null || true
    sudo -n rm -f /tmp/drmfd.sock 2>/dev/null || true
  } >> "${LOGS}/boot_trim.log" 2>&1
fi

supervise monitor "${PY}" -m host.monitor_daemon --data-dir "${DATA}" --no-http --alive-ping ${FSD_MONITOR_ARGS:-} &
supervise web_ui "${PY}" -m host.web_ui --data-dir "${DATA}" --host "${HOST}" --port "${PORT}" &
supervise video "${PY}" -m host.video_recorder --data-dir "${DATA}" ${FSD_VIDEO_ARGS:-} &

VENV_PY=/usr/local/venv/bin/python
if [ "${FSD_NO_SCREEN_UI:-0}" != "1" ] && [ -e /dev/dri/card0 ] && [ -x "${VENV_PY}" ]; then
  if "${VENV_PY}" -c "import pyray" >/dev/null 2>&1; then
    supervise screen_ui "${VENV_PY}" -m host.screen_ui --data-dir "${DATA}" ${FSD_SCREEN_ARGS:-} &
  fi
fi

while true; do
  sleep 60 & wait $!  # wait, unlike a foreground sleep, lets the TERM trap run at once
  for f in "${LOGS}"/*.log; do rotate "${f}"; done
done
