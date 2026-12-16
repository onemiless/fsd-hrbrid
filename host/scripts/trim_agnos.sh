#!/usr/bin/env bash
# Reproducible, read-only-rootfs-safe AGNOS trimming for a Comma 3 running fsd-hybrid.
# Never remounts / and never writes /etc or /usr: services are masked with --runtime (/run tmpfs only),
# and files are removed only from an explicit allowlist under /data and /cache, behind a protected-path
# guard that also checks canonical (symlink-resolved) paths. Dry-run is the default.
# run_services.sh calls `trim_agnos.sh --apply --services-only --non-blocking` at boot, so the service
# lists below are the single source for boot-time and manual trimming.
set -u
shopt -s nullglob dotglob

DATA_ROOT="${FSD_DATA_ROOT:-/data}"
CACHE_ROOT="${FSD_CACHE_ROOT:-/cache}"
MARKER="${FSD_AGNOS_MARKER:-/AGNOS}"
WAIT_SEC="${FSD_TRIM_WAIT_SEC:-15}"

# magic.service holds /dev/dri/card0; it is stopped synchronously (bounded 3 s) before screen_ui starts.
SYNC_SERVICES=(magic.service)
# Stopped with --no-block so a slow stop (lte.service) never delays boot. power_monitor would force a
# shutdown after 1 h; c3-ble-hci's ExecStopPost (/data/c3-ble/power.py 0) powers BT off cleanly.
STOP_SERVICES=(power_monitor.service lte.service modem.service bluetooth.service c3-ble-hci.service
  apport.service apport-autoreport.path apport-autoreport.timer apport-forward.socket)
# Never stopped or masked: remote access, Wi-Fi (MPSS needs tftp_server + /data/persist), 12V loss
# protection, OLED burn-in limiter, /var/log guard and boot plumbing.
PROTECTED_SERVICES=(ssh.service ssh-param-watcher.path ssh-param-watcher.service adbd.service
  adb-param-watcher.path adb-param-watcher.service NetworkManager.service wpa_supplicant.service
  wifi.service rmt_storage.service tftp_server.service pdmappersvc.service cnss_daemon.service
  systemd-resolved.service systemd-timesyncd.service avahi-daemon.service avahi-daemon.socket
  avahi-ssh-publish.service power_drop_monitor.service brightnessd.service varwatch.service
  comma.service gpio.service init-qcom.service fs_setup.service screen_calibration.service
  serial-hostname.service)
REPORT_SERVICES=(ssh adbd NetworkManager wifi power_drop_monitor brightnessd varwatch comma)

# Relative to DATA_ROOT. Trees: nothing at or inside them is ever removed. Dirs: kept themselves
# (comma.sh chowns /data/media at boot), only allowlisted children are removed.
TREE_PROTECTED=(fsd-hybrid continue.sh continue.sh.openpilot.bak params etc persist ssh misc data tmp c3-ble)
DIR_PROTECTED=(media media/0 local local/tmp log)
CACHE_TREE_PROTECTED=(debug params)
# Old openpilot / experiment leftovers at the top of DATA_ROOT (audited on the C3).
TIER2_DIRS=(openpilot pythonpath scons_cache safe_staging stats stats_cache community)
EXPERIMENT_GLOBS=('dev-sp-npu-*' 'c3-dev-sp-npu-*' 'bench-*' 'bigmodeld-*' 'companion-*' 'route-advice-*'
  'xlink-*' 'deploy-*' 'codex-install-*' 'model-repair-*')

usage() {
  cat <<EOF
usage: trim_agnos.sh [--dry-run | --apply] [--services-only | --data-only] [--keep-realdata] [--non-blocking]

  --dry-run         default: print every target with its size, the total and the services; change nothing
  --apply           remove the allowlisted /data and /cache leftovers and/or trim services
  --services-only   only stop + runtime-mask vendor services (systemctl mask --runtime: /run only)
  --data-only       only clean /data and /cache leftovers (needs root: sudo bash trim_agnos.sh ...)
  --keep-realdata   keep /data/media/0/realdata (old openpilot driving segments)
  --non-blocking    stop magic.service synchronously, finish the rest in the background (boot use)
  -h, --help        this help

Services stopped and runtime-masked: ${SYNC_SERVICES[*]} ${STOP_SERVICES[*]}
Never touched: ${PROTECTED_SERVICES[*]}
Env: FSD_DATA_ROOT FSD_CACHE_ROOT FSD_AGNOS_MARKER FSD_SKIP_ROOT_CHECK FSD_TRIM_WAIT_SEC (tests only)
EOF
}

die() { echo "trim_agnos: $*" >&2; exit 2; }

APPLY=0 DRY=0 SERVICES=1 DATA=1 KEEP_REALDATA=0 NONBLOCK=0
while [ $# -gt 0 ]; do
  case "$1" in
    --dry-run) DRY=1 ;;
    --apply) APPLY=1 ;;
    --services-only) DATA=0 ;;
    --data-only) SERVICES=0 ;;
    --keep-realdata) KEEP_REALDATA=1 ;;
    --non-blocking) NONBLOCK=1 ;;
    -h|--help) usage; exit 0 ;;
    *) echo "trim_agnos: unknown option: $1" >&2; usage >&2; exit 2 ;;
  esac
  shift
done
[ "${DRY}" = 1 ] && APPLY=0  # --dry-run always wins
[ "${SERVICES}${DATA}" = "00" ] && die "--services-only and --data-only are mutually exclusive"

for u in "${SYNC_SERVICES[@]}" "${STOP_SERVICES[@]}"; do
  for q in "${PROTECTED_SERVICES[@]}"; do [ "$u" = "$q" ] && die "BUG: ${u} is a protected service"; done
done

if [ "$(id -u)" = 0 ]; then SUDO=(); else SUDO=(sudo -n); fi
HAVE_SYSTEMCTL=0; command -v systemctl >/dev/null 2>&1 && HAVE_SYSTEMCTL=1
STATUS=0

canon() { realpath -m -- "$1"; }
[ -d "${DATA_ROOT}" ] || die "${DATA_ROOT} is not a directory"
DATA_REAL="$(canon "${DATA_ROOT}")"
CACHE_REAL="$(canon "${CACHE_ROOT}")"
{ [ "${DATA_REAL}" != / ] && [ "${CACHE_REAL}" != / ]; } || die "refusing / as a data or cache root"

human() { numfmt --to=iec --suffix=B "$1" 2>/dev/null || echo "${1}B"; }

# ------------------------------------------------------------------ reports (read-only)

report() {
  local f v u
  echo "== $1 =="
  df -h "${DATA_ROOT}" "${CACHE_ROOT}" 2>/dev/null || df -h "${DATA_ROOT}"
  # Read only: chown/touch on these would fire adb/ssh-param-watcher and drop live ADB/SSH.
  for f in AdbEnabled SshEnabled; do
    v="$(cat "${DATA_ROOT}/params/d/${f}" 2>/dev/null)"
    if [ "$v" = 1 ]; then echo "params ${f}=1 OK"; else echo "WARN params ${f}='${v}' (expected 1)"; fi
  done
  if [ -s "${DATA_ROOT}/params/d/GithubSshKeys" ]; then echo "params GithubSshKeys non-empty OK"
  else echo "WARN params GithubSshKeys empty or missing"; fi
  if [ "${HAVE_SYSTEMCTL}" = 1 ]; then
    for u in "${REPORT_SERVICES[@]}"; do echo "service ${u}: $(systemctl is-active "${u}" 2>/dev/null)"; done
    echo "systemctl --failed:"
    systemctl --failed --no-legend --plain 2>/dev/null || true
  fi
}

# ------------------------------------------------------------------ services

unit_busy() {
  case "$(systemctl is-active "$1" 2>/dev/null)" in active|activating|deactivating|reloading|refreshing) return 0 ;; esac
  return 1
}

finish_trim() {  # wait for the stop jobs (so c3-ble-hci's ExecStopPost runs), then mask + reset-failed
  local deadline=$((SECONDS + WAIT_SEC)) u busy
  while :; do
    busy=""
    for u in "${STOP_SERVICES[@]}"; do unit_busy "$u" && busy="${busy} ${u}"; done
    [ -z "${busy}" ] && break
    if [ "${SECONDS}" -ge "${deadline}" ]; then
      echo "$(date -Is) trim_agnos: still stopping after ${WAIT_SEC}s:${busy}; not masking those"
      break
    fi
    sleep 0.5
  done
  for u in "${SYNC_SERVICES[@]}" "${STOP_SERVICES[@]}"; do
    case " ${busy} " in *" ${u} "*) continue ;; esac
    "${SUDO[@]}" systemctl mask --runtime "$u" >/dev/null 2>&1 || true
  done
  # lte.service uses KillSignal=SIGKILL and ends up failed; keep `systemctl --failed` clean
  for u in "${SYNC_SERVICES[@]}" "${STOP_SERVICES[@]}"; do "${SUDO[@]}" systemctl reset-failed "$u" 2>/dev/null || true; done
  echo "$(date -Is) trim_agnos: services stopped and runtime-masked"
}

trim_services() {
  local u
  if [ "${HAVE_SYSTEMCTL}" != 1 ]; then echo "trim_agnos: no systemctl, skipping services"; return; fi
  if [ "${APPLY}" != 1 ]; then
    echo "services to stop + runtime-mask (dry run):"
    for u in "${SYNC_SERVICES[@]}" "${STOP_SERVICES[@]}"; do echo "  ${u} ($(systemctl is-active "$u" 2>/dev/null))"; done
    return
  fi
  echo "$(date -Is) trim_agnos: stopping ${SYNC_SERVICES[*]} (bounded 3s)"
  for u in "${SYNC_SERVICES[@]}"; do timeout 3 "${SUDO[@]}" systemctl stop "$u" 2>&1 || true; done
  "${SUDO[@]}" chgrp gpu /dev/ion /dev/kgsl-3d0 2>/dev/null || true
  "${SUDO[@]}" chmod 660 /dev/ion /dev/kgsl-3d0 2>/dev/null || true
  "${SUDO[@]}" rm -f /tmp/drmfd.sock 2>/dev/null || true
  for u in "${STOP_SERVICES[@]}"; do "${SUDO[@]}" systemctl stop --no-block "$u" 2>&1 || true; done
  if [ "${NONBLOCK}" = 1 ]; then finish_trim & else finish_trim; fi
}

# ------------------------------------------------------------------ data

PROTECT_TREES=() PROTECT_DIRS=("${DATA_REAL}" "${CACHE_REAL}")
for t in "${TREE_PROTECTED[@]}"; do PROTECT_TREES+=("${DATA_REAL}/${t}" "$(canon "${DATA_REAL}/${t}")"); done
for t in "${CACHE_TREE_PROTECTED[@]}"; do PROTECT_TREES+=("${CACHE_REAL}/${t}" "$(canon "${CACHE_REAL}/${t}")"); done
for t in "${DATA_REAL}"/media/0/ut3g-factory-*; do PROTECT_TREES+=("$t" "$(canon "$t")"); done
for t in "${DIR_PROTECTED[@]}"; do PROTECT_DIRS+=("${DATA_REAL}/${t}" "$(canon "${DATA_REAL}/${t}")"); done

under() { [ "$1" = "$2" ] || [ "${1#"$2"/}" != "$1" ]; }  # $1 is $2 or inside $2

protected_reason() {  # prints why $1 must not be removed; checks the link itself and what it resolves to
  local c P
  for c in "$(canon "$(dirname -- "$1")")/$(basename -- "$1")" "$(canon "$1")"; do
    if ! { [ "${c#"${DATA_REAL}"/}" != "$c" ] || [ "${c#"${CACHE_REAL}"/}" != "$c" ]; }; then
      echo "outside ${DATA_REAL} and ${CACHE_REAL} (${c})"; return 0
    fi
    case "$c" in "${DATA_REAL}"/media/0/ut3g-factory-*) echo "hardware factory backup (${c})"; return 0 ;; esac
    for P in "${PROTECT_TREES[@]}"; do
      if under "$c" "$P" || under "$P" "$c"; then echo "protected ${P} (${c})"; return 0; fi
    done
    for P in "${PROTECT_DIRS[@]}"; do
      if under "$P" "$c"; then echo "protected dir ${P} (${c})"; return 0; fi
    done
  done
  return 1
}

clean_data() {
  local D="${DATA_ROOT}" p g reason sz total=0 targets=()
  [ "${KEEP_REALDATA}" = 1 ] || targets+=("${D}/media/0/realdata")
  targets+=("${D}/media/0/models" "${D}/media/0/osm" "${D}/local/tmp"/* "${D}/log"/*)
  for p in "${TIER2_DIRS[@]}"; do targets+=("${D}/${p}"); done
  for g in "${EXPERIMENT_GLOBS[@]}"; do targets+=("${D}"/$g); done
  targets+=("${CACHE_ROOT}/starpilot")

  echo "data targets ($([ "${APPLY}" = 1 ] && echo apply || echo dry run)):"
  for p in "${targets[@]}"; do
    [ -e "$p" ] || [ -L "$p" ] || continue
    if reason="$(protected_reason "$p")"; then echo "  REFUSED ${p}: ${reason}"; STATUS=3; continue; fi
    sz="$(du -sb --one-file-system -- "$p" 2>/dev/null | cut -f1)"; sz="${sz:-0}"
    total=$((total + sz))
    if [ "${APPLY}" != 1 ]; then echo "  would remove $(human "${sz}") ${p}"
    elif rm -rf --one-file-system -- "$p"; then echo "  removed $(human "${sz}") ${p}"
    else echo "  FAILED ${p}"; STATUS=1; fi
  done
  echo "total reclaimable: $(human "${total}") (${total} bytes)"
}

# ------------------------------------------------------------------ main

if [ "${APPLY}" = 1 ]; then
  [ -e "${MARKER}" ] || die "${MARKER} missing: not AGNOS, refusing --apply"
  if [ "${DATA}" = 1 ] && [ "$(id -u)" != 0 ]; then
    # The skip only works for custom test roots, never for the real /data or /cache.
    if [ "${FSD_SKIP_ROOT_CHECK:-0}" != 1 ] || [ "${DATA_REAL}" = /data ] || [ "${CACHE_REAL}" = /cache ]; then
      die "data cleanup needs root: sudo bash $0 --apply ..."
    fi
  fi
fi

[ "${NONBLOCK}" = 1 ] || report "pre-flight"
[ "${SERVICES}" = 1 ] && trim_services
[ "${DATA}" = 1 ] && clean_data
[ "${APPLY}" = 1 ] && [ "${NONBLOCK}" != 1 ] && report "post-flight"
exit "${STATUS}"
