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
TREE_PROTECTED=(fsd-hybrid continue.sh continue.sh.openpilot.bak params params/d
  params/d/AdbEnabled params/d/SshEnabled params/d/GithubSshKeys params/d/GithubUsername
  etc persist ssh misc data tmp c3-ble)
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

canon() {
  local out rc
  out="$(realpath -m -- "$1" 2>/dev/null; rc=$?; printf 'x'; exit "${rc}")" || return 1
  out="${out%x}"
  out="${out%$'\n'}"
  [ -n "${out}" ] || return 1
  case "${out}" in *$'\n'*) return 1 ;; esac
  printf '%s' "${out}"
}
canon_strict() {
  local out rc
  out="$(realpath -e -- "$1" 2>/dev/null; rc=$?; printf 'x'; exit "${rc}")" || return 1
  out="${out%x}"
  out="${out%$'\n'}"
  [ -n "${out}" ] || return 1
  case "${out}" in *$'\n'*) return 1 ;; esac
  printf '%s' "${out}"
}
[ -d "${DATA_ROOT}" ] || die "${DATA_ROOT} is not a directory"
DATA_REAL="$(canon_strict "${DATA_ROOT}")" || die "failed to resolve ${DATA_ROOT}"
if [ -e "${CACHE_ROOT}" ] || [ -L "${CACHE_ROOT}" ]; then
  CACHE_REAL="$(canon_strict "${CACHE_ROOT}")" || die "failed to resolve ${CACHE_ROOT}"
else
  CACHE_REAL="$(canon "${CACHE_ROOT}")" || die "failed to resolve ${CACHE_ROOT}"
fi
{ [ "${DATA_REAL}" != / ] && [ "${CACHE_REAL}" != / ]; } || die "refusing / as a data or cache root"

# Test-only path overrides are honored ONLY when both roots are non-production and FSD_SKIP_ROOT_CHECK=1.
TEST_SANDBOX=0
if [ "${FSD_SKIP_ROOT_CHECK:-0}" = 1 ] && [ "${DATA_REAL}" != /data ] && [ "${CACHE_REAL}" != /cache ]; then
  TEST_SANDBOX=1
fi
GPU_DEVS=(/dev/ion /dev/kgsl-3d0)
DRMFD_SOCK="/tmp/drmfd.sock"
MOUNTINFO="/proc/self/mountinfo"
if [ "${TEST_SANDBOX}" = 1 ]; then
  [ -n "${FSD_DRMFD_SOCK+x}" ] && DRMFD_SOCK="${FSD_DRMFD_SOCK}"
  if [ -n "${FSD_GPU_DEVS+x}" ]; then
    GPU_DEVS=()
    [ -n "${FSD_GPU_DEVS}" ] && read -r -a GPU_DEVS <<< "${FSD_GPU_DEVS}"
  fi
  [ -n "${FSD_MOUNTINFO:-}" ] && MOUNTINFO="${FSD_MOUNTINFO}"
fi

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

ALL_TRIM_SERVICES=("${SYNC_SERVICES[@]}" "${STOP_SERVICES[@]}")

unit_state() {
  local out
  out="$(systemctl is-active "$1" 2>/dev/null || true)"
  out="${out%%$'\n'*}"
  printf '%s' "${out}"
}

state_is_terminal() {
  case "$1" in inactive|failed|masked) return 0 ;; esac
  return 1
}

stop_and_finish_trim() {  # submit batched --no-block stops, wait for ALL trimmed units, then batch mask + reset-failed
  local deadline=$((SECONDS + WAIT_SEC)) u st busy_list to_mask=() to_reset=()
  if ! "${SUDO[@]}" systemctl stop --no-block "${STOP_SERVICES[@]}" 2>&1; then
    echo "$(date -Is) trim_agnos: ERROR: systemctl stop --no-block failed" >&2
    STATUS=1
  fi
  declare -A final_state=()
  while :; do
    busy_list=""
    for u in "${ALL_TRIM_SERVICES[@]}"; do
      st="$(unit_state "$u")"
      final_state["$u"]="${st}"
      if ! state_is_terminal "${st}"; then
        busy_list="${busy_list} ${u}(${st:-unreachable})"
      fi
    done
    [ -z "${busy_list}" ] && break
    if [ "${SECONDS}" -ge "${deadline}" ]; then
      echo "$(date -Is) trim_agnos: ERROR: units not stopped after ${WAIT_SEC}s:${busy_list}; not masking those" >&2
      STATUS=1
      break
    fi
    sleep 0.5
  done
  for u in "${ALL_TRIM_SERVICES[@]}"; do
    st="${final_state[$u]:-}"
    if ! state_is_terminal "${st}"; then continue; fi
    to_mask+=("$u")
    [ "${st}" = "failed" ] && to_reset+=("$u")
  done
  if [ "${#to_mask[@]}" -gt 0 ]; then
    if ! "${SUDO[@]}" systemctl mask --runtime "${to_mask[@]}" 2>&1; then
      echo "$(date -Is) trim_agnos: ERROR: systemctl mask --runtime failed for: ${to_mask[*]}" >&2
      STATUS=1
    fi
  fi
  # lte.service uses KillSignal=SIGKILL and ends up failed; reset only failed units so systemctl --failed stays clean
  if [ "${#to_reset[@]}" -gt 0 ]; then
    if ! "${SUDO[@]}" systemctl reset-failed "${to_reset[@]}" 2>&1; then
      echo "$(date -Is) trim_agnos: ERROR: systemctl reset-failed failed for: ${to_reset[*]}" >&2
      STATUS=1
    fi
  fi
  if [ "${STATUS}" = 0 ]; then
    echo "$(date -Is) trim_agnos: services stopped and runtime-masked"
  else
    echo "$(date -Is) trim_agnos: service trim finished with errors (status=${STATUS})" >&2
  fi
}

trim_services() {
  local u
  if [ "${HAVE_SYSTEMCTL}" != 1 ]; then echo "trim_agnos: no systemctl, skipping services"; return; fi
  if [ "${APPLY}" != 1 ]; then
    echo "services to stop + runtime-mask (dry run):"
    for u in "${ALL_TRIM_SERVICES[@]}"; do echo "  ${u} ($(unit_state "$u"))"; done
    return
  fi
  echo "$(date -Is) trim_agnos: stopping ${SYNC_SERVICES[*]} (bounded 3s)"
  for u in "${SYNC_SERVICES[@]}"; do
    if ! timeout 3 "${SUDO[@]}" systemctl stop "$u" 2>&1; then
      echo "$(date -Is) trim_agnos: ERROR: synchronous stop of ${u} failed or timed out" >&2
      STATUS=1
    fi
  done
  if [ "${#GPU_DEVS[@]}" -gt 0 ]; then
    "${SUDO[@]}" chgrp gpu "${GPU_DEVS[@]}" 2>/dev/null || true
    "${SUDO[@]}" chmod 660 "${GPU_DEVS[@]}" 2>/dev/null || true
  fi
  if [ -n "${DRMFD_SOCK}" ]; then
    "${SUDO[@]}" rm -f "${DRMFD_SOCK}" 2>/dev/null || true
  fi
  if [ "${NONBLOCK}" = 1 ]; then
    stop_and_finish_trim </dev/null &
  else
    stop_and_finish_trim
  fi
}

# ------------------------------------------------------------------ data

# Walk every path component and symlink hop from $1 to its strict target (POSIX left-to-right,
# never lexically collapsing `..` before resolving symlinks), recording every intermediate
# symlink path into the named array ($2: PROTECT_TREES or PROTECT_DIRS).
collect_protected_hops() {
  local cur="$1" arr_name="$2" hops=0 part rest built next_target jumped rc
  local -n _dest="${arr_name}"
  _dest+=("${cur}")
  while [ "${hops}" -lt 40 ]; do
    built=""
    rest="${cur#/}"
    jumped=0
    while [ -n "${rest}" ]; do
      if [[ "${rest}" == */* ]]; then
        part="${rest%%/*}"
        rest="${rest#*/}"
      else
        part="${rest}"
        rest=""
      fi
      if [ -z "${part}" ] || [ "${part}" = "." ]; then
        continue
      fi
      if [ "${part}" = ".." ]; then
        if [ -n "${built}" ]; then
          PROTECT_DIRS+=("${built}")
          built="${built%/*}"
        fi
        continue
      fi
      built="${built}/${part}"
      if [ -L "${built}" ]; then
        _dest+=("${built}")
        next_target="$(readlink -- "${built}"; rc=$?; printf 'x'; exit "${rc}")" || die "failed to read symlink: ${built}"
        next_target="${next_target%x}"
        next_target="${next_target%$'\n'}"
        [ -n "${next_target}" ] || die "empty symlink target: ${built}"
        if [[ "${next_target}" != /* ]]; then
          next_target="${built%/*}/${next_target}"
        fi
        if [ -n "${rest}" ]; then
          cur="${next_target}/${rest}"
        else
          cur="${next_target}"
        fi
        hops=$((hops + 1))
        jumped=1
        break
      fi
    done
    if [ "${jumped}" = 0 ]; then
      _dest+=("${built:-/}")
      break
    fi
  done
  [ "${hops}" -lt 40 ] || die "too many symlink hops in protected path: $1"
}

add_protected_tree() {
  local raw="$1" resolved
  if [ -e "${raw}" ] || [ -L "${raw}" ]; then
    resolved="$(canon_strict "${raw}")" || die "unresolvable protected path: ${raw}"
    collect_protected_hops "${raw}" PROTECT_TREES
    PROTECT_TREES+=("${resolved}")
  else
    resolved="$(canon "${raw}")" || die "failed to resolve protected path: ${raw}"
    PROTECT_TREES+=("${raw}" "${resolved}")
  fi
}

add_protected_dir() {
  local raw="$1" resolved
  if [ -e "${raw}" ] || [ -L "${raw}" ]; then
    resolved="$(canon_strict "${raw}")" || die "unresolvable protected dir: ${raw}"
    collect_protected_hops "${raw}" PROTECT_DIRS
    PROTECT_DIRS+=("${resolved}")
  else
    resolved="$(canon "${raw}")" || die "failed to resolve protected dir: ${raw}"
    PROTECT_DIRS+=("${raw}" "${resolved}")
  fi
}

unescape_mountinfo() {
  local s="$1" out=""
  if [[ "${s}" != *\\* ]]; then
    printf '%s' "${s}"
    return
  fi
  while [ -n "${s}" ]; do
    if [ "${s:0:1}" = '\' ] && [ "${#s}" -ge 4 ]; then
      case "${s:0:4}" in
        '\040') out+=" "; s="${s:4}"; continue ;;
        '\011') out+=$'\t'; s="${s:4}"; continue ;;
        '\012') out+=$'\n'; s="${s:4}"; continue ;;
        '\134') out+='\'; s="${s:4}"; continue ;;
      esac
    fi
    out+="${s:0:1}"
    s="${s:1}"
  done
  printf '%s' "${out}"
}

PROTECT_TREES=() PROTECT_DIRS=("${DATA_REAL}" "${CACHE_REAL}")
MOUNTPOINTS=()
load_mountpoints() {
  local _id _pid _maj _root mp_raw mp
  [ -r "${MOUNTINFO}" ] || die "cannot read mountinfo: ${MOUNTINFO}"
  while read -r _id _pid _maj _root mp_raw _; do
    [ -n "${mp_raw:-}" ] || continue
    mp="$(unescape_mountinfo "${mp_raw}")"
    MOUNTPOINTS+=("${mp}")
  done < "${MOUNTINFO}"
}
if [ "${DATA}" = 1 ]; then
  for t in "${TREE_PROTECTED[@]}"; do add_protected_tree "${DATA_REAL}/${t}"; done
  for t in "${CACHE_TREE_PROTECTED[@]}"; do add_protected_tree "${CACHE_REAL}/${t}"; done
  for t in "${DATA_REAL}"/media/0/ut3g-factory-*; do add_protected_tree "$t"; done
  [ "${KEEP_REALDATA}" = 1 ] && add_protected_tree "${DATA_REAL}/media/0/realdata"
  for t in "${DIR_PROTECTED[@]}"; do add_protected_dir "${DATA_REAL}/${t}"; done
  load_mountpoints
fi

under() { [ "$1" = "$2" ] || [ "${1#"$2"/}" != "$1" ]; }  # $1 is $2 or inside $2

is_exact_mountpoint() {
  local mp
  for mp in "${MOUNTPOINTS[@]}"; do
    [ "${mp}" = "$1" ] && return 0
  done
  [ "${TEST_SANDBOX}" != 1 ] && command -v mountpoint >/dev/null 2>&1 && mountpoint -q -- "$1" 2>/dev/null && return 0
  return 1
}

mounted_at_or_under() {
  local mp
  for mp in "${MOUNTPOINTS[@]}"; do
    [ "${mp}" = / ] && continue
    if under "${mp}" "$1"; then printf '%s\n' "${mp}"; return 0; fi
  done
  if [ "${TEST_SANDBOX}" != 1 ] && command -v mountpoint >/dev/null 2>&1 && mountpoint -q -- "$1" 2>/dev/null; then
    printf '%s\n' "$1"; return 0
  fi
  return 1
}

parent_dir_safe() {  # verify every ancestor in chain under DATA_ROOT is a real non-symlink, non-mounted dir
  local rel cur cur_real
  for rel in "$@"; do
    cur="${DATA_ROOT}/${rel}"
    if [ ! -e "${cur}" ] && [ ! -L "${cur}" ]; then return 1; fi
    if [ -L "${cur}" ]; then
      echo "  REFUSED ${cur}: symlinked parent directory"
      STATUS=3; return 1
    fi
    if [ ! -d "${cur}" ]; then
      echo "  REFUSED ${cur}: parent is not a directory"
      STATUS=3; return 1
    fi
    if ! cur_real="$(canon "${cur}")"; then
      echo "  REFUSED ${cur}: failed to resolve parent directory"
      STATUS=3; return 1
    fi
    if [ "${cur_real}" != "${DATA_REAL}/${rel}" ]; then
      echo "  REFUSED ${cur}: redirected parent directory (${cur_real})"
      STATUS=3; return 1
    fi
    if is_exact_mountpoint "${cur_real}"; then
      echo "  REFUSED ${cur}: mounted parent directory (${cur_real})"
      STATUS=3; return 1
    fi
  done
  return 0
}

protected_reason() {  # prints why $1 must not be removed; checks the link itself, canonical target and mounts
  local dir_real link_path target_real c P mp
  case "$1" in *$'\n'*) echo "newline in path"; return 0 ;; esac
  if ! dir_real="$(canon "$(dirname -- "$1")")"; then
    echo "failed to resolve parent of $1"; return 0
  fi
  link_path="${dir_real}/$(basename -- "$1")"
  if ! target_real="$(canon "$1")"; then
    echo "failed to resolve $1"; return 0
  fi
  for c in "${link_path}" "${target_real}"; do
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
    if mp="$(mounted_at_or_under "$c")"; then
      echo "mountpoint ${mp} (${c})"; return 0
    fi
  done
  return 1
}

clean_data() {
  local D="${DATA_ROOT}" p g reason sz total=0 targets=()
  echo "data targets ($([ "${APPLY}" = 1 ] && echo apply || echo dry run)):"
  if parent_dir_safe media media/0; then
    [ "${KEEP_REALDATA}" = 1 ] || targets+=("${D}/media/0/realdata")
    targets+=("${D}/media/0/models" "${D}/media/0/osm")
  fi
  if parent_dir_safe local local/tmp; then
    targets+=("${D}/local/tmp"/*)
  fi
  if parent_dir_safe log; then
    targets+=("${D}/log"/*)
  fi
  for p in "${TIER2_DIRS[@]}"; do targets+=("${D}/${p}"); done
  for g in "${EXPERIMENT_GLOBS[@]}"; do targets+=("${D}"/$g); done
  targets+=("${CACHE_ROOT}/starpilot")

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
    if [ "${TEST_SANDBOX}" != 1 ]; then
      die "data cleanup needs root: sudo bash $0 --apply ..."
    fi
  fi
fi

[ "${NONBLOCK}" = 1 ] || report "pre-flight"
[ "${SERVICES}" = 1 ] && trim_services
[ "${DATA}" = 1 ] && clean_data
[ "${APPLY}" = 1 ] && [ "${NONBLOCK}" != 1 ] && report "post-flight"
exit "${STATUS}"
