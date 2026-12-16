#!/usr/bin/env bash
# Sourced by install_on_c3.sh and rollback_openpilot.sh (run as root): stop everything that can hold
# the Panda, and prove nothing does.
#
# Patterns use a [x] bracket so pkill never matches its own command line (or a sudo parent).

PANDA_USER_PATTERNS=(
  'panda[d]' 'board[d]' 'manager[.]py' 'launch_openpilo[t]' 'launch_chffrplu[s]'
  'host[.]monitor_daemon' 'host[.]web_ui' 'host[.]video_recorder' 'host/scripts/run_service[s]'
)

stop_panda_users() {
  if command -v systemctl >/dev/null 2>&1; then
    if systemctl list-unit-files comma.service 2>/dev/null | grep -q 'comma\.service'; then
      if ! systemctl stop comma.service; then
        echo "Failed to stop comma.service" >&2
        return 1
      fi
      if systemctl is-active --quiet comma.service; then
        echo "comma.service is still active after stop" >&2
        return 1
      fi
    elif systemctl is-active --quiet comma 2>/dev/null; then
      if ! systemctl stop comma || systemctl is-active --quiet comma; then
        echo "Failed to stop comma unit" >&2
        return 1
      fi
    fi
  fi
  if id comma >/dev/null 2>&1; then
    su -s /bin/bash comma -c "tmux kill-session -t comma 2>/dev/null || true"
  fi
  tmux kill-session -t comma 2>/dev/null || true
  local pat
  for pat in "${PANDA_USER_PATTERNS[@]}"; do pkill -f "${pat}" 2>/dev/null || true; done
  sleep 2
  for pat in "${PANDA_USER_PATTERNS[@]}"; do pkill -9 -f "${pat}" 2>/dev/null || true; done
}

# Device nodes of every attached comma Panda (USB VID 3801); /dev/spidev0.0 only when there is none
# (a C3 also has spidev0.0, unused by its USB Dos Panda).
panda_nodes() {
  local dev found=0
  for dev in /sys/bus/usb/devices/*; do
    [ "$(cat "${dev}/idVendor" 2>/dev/null)" = "3801" ] || continue
    printf '/dev/bus/usb/%03d/%03d\n' "$(cat "${dev}/busnum")" "$(cat "${dev}/devnum")"
    found=1
  done
  if [ "${found}" -eq 0 ] && [ -e /dev/spidev0.0 ]; then echo /dev/spidev0.0; fi
}

# PIDs with an open descriptor on a Panda node (needs root to see other users' /proc/<pid>/fd).
panda_holders() {
  local nodes fd target pid
  nodes="$(panda_nodes)"
  [ -n "${nodes}" ] || return 0
  for fd in /proc/[0-9]*/fd/*; do
    target="$(readlink "${fd}" 2>/dev/null)" || continue
    if printf '%s\n' "${nodes}" | grep -qxF -- "${target}"; then
      pid="${fd#/proc/}"; echo "${pid%%/*}"
    fi
  done | sort -u
}

wait_no_panda_holders() {  # <timeout_s>: 0 when at least one Panda node exists and no process holds it
  local deadline=$((SECONDS + ${1:-10})) nodes holders
  while :; do
    nodes="$(panda_nodes)"
    if [ -z "${nodes}" ]; then
      if [ "${SECONDS}" -ge "${deadline}" ]; then
        echo "No Panda device node found (neither USB VID 3801 nor /dev/spidev0.0); cannot verify exclusive access" >&2
        return 1
      fi
      sleep 1
      continue
    fi
    holders="$(panda_holders)"
    [ -z "${holders}" ] && return 0
    if [ "${SECONDS}" -ge "${deadline}" ]; then
      echo "Panda still held by:" >&2
      for pid in ${holders}; do echo "  ${pid}: $(tr '\0' ' ' < "/proc/${pid}/cmdline" 2>/dev/null)" >&2; done
      return 1
    fi
    sleep 1
  done
}
