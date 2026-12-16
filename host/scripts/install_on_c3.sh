#!/usr/bin/env bash
# Install the fsd-hybrid host services on a comma 3 / 3X (AGNOS) in place of openpilot.
#
#   bash host/scripts/install_on_c3.sh [--no-restart | --no-start]
#
#   (default)     install, stop openpilot and every Panda user, start comma.service (fsd-hybrid)
#   --no-restart  install only; openpilot keeps running until the next boot
#   --no-start    install, stop openpilot and every Panda user, verify that no process holds the
#                 Panda, and leave comma.service STOPPED: the exclusive window for flash_panda.py.
#                 Then flash, then: sudo systemctl start comma
#
# - runs as root (re-executes itself with sudo): adb shell is root, comma.service runs as User=comma,
#   so every runtime directory is created here and chowned to comma, and writability is checked as
#   comma BEFORE /data/continue.sh is replaced
# - copies host/, firmware/tools/ and any firmware/build/*.bin.signed to /data/fsd-hybrid
# - backs up /data/continue.sh once to /data/continue.sh.openpilot.bak
# - snapshots AdbEnabled / SshEnabled / GithubSshKeys / GithubUsername (only valid values, never
#   over a good backup) and refuses to switch unless ADB + SSH stay reachable
# Undo with host/scripts/rollback_openpilot.sh.
set -euo pipefail

if [ "$(id -u)" -ne 0 ]; then
  exec sudo -E bash "$0" "$@"
fi

INSTALL_DIR=/data/fsd-hybrid
CONTINUE=/data/continue.sh
BACKUP=/data/continue.sh.openpilot.bak
PARAMS=/data/params/d
PARAM_BACKUP="${INSTALL_DIR}/params_backup"
MARKER="# fsd-hybrid continue.sh"
RUN_USER=comma
SRC="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
SCRIPTS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MODE=restart
case "${1:-}" in
  "") ;;
  --no-restart) MODE=none ;;
  --no-start) MODE=stop ;;
  *) echo "usage: $0 [--no-restart | --no-start]" >&2; exit 2 ;;
esac

die() { echo "install_on_c3: error: $*" >&2; exit 1; }
[ -d /data ] || die "/data not found; run this on the comma device"
HAVE_USER=0; id "${RUN_USER}" >/dev/null 2>&1 && HAVE_USER=1

# shellcheck source=host/scripts/panda_users.sh
. "${SCRIPTS}/panda_users.sh"

# ---- 1. runtime directories + files
for d in "${INSTALL_DIR}" "${INSTALL_DIR}/sessions" "${INSTALL_DIR}/video_sessions" "${INSTALL_DIR}/logs" \
         "${PARAM_BACKUP}" "${INSTALL_DIR}/firmware" "${INSTALL_DIR}/firmware/build"; do
  mkdir -p "${d}"
done
if [ "$(cd "${SRC}" && pwd -P)" != "$(cd "${INSTALL_DIR}" && pwd -P)" ]; then
  for d in host firmware/tools; do
    rm -rf "${INSTALL_DIR}/${d}.new"
    cp -a "${SRC}/${d}" "${INSTALL_DIR}/${d}.new"
    rm -rf "${INSTALL_DIR}/${d}"
    mv "${INSTALL_DIR}/${d}.new" "${INSTALL_DIR}/${d}"
  done
  # Clear any older staged signed images so a stale artifact can never survive a reinstall
  rm -f "${INSTALL_DIR}"/firmware/build/*.bin.signed
  staged_imgs=0
  for img in "${SRC}"/firmware/build/*.bin.signed; do
    [ -f "${img}" ] || continue
    dst="${INSTALL_DIR}/firmware/build/$(basename "${img}")"
    cp -f "${img}" "${dst}.tmp"
    mv -f "${dst}.tmp" "${dst}"
    staged_imgs=$((staged_imgs + 1))
    echo "install_on_c3: staged ${dst} ($(sha256sum "${dst}" | awk '{print $1}'))"
  done
  if [ "${staged_imgs}" -eq 0 ]; then
    echo "install_on_c3: notice: no *.bin.signed in ${SRC}/firmware/build (cleared old staged images)"
  fi
fi
chmod +x "${INSTALL_DIR}"/host/scripts/*.sh

if [ "${HAVE_USER}" -eq 1 ]; then
  chown -R "${RUN_USER}:${RUN_USER}" "${INSTALL_DIR}"
  su -s /bin/bash "${RUN_USER}" -c "test -w '${INSTALL_DIR}/logs' && test -w '${INSTALL_DIR}/sessions' && \
test -w '${INSTALL_DIR}/video_sessions' && test -w '${INSTALL_DIR}'" \
    || die "${INSTALL_DIR} is not writable by ${RUN_USER}; /data/continue.sh left untouched"
else
  echo "install_on_c3: warning: user ${RUN_USER} not found; files stay owned by $(id -un)" >&2
fi

# ---- 2. SSH / ADB params: back up valid values only, never over a good backup
param_ok() {  # <name> <file>: AdbEnabled/SshEnabled must be "1", the others non-empty
  case "$1" in
    AdbEnabled|SshEnabled) [ -f "$2" ] && [ "$(cat "$2")" = "1" ] ;;
    *) [ -s "$2" ] ;;
  esac
}
for p in AdbEnabled SshEnabled GithubSshKeys GithubUsername; do
  if param_ok "${p}" "${PARAMS}/${p}"; then
    cp -p "${PARAMS}/${p}" "${PARAM_BACKUP}/${p}.tmp"
    mv -f "${PARAM_BACKUP}/${p}.tmp" "${PARAM_BACKUP}/${p}"
  elif [ -f "${PARAM_BACKUP}/${p}" ]; then
    echo "install_on_c3: ${p} is unset/invalid now; keeping the earlier backup"
  fi
done
mkdir -p "${PARAMS}"
for p in AdbEnabled SshEnabled; do
  if ! param_ok "${p}" "${PARAMS}/${p}"; then
    printf 1 > "${PARAMS}/${p}"
    echo "install_on_c3: set ${p}=1"
  fi
done
if ! [ -s "${PARAMS}/GithubSshKeys" ] && [ -s "${PARAM_BACKUP}/GithubSshKeys" ]; then
  cp -p "${PARAM_BACKUP}/GithubSshKeys" "${PARAMS}/GithubSshKeys"
fi
ensure_param_owner() {  # skip chown if already owned by RUN_USER: chown emits IN_ATTRIB -> AGNOS adb-param-watcher.path drops live ADB
  local f="$1" cur
  [ -f "${f}" ] || return 0
  cur="$(stat -c '%U:%G' "${f}" 2>/dev/null || true)"
  if [ "${cur}" != "${RUN_USER}:${RUN_USER}" ]; then
    chown "${RUN_USER}:${RUN_USER}" "${f}"
  fi
}
if [ "${HAVE_USER}" -eq 1 ]; then
  chown -R "${RUN_USER}:${RUN_USER}" "${PARAM_BACKUP}"
  [ -f "${PARAM_BACKUP}/GithubSshKeys" ] && chmod 600 "${PARAM_BACKUP}/GithubSshKeys"
  ensure_param_owner "${PARAMS}/AdbEnabled"
  ensure_param_owner "${PARAMS}/SshEnabled"
  ensure_param_owner "${PARAMS}/GithubSshKeys"
fi

# ---- 3. openpilot continue.sh backup
if [ -f "${CONTINUE}" ] && ! grep -qF "${MARKER}" "${CONTINUE}" && [ ! -f "${BACKUP}" ]; then
  cp -p "${CONTINUE}" "${BACKUP}.tmp"
  mv -f "${BACKUP}.tmp" "${BACKUP}"
  echo "install_on_c3: backed up ${CONTINUE} -> ${BACKUP}"
fi

# ---- 4. verify before switching: losing ADB/SSH or the rollback path locks the device out
param_ok AdbEnabled "${PARAMS}/AdbEnabled" || die "${PARAMS}/AdbEnabled is not 1"
param_ok SshEnabled "${PARAMS}/SshEnabled" || die "${PARAMS}/SshEnabled is not 1"
[ -r "${PARAMS}/GithubSshKeys" ] && [ -s "${PARAMS}/GithubSshKeys" ] \
  || die "${PARAMS}/GithubSshKeys is missing or empty (SSH would be unusable); set GitHub SSH keys first"
if [ "${HAVE_USER}" -eq 1 ]; then
  su -s /bin/bash "${RUN_USER}" -c "test -r '${PARAMS}/GithubSshKeys' && test -s '${PARAMS}/GithubSshKeys' && \
test -r '${PARAM_BACKUP}/GithubSshKeys' && test -s '${PARAM_BACKUP}/GithubSshKeys'" \
    || die "GithubSshKeys or its backup is not readable by ${RUN_USER}; /data/continue.sh left untouched"
fi
[ -s "${BACKUP}" ] || die "${BACKUP} does not exist: no openpilot continue.sh to roll back to"

# ---- 5. new continue.sh (runs as comma at every boot)
tmp="${CONTINUE}.fsd.tmp"
cat > "${tmp}" <<CONT
#!/usr/bin/env bash
${MARKER} (installed by host/scripts/install_on_c3.sh; undo: rollback_openpilot.sh)
# Keep ADB + SSH reachable whatever changed the params, then run the host services.
mkdir -p "${PARAMS}"
for p in AdbEnabled SshEnabled; do
  [ "\$(cat "${PARAMS}/\${p}" 2>/dev/null)" = "1" ] || printf 1 > "${PARAMS}/\${p}"
done
for p in GithubSshKeys GithubUsername; do
  if [ ! -s "${PARAMS}/\${p}" ] && [ -s "${PARAM_BACKUP}/\${p}" ]; then
    cp -p "${PARAM_BACKUP}/\${p}" "${PARAMS}/\${p}"
  fi
done
exec "${INSTALL_DIR}/host/scripts/run_services.sh"
CONT
chmod 755 "${tmp}"
bash -n "${tmp}"
[ "${HAVE_USER}" -eq 1 ] && chown "${RUN_USER}:${RUN_USER}" "${tmp}"
mv -f "${tmp}" "${CONTINUE}"
echo "install_on_c3: installed ${CONTINUE}"

# ---- 6. services
case "${MODE}" in
  none)
    echo "install_on_c3: --no-restart: openpilot keeps running until the next boot" ;;
  stop)
    stop_panda_users
    wait_no_panda_holders 15 || die "a process still holds the Panda (see above); do not flash"
    echo "install_on_c3: comma.service stopped and no process holds the Panda."
    echo "  next: cd ${INSTALL_DIR} && python3 -m host.flash_panda firmware/build/<image>.bin.signed"
    echo "  then: sudo systemctl start comma" ;;
  restart)
    stop_panda_users
    wait_no_panda_holders 15 || echo "install_on_c3: warning: Panda still held; starting anyway" >&2
    systemctl start comma.service
    echo "install_on_c3: comma.service started; logs in ${INSTALL_DIR}/logs, UI on 127.0.0.1:8088 (adb forward)" ;;
esac
