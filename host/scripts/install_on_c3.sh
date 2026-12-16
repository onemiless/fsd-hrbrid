#!/usr/bin/env bash
# Install the fsd-hybrid host services on a comma 3 / 3X (AGNOS) in place of openpilot.
#
#   bash host/scripts/install_on_c3.sh [--no-restart]
#
# - copies host/ and firmware/tools/ to /data/fsd-hybrid (when run from another checkout)
# - backs up /data/continue.sh once to /data/continue.sh.openpilot.bak (idempotent)
# - snapshots AdbEnabled / SshEnabled / GithubSshKeys / GithubUsername so the new continue.sh can
#   restore them: /usr/comma/comma.sh needs /data/continue.sh, and losing these params locks you out
# - installs a new /data/continue.sh that execs run_services.sh
# - stops the openpilot tmux session and restarts comma.service
# Undo with host/scripts/rollback_openpilot.sh.
set -euo pipefail

INSTALL_DIR=/data/fsd-hybrid
CONTINUE=/data/continue.sh
BACKUP=/data/continue.sh.openpilot.bak
PARAMS=/data/params/d
PARAM_BACKUP="${INSTALL_DIR}/params_backup"
MARKER="# fsd-hybrid continue.sh"
SRC="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
RESTART=1
[ "${1:-}" = "--no-restart" ] && RESTART=0

[ -d /data ] || { echo "install_on_c3: /data not found; run this on the comma device" >&2; exit 1; }
SUDO=""; [ "$(id -u)" -ne 0 ] && SUDO="sudo"

mkdir -p "${INSTALL_DIR}" "${PARAM_BACKUP}"
if [ "$(cd "${SRC}" && pwd -P)" != "$(cd "${INSTALL_DIR}" && pwd -P)" ]; then
  for d in host firmware/tools; do
    mkdir -p "${INSTALL_DIR}/$(dirname "${d}")"
    rm -rf "${INSTALL_DIR}/${d}.new"
    cp -a "${SRC}/${d}" "${INSTALL_DIR}/${d}.new"
    rm -rf "${INSTALL_DIR}/${d}"
    mv "${INSTALL_DIR}/${d}.new" "${INSTALL_DIR}/${d}"
  done
fi
chmod +x "${INSTALL_DIR}"/host/scripts/*.sh

for p in AdbEnabled SshEnabled GithubSshKeys GithubUsername; do
  if [ -f "${PARAMS}/${p}" ]; then cp -p "${PARAMS}/${p}" "${PARAM_BACKUP}/${p}"; fi
done

if [ -f "${CONTINUE}" ] && ! grep -qF "${MARKER}" "${CONTINUE}"; then
  if [ ! -f "${BACKUP}" ]; then
    cp -p "${CONTINUE}" "${BACKUP}"
    echo "install_on_c3: backed up ${CONTINUE} -> ${BACKUP}"
  fi
elif [ ! -f "${BACKUP}" ]; then
  echo "install_on_c3: warning: no openpilot continue.sh backup exists (rollback will have nothing to restore)" >&2
fi

tmp="${CONTINUE}.fsd.tmp"
cat > "${tmp}" <<CONT
#!/usr/bin/env bash
${MARKER} (installed by host/scripts/install_on_c3.sh; undo: rollback_openpilot.sh)
# Restore the SSH/ADB params AGNOS needs if anything removed them, then run the host services.
for p in AdbEnabled SshEnabled GithubSshKeys GithubUsername; do
  if [ -f "${PARAM_BACKUP}/\${p}" ] && [ ! -s "${PARAMS}/\${p}" ]; then
    mkdir -p "${PARAMS}" && cp -p "${PARAM_BACKUP}/\${p}" "${PARAMS}/\${p}"
  fi
done
exec "${INSTALL_DIR}/host/scripts/run_services.sh"
CONT
chmod 755 "${tmp}"
bash -n "${tmp}"
mv -f "${tmp}" "${CONTINUE}"
echo "install_on_c3: installed ${CONTINUE}"

if [ "${RESTART}" -eq 1 ]; then
  tmux kill-session -t comma 2>/dev/null || true
  pkill -f "/data/openpilot/" 2>/dev/null || true
  ${SUDO} systemctl restart comma.service
  echo "install_on_c3: comma.service restarted; logs in ${INSTALL_DIR}/logs, UI on port 8088"
fi
