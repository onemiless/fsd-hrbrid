#!/usr/bin/env bash
# Stop the fsd-hybrid host services and restore openpilot's /data/continue.sh.
#
#   bash host/scripts/rollback_openpilot.sh [--no-restart]
set -euo pipefail

CONTINUE=/data/continue.sh
BACKUP=/data/continue.sh.openpilot.bak
PARAMS=/data/params/d
PARAM_BACKUP=/data/fsd-hybrid/params_backup
RESTART=1
[ "${1:-}" = "--no-restart" ] && RESTART=0
SUDO=""; [ "$(id -u)" -ne 0 ] && SUDO="sudo"

if [ ! -f "${BACKUP}" ]; then
  echo "rollback_openpilot: ${BACKUP} not found; leaving ${CONTINUE} untouched" >&2
  exit 1
fi

pkill -f "host/scripts/run_services.sh" 2>/dev/null || true
pkill -f "host\.(monitor_daemon|web_ui|video_recorder)" 2>/dev/null || true

cp -p "${BACKUP}" "${CONTINUE}.rollback.tmp"
mv -f "${CONTINUE}.rollback.tmp" "${CONTINUE}"
chmod 755 "${CONTINUE}"
echo "rollback_openpilot: restored ${CONTINUE} from ${BACKUP}"

for p in AdbEnabled SshEnabled GithubSshKeys GithubUsername; do
  if [ -f "${PARAM_BACKUP}/${p}" ] && [ ! -s "${PARAMS}/${p}" ]; then
    cp -p "${PARAM_BACKUP}/${p}" "${PARAMS}/${p}"
  fi
done

if [ "${RESTART}" -eq 1 ]; then
  ${SUDO} systemctl restart comma.service
  echo "rollback_openpilot: comma.service restarted (openpilot)"
fi
