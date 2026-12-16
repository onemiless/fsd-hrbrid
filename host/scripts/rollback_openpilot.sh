#!/usr/bin/env bash
# Stop the fsd-hybrid host services and restore openpilot's /data/continue.sh.
#
#   bash host/scripts/rollback_openpilot.sh [--no-restart]
set -euo pipefail

if [ "$(id -u)" -ne 0 ]; then
  exec sudo -E bash "$0" "$@"
fi

CONTINUE=/data/continue.sh
BACKUP=/data/continue.sh.openpilot.bak
PARAMS=/data/params/d
PARAM_BACKUP=/data/fsd-hybrid/params_backup
SCRIPTS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RESTART=1
[ "${1:-}" = "--no-restart" ] && RESTART=0

# shellcheck source=host/scripts/panda_users.sh
. "${SCRIPTS}/panda_users.sh"

if [ ! -s "${BACKUP}" ]; then
  echo "rollback_openpilot: ${BACKUP} not found; leaving ${CONTINUE} untouched" >&2
  exit 1
fi

# comma.service + the comma user's tmux session (adb shell is root: a plain tmux kill misses it)
stop_panda_users

cp -p "${BACKUP}" "${CONTINUE}.rollback.tmp"
chmod 755 "${CONTINUE}.rollback.tmp"
mv -f "${CONTINUE}.rollback.tmp" "${CONTINUE}"
echo "rollback_openpilot: restored ${CONTINUE} from ${BACKUP}"

mkdir -p "${PARAMS}"
for p in AdbEnabled SshEnabled; do
  [ "$(cat "${PARAMS}/${p}" 2>/dev/null)" = "1" ] || printf 1 > "${PARAMS}/${p}"
done
for p in GithubSshKeys GithubUsername; do
  if [ -s "${PARAM_BACKUP}/${p}" ] && [ ! -s "${PARAMS}/${p}" ]; then
    cp -p "${PARAM_BACKUP}/${p}" "${PARAMS}/${p}"
  fi
done

if [ "${RESTART}" -eq 1 ]; then
  systemctl start comma.service
  echo "rollback_openpilot: comma.service started (openpilot)"
else
  echo "rollback_openpilot: comma.service left stopped; start it with: sudo systemctl start comma"
fi
