#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
status=0
bash scripts/build_firmware.sh build "$@" || status=$?
printf '\nPress Enter to close...'
read -r _ || true
exit "$status"
