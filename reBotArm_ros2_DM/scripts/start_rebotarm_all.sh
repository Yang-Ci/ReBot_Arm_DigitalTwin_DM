#!/usr/bin/env bash
# Historical entry point. Never start a fake driver alongside the real DM.
set -Eeuo pipefail
ROOT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
exec "${ROOT_DIR}/rebotarm" start all "use_rviz:=${USE_RVIZ:-false}" "$@"
