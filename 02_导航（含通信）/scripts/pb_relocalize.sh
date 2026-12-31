#!/usr/bin/env bash
set -e
source "$(dirname -- "${BASH_SOURCE[0]}")/local_env.sh"
exec python3 "$RM_NAV_ROOT/scripts/auto_relocalize.py" "$@"
