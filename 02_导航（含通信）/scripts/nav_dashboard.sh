#!/usr/bin/env bash
# 独立只读实时导航看板。请在机器人 Ubuntu 桌面会话的终端里运行；
# 本脚本不启动雷达、导航或底盘节点，需要 pb_real_nav 已在另一终端运行。
set -eo pipefail

source "$(dirname -- "${BASH_SOURCE[0]}")/local_env.sh"

exec python3 "$RM_NAV_ROOT/tools/nav_live_dashboard.py" "$@"
