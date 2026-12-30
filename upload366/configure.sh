#!/usr/bin/env bash
# Run on the robot in the same native account used for recording.
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
raw="$HOME/robot_workspace/shared/raw-tools/upload-raw"
if [[ $EUID == 0 || -e /.dockerenv || ! -r /proc/1/comm || "$(< /proc/1/comm)" != systemd ]]; then
    echo '请先登录机器人原生普通采集账号，不能使用临时容器或 root。' >&2
    exit 1
fi
if [[ ! -f "$raw" ]]; then
    umask 077
    installer="$(mktemp)"
    trap 'rm -f -- "$installer"' EXIT
    curl -fsS --retry 2 --connect-timeout 12 --max-time 90 \
        https://robotin-1301860064.cos.ap-guangzhou.myqcloud.com/ZJZ/install -o "$installer"
    printf '%s  %s\n' 14b0ece306177d5c5ca0e6fd7836bf15cf4c94794835ac544ad4be4903bf329b "$installer" |
        sha256sum -c --status - || { echo '安装入口校验失败，请联系维护人员。' >&2; exit 1; }
    bash "$installer"
fi
/usr/bin/python3 -IBu "$here/afterq366.py" check
"$raw" --check-auth
echo '已通过组件和授权检查。首次试采请确认接单及 F、Q 交接提示。'
