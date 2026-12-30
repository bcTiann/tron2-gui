#!/bin/bash
set -eu
cd "$(dirname "$0")"
export PATH="$HOME/.local/bin:/opt/homebrew/bin:/usr/local/bin:$PATH"
if ! command -v uv >/dev/null 2>&1; then
    echo "请先安装 uv / Install uv first"
    echo "https://docs.astral.sh/uv/getting-started/installation/"
    exit 1
fi
if [ "${1:-}" = --full ]; then
    # A private shortcut may supply a robot profile. Connection still requires a click.
    mode=3
    host="${2:?Controller address required}"
    sn="${3:?Software ID required}"
    [[ "$sn" =~ ^DACH_TRON2B_[A-Za-z0-9_-]+$ ]] || { echo "请核对设备编号 / Invalid controller ID"; exit 1; }
else
    echo "Tron2 GUI  ·  移动双臂 / Mobile"
    echo "  1  离线预览 / Offline"
    echo "  2  只读反馈 / Read only"
    echo "  3  整机控制 · 双臂、头部、夹爪、底盘、升降 / Full control"
    echo "  4  仅底盘和升降 / Chassis and lift only"
    read -r -p "选择 / Mode [1] " mode
fi
case "${mode:-1}" in
    1) set -- --mobile --offline ;;
    2|3|4)
        if [ "${1:-}" != --full ]; then
            read -r -p "主控地址 / Controller [${TRON2_ROBOT_HOST:-}] " host
            host="${host:-${TRON2_ROBOT_HOST:-}}"
            [ -n "$host" ] || { echo "请提供主控地址 / Controller host required"; exit 1; }
            default_id="${TRON2_LOCAL_DEFAULT_ID:-}"
            prompt="完整软件编号 / Software ID (DACH_TRON2B_...)"
            if [ -n "$default_id" ]; then
                prompt="完整软件编号 / Software ID [$default_id]"
            fi
            while true; do
                read -r -p "$prompt " sn || exit 1
                sn="${sn:-$default_id}"
                if [[ "$sn" =~ ^DACH_TRON2B_[A-Za-z0-9_-]+$ ]] ||
                   { [ "$mode" = 2 ] && [[ "$sn" =~ ^DACH_TRON2A_[A-Za-z0-9_-]+$ ]]; }; then
                    break
                fi
                echo "请重新输入完整编号，整机控制需要 DACH_TRON2B_ 前缀 / Retry with the full software ID"
            done
        fi
        export NO_PROXY="localhost,127.0.0.1,$host,${NO_PROXY:-}" no_proxy="localhost,127.0.0.1,$host,${no_proxy:-}"
        set -- --mobile --robot-host "$host" --robot-id "$sn"
        if [ "$mode" = 2 ]; then
            set -- "$@" --read-only
        elif [ "$mode" = 3 ]; then
            set -- "$@" --enable-motion
        else
            set -- "$@" --enable-mobile
        fi
        echo "打开页面后点击「连接真机」 / Click Connect in the browser."
        ;;
    *) echo "无效选项 / Invalid mode"; exit 1 ;;
esac
if [ "$mode" = 3 ]; then
    planner="${TRON2_PLANNER_EXEC:-$HOME/.local/share/tron2-limx-arm64-b/studio-plan}"
    if [ -x "$planner" ] || [ -n "${TRON2_PLANNER_EXEC:-}" ]; then
        set -- "$@" --planner-exec "$planner"
    else
        echo "未配置本地 MoveP / MoveL 预览器 · Set TRON2_PLANNER_EXEC to enable MoveP / MoveL"
    fi
fi
if [ "${STUDIO_NO_BROWSER:-0}" = 1 ]; then set -- "$@" --no-browser; fi
exec uv run --locked tron2-gui --port "${TRON2_GUI_PORT:-8836}" "$@"
