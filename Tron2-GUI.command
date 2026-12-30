#!/bin/bash
# One launcher for fixed and mobile workspaces. Local configuration stays outside Git.
set -eu
cd "$(dirname "$0")"
export PATH="$HOME/.local/bin:/opt/homebrew/bin:/usr/local/bin:$PATH"
command -v uv >/dev/null || { echo "请先安装 uv / Install uv first: https://docs.astral.sh/uv/"; exit 1; }
echo "Tron2 GUI   A 固定双臂 / Fixed   ·   B 移动双臂 / Mobile"
echo "  1   A 离线 / Offline"
echo "  2   B 离线 / Offline"
echo "  3   真机只读 / Read only"
echo "  4   真机控制 / Full control"
echo "  5   仅底盘和升降 / Chassis and lift only"
read -r -p "选择 / Mode [1] " mode
profiles="${TRON2_GUI_PROFILES:-$HOME/.config/tron2-gui/robots.json}"
run=(uv run --locked)
case "${mode:-1}" in
  1) set -- --offline ;;
  2) set -- --offline --mobile ;;
  3|4|5)
    host="${TRON2_ROBOT_HOST:-}"
    read -r -p "主控地址 / Controller [$host] " address
    host="${address:-$host}"
    [ -n "$host" ] || { echo "请提供主控地址 / Controller host required"; exit 1; }
    read -r -p "设备编号，回车自动识别 / Full ID [auto] " sn
    set -- --studio-sources --robot-host "$host"
    if [ -z "$sn" ]; then set -- "$@" --detect; else set -- "$@" --robot-id "$sn"; fi
    case "$mode" in
      3) set -- "$@" --read-only ;;
      4) set -- "$@" --enable-motion ;;
      5) set -- "$@" --enable-mobile ;;
    esac
    if [ -f "$profiles" ]; then
      set -- "$@" --profiles "$profiles"
      run+=(--extra camera)
    fi
    export NO_PROXY="localhost,127.0.0.1,$host,${NO_PROXY:-}" no_proxy="localhost,127.0.0.1,$host,${no_proxy:-}"
    echo "进入工作空间后点击连接真机 / Click Connect robot in the workspace."
    ;;
  *) echo "无效选项 / Invalid mode"; exit 1 ;;
esac
exec "${run[@]}" tron2-gui --port "${TRON2_GUI_PORT:-8767}" "$@"
