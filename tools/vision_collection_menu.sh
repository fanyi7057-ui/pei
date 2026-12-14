#!/usr/bin/env bash
set -u
TOOLS="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)" || exit 1
printf '\n1. 原地每5秒拍照（零轮速、腿高0.15、低头25度）\n2. 完整比赛录像（自动跳台＋巡线、环岛、横道、终点）\n3. 普通巡线录像（不跳台）\n0. 返回\n'
read -r -p '请选择：' choice || exit 0
case "$choice" in
  1) bash "$TOOLS/camera_capture_menu.sh" ;;
  2|3)
    root="$(cd -- "$TOOLS/.." && pwd -P)" || exit 1
    export PATROL_RECORD_DIR="$root/log/driving_capture/$(date +%Y%m%d_%H%M%S)_$$"
    printf '本次采集目录：%s\n' "$PATROL_RECORD_DIR"
    mode=--real
    if [[ "$choice" == 2 ]]; then
      mode=--steps
      if ! grep -q -- '--steps)' "$TOOLS/patrol_test_menu.sh"; then
        printf '巡线子菜单版本过旧，无法启用跳台，请完整更新 tools 目录。\n'
        exit 1
      fi
    fi
    bash "$TOOLS/patrol_test_menu.sh" "$mode" ;;
  *) exit 0 ;;
esac
