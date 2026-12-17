#!/usr/bin/env bash
# V16测试子菜单；普通巡线V11，保留偏航C++修复，加载本包。
set -u
PATROL_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)" || exit 1
PATROL_WS="$PATROL_ROOT/ros2_ws"
PATROL_LAUNCH="$PATROL_WS/src/wheel_robot/launch/patrol_test.launch.py"
PATROL_PID=""

cleanup_patrol() {
  if [[ -n "$PATROL_PID" ]] && kill -0 "$PATROL_PID" 2>/dev/null; then
    # Only signal the new setsid process group created below, never killall.
    kill -INT -- "-$PATROL_PID" 2>/dev/null || true
    for _ in {1..50}; do
      kill -0 "$PATROL_PID" 2>/dev/null || break
      sleep 0.1
    done
    if kill -0 "$PATROL_PID" 2>/dev/null; then
      kill -TERM -- "-$PATROL_PID" 2>/dev/null || true
    fi
  fi
  if [[ -n "$PATROL_PID" ]]; then
    wait "$PATROL_PID" 2>/dev/null || true
    PATROL_PID=""
  fi
}
trap cleanup_patrol EXIT
trap 'exit 130' INT TERM

if [[ ! -t 0 ]]; then
  printf '本菜单需要交互终端，拒绝无终端启动。\n'
  exit 1
fi
source "$PATROL_ROOT/tools/workspace_env.sh" || exit 1
two_load_workspace || exit 1
if ! python3 -c 'import cv2; import numpy; import yaml; from wheel_robot.msg import StepDetection'; then
  printf '缺少OpenCV/numpy或原包已生成的ROS消息，未启动测试。\n'
  exit 1
fi
export DISPLAY=:0
export XAUTHORITY=/home/orangepi/.Xauthority
export QT_X11_NO_MITSHM=1
if ! xset q >/dev/null 2>&1; then
  printf '车载屏幕连接失败，未启动测试；请检查HDMI桌面及Xauthority。\n'
  exit 1
fi
printf '小车屏幕连接正常。实时参数：%s\n' "$PATROL_WS/src/wheel_robot/config/patrol_test.yaml"
if ! command -v setsid >/dev/null || ! command -v timeout >/dev/null; then
  printf '缺少Ubuntu标准工具setsid/timeout，未启动。\n'
  exit 1
fi
patrol_nodes="$(timeout 5 ros2 node list 2>/dev/null)" || { printf 'ROS节点查询失败，未启动。\n'; exit 1; }
if [[ "$patrol_nodes" == *"/wheelleg_vision_race"* || "$patrol_nodes" == *"/wl_base_node"* || "$patrol_nodes" == *"/wheelleg_stand_only"* ]]; then
  printf '已有比赛或底盘节点在运行，请先在原终端Ctrl+C退出；禁止两个程序抢/cmd_vel。\n'
  exit 1
fi
if [[ "${1:-}" == --steps ]]; then
  if [[ "$patrol_nodes" == *"/step_detector"* || "$patrol_nodes" == *"/astra_camera"* ]]; then
    printf '已有深度相机或台阶检测节点，请先退出，避免重复发布。\n'
    exit 1
  fi
  PATROL_LAUNCH="$PATROL_WS/src/wheel_robot/launch/patrol_steps.launch.py"
  for required in "$PATROL_LAUNCH" "$PATROL_WS/src/wheel_robot/scripts/patrol_step_bridge.py"; do
    [[ -s "$required" ]] || { printf '缺少跳台文件 %s，未启动。\n' "$required"; exit 1; }
  done
  if ! grep -q 'PATROL_STEPS' "$PATROL_WS/src/wheel_robot/launch/patrol_test.launch.py" ||
     ! grep -q 'li_511_motion' "$PATROL_WS/src/wheel_robot/scripts/patrol_contour_test.py" ||
     ! grep -q 'TAKEOFF_ADVANCE_M' "$PATROL_WS/src/wheel_robot/scripts/patrol_step_bridge.py" ||
     ! grep -q 'def delay_distance' "$PATROL_WS/src/wheel_robot/scripts/icn.py"; then
    printf '启动文件或控制器版本不支持跳台，未启动，请完整更新。\n'
    exit 1
  fi
  printf 'J9 完整比赛采用 li-5.11 跳台。对准台阶后接近，实测行程达标后开始延迟，接近位置上限优先起跳，落地找线后恢复巡线。请完成调零、使能、清场，保持遥控急停可用。跳台中断后须回到起点按3重置。\n'
else
  printf '\n===== V16巡线＋环岛＋横道/终点（普通巡线V11，不执行台阶）=====\n'
fi
case "${1:-}" in
  --steps) patrol_option=3 ;;
  --dry) patrol_option=1 ;;
  --real) patrol_option=2 ;;
  *) printf '1. 视觉干跑，不启动底盘\n2. 实车测试（按实时开关）\n0. 退出\n'
     read -r -p '请选择：' patrol_option ;;
esac
case "$patrol_option" in
  3)
    read -r -p '确认台阶、深度相机和急停均就绪，1启用自动跳台，其他取消：' patrol_confirm
    [[ "$patrol_confirm" == 1 ]] || exit 0
    patrol_motion=true; patrol_base=true ;;
  1) patrol_motion=false; patrol_base=false ;;
  2)
    printf '当前入口：合格虚线单帧锁存，沿当前主链接近，真实发散左支短时锁存，前进0.12米后交接左探，不要求交接帧再次完整识别；已确认入口受0.35秒/0.20米边界保护，未确认入口丢主链仍取消候选；前进距离和左探上限以patrol_test.yaml为准；不再先5后4。按patrol_test.yaml运行：可信远弯提前减速、连续可信反向弯衔接；普通0.65m/s，确认环内1.3倍；台阶1/2仅占位跳过；失败/30或45秒控制预算到期只重找当前环岛。前方横道5条纹连续2帧先减速至0.20m/s，近景至少5条黑条连续3帧后立即停车3秒，恢复巡线且5秒内防重复；普通巡线可独立停车，入环/绕环/出环阶段屏蔽；停车不补记环岛完成；两圈环岛与横道凭据齐全后，第二次合法横道也先停3秒，再走1m结束。丢线软边界先低速恢复，最终故障保护仍在；不跳台阶。先将环内倍率设1.0对照检查，再决定是否1.3；完成调零/使能、清场并保持遥控急停可用。\n'
    read -r -p '确认在安全普通赛道测试：1继续，其他取消：' patrol_confirm
    [[ "$patrol_confirm" == 1 ]] || exit 0
    patrol_motion=true; patrol_base=true ;;
  *) exit 0 ;;
esac
if [[ -n "${PATROL_RECORD_DIR:-}" ]]; then
  printf '录像已选，输出目录 %s\n' "$PATROL_RECORD_DIR"
fi
set +m
setsid ros2 launch "$PATROL_LAUNCH" enable_motion:="$patrol_motion" start_base:="$patrol_base" &
PATROL_PID=$!
printf '\n启动后先站立等待。看到“已站立”再输入：\n1 开始/继续当前任务；2 停车并保留阶段；3 清零任务，从起点重跑（仍等待1）；0 退出。Ctrl+C也会退出。\n'
while kill -0 "$PATROL_PID" 2>/dev/null; do
  patrol_command=""
  if ! read -r -t 1 patrol_command; then
    continue
  fi
  case "$patrol_command" in
    1) timeout 5 ros2 topic pub --once /race_start_confirm std_msgs/msg/Bool '{data: true}' || printf '开始确认发送失败，请查看测试日志。\n' ;;
    2) timeout 5 ros2 topic pub --once /patrol_test_stop std_msgs/msg/Bool '{data: true}' || printf '停车话题发送失败，请立即使用遥控急停或Ctrl+C。\n' ;;
    3) timeout 5 ros2 topic pub --once /patrol_test_reset_course std_msgs/msg/Bool '{data: true}' || printf '新场重置发送失败，请先急停再检查。\n' ;;
    0) break ;;
    '') ;;
    *) printf '输入1继续、2暂停、3从起点重置、0退出。\n' ;;
  esac
done
