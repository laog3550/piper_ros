#!/usr/bin/env bash
# 单台相机一次性启动与出帧观测；不操作 USB，不自动重试，不影响其他相机。
set -euo pipefail
task_root=/home/mips/piper_ros
role="${1:-}"
seconds="${2:-12}"
profile="${3:-$task_root/config/camera_source_profile.pi05_runtime_20261213_v1.json}"
first_timeout="${4:-8}"
case "$role" in
  left_wrist|right_wrist|top) ;;
  *) echo '用法：safe_camera_recovery.sh left_wrist|right_wrist|top [观测秒数] [相机来源配置] [首帧超时秒数]' >&2; exit 2 ;;
esac
if ! awk -v s="$seconds" 'BEGIN{exit !(s>=5 && s<=60)}'; then
  echo '观测秒数须为 5～60 的数值。' >&2; exit 2
fi
if ! awk -v f="$first_timeout" -v s="$seconds" 'BEGIN{exit !(f>=3 && f<=s)}'; then
  echo '首帧超时须为 3 秒到观测秒数之间的数值。' >&2; exit 2
fi
if pgrep -af "camera:=$role" | grep -v 'safe_camera_recovery.sh' >/dev/null; then
  echo "$role 已有相机进程中运行；本脚本不重复启动，也不影响其他相机。" >&2
  exit 4
fi
stamp="$(TZ=Asia/Shanghai /usr/bin/date +%Y%m%d_%H%M%S)"
out="$task_root/.offline/camera_recovery_${stamp}_${role}"
mkdir -p "$out"
unset PYTHONPATH LD_LIBRARY_PATH
# ROS 的 setup.bash 会引用未定义的 AMENT_TRACE_SETUP_FILES；source 期间先关闭 -u。
set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source "$task_root/install/setup.bash"
set -u
export PYTHONNOUSERSITE=1
export PYTHONDONTWRITEBYTECODE=1
export FASTRTPS_DEFAULT_PROFILES_FILE="$task_root/config/collection_fastdds.xml"
export FASTDDS_DEFAULT_PROFILES_FILE="$FASTRTPS_DEFAULT_PROFILES_FILE"
setsid /usr/bin/python3 /opt/ros/humble/bin/ros2 launch piper start_cameras.launch.py \
  camera:="$role" camera_fps:=15 top_fps:=30 enable_depth:=false top_fps_lock:=false \
  camera_sync:=standalone orbbec_uvc_backend:=v4l2 \
  >"$out/launch.log" 2>&1 &
pid=$!
printf '%s\n' "$pid" > "$out/launch.pid"
set +e
/usr/bin/python3 "$task_root/tools/episode_recorder/camera_watchdog.py" \
  --profile "$profile" --roles "$role" --seconds "$seconds" \
  --first-frame-timeout-s "$first_timeout" \
  --output "$out/health.json" >"$out/watchdog.log" 2>&1
status=$?
set -e
if (( status != 0 )); then
  # 只结束本次启动的进程组；不触碰 USB、Hub、其他相机或系统服务。
  kill -INT -- "-$pid" 2>/dev/null || true
  for _ in 1 2 3 4 5; do
    if ! kill -0 "$pid" 2>/dev/null; then break; fi
    sleep 1
  done
  kill -TERM -- "-$pid" 2>/dev/null || true
  printf '{"role":"%s","status":"no_frames","launch_pid":%s,"usb_reset":false,"retry":false,"evidence":"%s"}\n' \
    "$role" "$pid" "$out" > "$out/result.json"
  echo "$role 启动后未通过出帧观测，已停止本次进程；未复位 USB，未自动重试。证据：$out" >&2
  exit 3
fi
printf '{"role":"%s","status":"healthy","launch_pid":%s,"usb_reset":false,"retry":false,"evidence":"%s"}\n' \
  "$role" "$pid" "$out" > "$out/result.json"
echo "$role 已出帧，保持运行；launch_pid=$pid，证据：$out"
