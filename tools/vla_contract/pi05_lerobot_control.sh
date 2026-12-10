#!/usr/bin/env bash
# 当前8000步LeRobot权重复用既有真机推理、相机采集和执行程序。
set -euo pipefail
task_root=/home/mips/piper_ros
profile="$task_root/config/pi05_checkpoint008000_lerobot_runtime.json"
mode="${1:-}"
if (($#)); then shift; fi
case "$mode" in
  prepare|observe|infer|timed) ;;
  *) echo '用法：bash pi05_lerobot_control.sh prepare（加载预热）| observe（只读真机观测推理）| infer（一个动作块）| timed [--duration-seconds 秒数]；其余参数传给原执行程序。' >&2; exit 2 ;;
esac
runtime_python="$(/usr/bin/python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["python"])' "$profile")"
site="$("$runtime_python" -c 'import sysconfig; print(sysconfig.get_paths()["purelib"])')"
wall_timeout="${PIPER_LEROBOT_TIMEOUT_SECONDS:-300}"
if [[ ! "$wall_timeout" =~ ^[0-9]+$ ]] || ((wall_timeout<120)); then
  echo 'PIPER_LEROBOT_TIMEOUT_SECONDS须为不小于120的整数秒，包含权重核验、加载和预热。' >&2; exit 2
fi
export PYTHONPATH="$task_root/src/piper:$task_root/tools/vla_contract"
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
export HF_HUB_OFFLINE=1 HF_DATASETS_OFFLINE=1 TRANSFORMERS_OFFLINE=1 WANDB_MODE=disabled TOKENIZERS_PARALLELISM=false
export OMP_NUM_THREADS=4 OPENBLAS_NUM_THREADS=1
export LD_LIBRARY_PATH="$site/torch/lib"
for library_dir in "$site"/nvidia/*/lib; do
  if [[ -d "$library_dir" ]]; then export LD_LIBRARY_PATH="$LD_LIBRARY_PATH:$library_dir"; fi
done
stamp="$(TZ=Asia/Shanghai /usr/bin/date +%Y%m%d_%H%M%S)"
base="$task_root/.offline/real008000_lerobot"
mkdir -p "$base" "$task_root/.offline/real17999"
output="$base/${mode}_${stamp}"
entry="$task_root/tools/vla_contract/run_pi05_real_once.py"
args=()
case "$mode" in
  prepare) args+=(--prepare-only) ;;
  observe) args+=(--inference-only) ;;
  timed) entry="$task_root/tools/vla_contract/run_pi05_real_timed.py" ;;
esac
exec /usr/bin/timeout --signal=TERM --kill-after=5s "${wall_timeout}s" "$runtime_python" -u "$entry" \
  --output-dir "$output" --profile "$profile" "${args[@]}" "$@"
