#!/usr/bin/env bash
# checkpoint17999 的推理、回位与软件急停入口。
set -euo pipefail
task_root=/home/mips/piper_ros
export PATH=/usr/bin:/bin:/home/mips/.local/bin
mode="${1:-}"
shift || true
export PYTHONPATH="$task_root/src/piper:$task_root/tools/vla_contract"
case "$mode" in
  initial)
    exec /usr/bin/python3 "$task_root/tools/vla_contract/pi05_return.py" --after-inference "$@"
    ;;
  recover)
    exec /usr/bin/python3 "$task_root/tools/vla_contract/pi05_return.py" --after-estop "$@"
    ;;
  estop)
    exec /usr/bin/python3 "$task_root/tools/vla_contract/real_control.py" "$@"
    ;;
  infer|infer-left|prepare)
    wall_timeout="${1:-180}"
    if [[ ! "$wall_timeout" =~ ^[0-9]+$ ]] || ((wall_timeout < 30 || wall_timeout > 600)); then
      echo '总超时须为 30～600 秒，包含加载和预热；模型只执行一个 1.6 秒动作块。' >&2
      exit 2
    fi
    if (($#)); then shift; fi
    runtime="$task_root/.offline/real_17999_runtime"
    site="$runtime/venv/lib/python3.11/site-packages"
    export PYTHONNOUSERSITE=1
    export PYTHONDONTWRITEBYTECODE=1
    export LD_LIBRARY_PATH="$site/torch/lib"
    for library_dir in "$site"/nvidia/*/lib; do
      if [[ -d "$library_dir" ]]; then export LD_LIBRARY_PATH="$LD_LIBRARY_PATH:$library_dir"; fi
    done
    export PATH="$site/nvidia/cuda_nvcc/bin:$PATH"
    export XLA_FLAGS="--xla_gpu_cuda_data_dir=$site/nvidia/cuda_nvcc"
    export OPENPI_DATA_HOME="$runtime/openpi-assets"
    export HF_HOME="$runtime/huggingface"
    export TORCH_HOME="$runtime/torch-cache"
    export CUDA_CACHE_PATH="$runtime/cuda-cache"
    export JAX_COMPILATION_CACHE_DIR="$runtime/jax-cache"
    export JAX_PLATFORMS=cuda
    export XLA_PYTHON_CLIENT_PREALLOCATE=false
    export XLA_PYTHON_CLIENT_MEM_FRACTION=0.80
    export OMP_NUM_THREADS=4
    export OPENBLAS_NUM_THREADS=1
    export HF_HUB_OFFLINE=1
    export HF_DATASETS_OFFLINE=1
    export WANDB_MODE=disabled
    stamp="$(TZ=Asia/Shanghai /usr/bin/date +%Y%m%d_%H%M%S)"
    output="$task_root/.offline/real17999/${mode}_${stamp}"
    args=(--output-dir "$output")
    if [[ "$mode" == prepare ]]; then args+=(--prepare-only); fi
    if [[ "$mode" == infer-left ]]; then args+=(--execution-mode left_hold_right); fi
    exec /usr/bin/timeout --signal=TERM --kill-after=3s "${wall_timeout}s" "$runtime/venv/bin/python" -u "$task_root/tools/vla_contract/run_pi05_real_once.py" "${args[@]}" "$@"
    ;;
  *)
    echo '用法：bash pi05_real_control.sh initial [--side both|left|right]（推理后回位）| recover [--side ...]（急停后回位）| estop [--dry-run] | infer [总超时秒数] [--gripper-effort-nm 左 [右]] | infer-left [总超时秒数] [--gripper-effort-nm 左 [右]] | prepare [总超时秒数]' >&2
    exit 2
    ;;
esac
