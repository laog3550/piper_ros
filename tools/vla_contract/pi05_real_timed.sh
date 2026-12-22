#!/usr/bin/env bash
# 新 9999 的连续真机推理入口，运动时长可按秒数调整。
set -euo pipefail
task_root=/home/mips/piper_ros
wall_timeout="${1:-180}"
duration="${2:-10}"
if [[ ! "$wall_timeout" =~ ^[0-9]+$ ]] || ((wall_timeout<30)); then
  echo '总超时须为不小于 30 的整数秒。' >&2; exit 2
fi
if [[ ! "$duration" =~ ^[0-9]+([.][0-9]+)?$ ]] || ! awk -v d="$duration" 'BEGIN{exit !(d>=0.1)}'; then
  echo '运动时长须为不小于 0.1 秒的数值。' >&2; exit 2
fi
if ! awk -v w="$wall_timeout" -v d="$duration" 'BEGIN{exit !(w>=d+90)}'; then
  echo '总超时必须至少比运动时长多 90 秒，以覆盖权重加载、预热和控制预备。' >&2; exit 2
fi
if (($#)); then shift; fi
if (($#)); then shift; fi
export PATH=/usr/bin:/bin:/home/mips/.local/bin
export PYTHONPATH="$task_root/src/piper:$task_root/tools/vla_contract"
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
output="$task_root/.offline/real9999/timed_${stamp}"
export PIPER_TIMED_WALL_SECONDS="$wall_timeout"
exec /usr/bin/timeout --signal=TERM --kill-after=3s "${wall_timeout}s" "$runtime/venv/bin/python" -u "$task_root/tools/vla_contract/run_pi05_real_timed.py" --output-dir "$output" --profile "$task_root/config/pi05_checkpoint9999_runtime.json" --duration-seconds "$duration" "$@"
