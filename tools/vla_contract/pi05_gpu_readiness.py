"""GPU资源快照；只读记录，不按其他进程占用阻止推理或干预任务。"""
import csv
import io
import os
from pathlib import Path
import subprocess


def process_label(pid, fallback):
    """只保留进程或入口名称，不记录参数、数据路径和其他任务的日志。"""
    try:
        comm = Path(f'/proc/{pid}/comm').read_text().strip()
        argv = Path(f'/proc/{pid}/cmdline').read_bytes()[:8192].decode(errors='replace').split('\0')
        for word in [comm, *argv[:12]]:
            name = Path(word).name.lower()
            if name in ('lerobot-train', 'train.py', 'train_pi05_fresh.py', 'torchrun'):
                return name
        return comm or Path(fallback).name
    except (OSError, ValueError):
        return Path(fallback).name


def inspect_gpu(*, runner=None, own_pid=None, environ=None, labeler=process_label):
    runner = subprocess.run if runner is None else runner
    own_pid = os.getpid() if own_pid is None else own_pid
    environ = os.environ if environ is None else environ
    selector = environ.get('CUDA_VISIBLE_DEVICES', '0').split(',')[0].strip()
    if not selector or selector == '-1':
        raise RuntimeError('真机推理没有可见的CUDA显卡')

    def query(fields, kind, target=False):
        args = ['/usr/bin/nvidia-smi', f'--query-{kind}={fields}', '--format=csv,noheader,nounits']
        if target:
            args.append('--id=' + selector)
        try:
            result = runner(args, check=True, capture_output=True, text=True, timeout=3.)
        except (OSError, subprocess.SubprocessError) as exc:
            raise RuntimeError('无法核对GPU占用，未放行真机运动：' + type(exc).__name__) from exc
        return [row for row in csv.reader(io.StringIO(result.stdout), skipinitialspace=True) if row]

    rows = query('index,uuid,name,utilization.gpu,memory.total,temperature.gpu', 'gpu', True)
    if len(rows) != 1 or len(rows[0]) != 6:
        raise RuntimeError('GPU身份查询结果不完整，未放行真机运动')
    index, uuid, name, utilization, memory, temperature = (v.strip() for v in rows[0])
    try:
        gpu = {'index': int(index), 'uuid': uuid, 'name': name, 'utilization_percent': int(utilization),
               'total_memory_mib': int(memory), 'temperature_c': int(temperature)}
    except ValueError as exc:
        raise RuntimeError('GPU资源读数无效，未放行真机运动') from exc
    processes = []
    for row in query('gpu_uuid,pid,process_name,used_memory', 'compute-apps'):
        if len(row) != 4:
            raise RuntimeError('GPU计算进程查询结果不完整，未放行真机运动')
        device, pid, executable, used = (v.strip() for v in row)
        if device != uuid or int(pid) == own_pid:
            continue
        used = int(used) if used.isdigit() else None
        label = labeler(int(pid), executable)
        # 保留旧日志字段供读者兼容；外部进程名称、显存和总利用率均不再触发拒绝。
        processes.append({'pid': int(pid), 'label': label, 'memory_mib': used, 'blocking_reason': None})
    return {'schema_version': 'piper_gpu_readiness/2', 'passed': True, 'gpu': gpu,
            'mode': 'observe_only', 'enforced_before_motion': False,
            'foreign_compute_processes': processes, 'blocking_processes': [],
            '说明': 'GPU资源只读快照；passed仅表示查询完成，不代表并发性能验收。'
                    '不按其他进程名称、显存占用或总利用率拒绝推理，不暂停、终止、降速或重启其他任务。'}


def require_gpu_available(**kwargs):
    """兼容旧调用名：仅查询资源，不依据外部进程占用拒绝。"""
    return inspect_gpu(**kwargs)
