"""只读核对真实录制服务状态；不加载 CAN 或模型依赖。"""
import json
from pathlib import Path
import socket
import time

RECORDER_CONFIG_PATH=Path(__file__).resolve().parents[2]/'config/episode_recorder.pi05.json'


class RecorderStatusError(RuntimeError):
    pass


def recorder_socket_path(config_path=None):
    """与真实录制器使用同一配置，优先显式socket_path，否则取output_dir/recorder.sock。"""
    config_path=Path(RECORDER_CONFIG_PATH if config_path is None else config_path)
    try:
        config=json.loads(config_path.read_text())
    except (OSError,ValueError,UnicodeError) as error:
        raise RecorderStatusError(f'无法读取录制器配置：{config_path}；{type(error).__name__}: {error}') from error
    if not isinstance(config,dict):raise RecorderStatusError('录制器配置必须为JSON对象，拒绝接管')
    if 'socket_path' in config:
        value=config['socket_path']
        if not isinstance(value,str) or not value.strip():
            raise RecorderStatusError('录制器配置socket_path必须为非空路径，拒绝接管')
        path=Path(value)
    else:
        value=config.get('output_dir')
        if not isinstance(value,str) or not value.strip():
            raise RecorderStatusError('录制器配置缺少有效output_dir，拒绝接管')
        path=Path(value).expanduser()/'recorder.sock'
    return path.expanduser().resolve()


def require_recorder_idle(path=None):
    path=recorder_socket_path() if path is None else path
    deadline=time.monotonic()+3
    try:
        with socket.socket(socket.AF_UNIX) as connection:
            connection.settimeout(3)
            connection.connect(str(path))
            connection.sendall(b'{"action":"status"}')
            chunks=[];size=0
            while True:
                remaining=deadline-time.monotonic()
                if remaining<=0:raise TimeoutError('等待录制状态响应超时')
                connection.settimeout(remaining)
                chunk=connection.recv(65536)
                if not chunk:break
                chunks.append(chunk);size+=len(chunk)
                if size>1_000_000:raise RecorderStatusError('录制状态响应过大，拒绝接管')
    except OSError as error:
        raise RecorderStatusError(
            f'录制状态服务不可用：{path}；请先启动真实 episode_recorder.py serve 并确认 idle；'
            f'底层错误：{type(error).__name__}: {error}') from error
    try:
        response=json.loads(b''.join(chunks))
    except (ValueError,UnicodeError) as error:
        raise RecorderStatusError('录制状态响应不是有效 JSON，拒绝接管') from error
    result=response.get('result') if isinstance(response,dict) else None
    if not isinstance(response,dict) or response.get('ok') is not True or not isinstance(result,dict):
        raise RecorderStatusError('录制服务未返回有效状态确认，拒绝接管')
    if result.get('state')!='idle':
        raise RecorderStatusError(f'录制器未确认 idle，不执行接管测试；当前状态：{result.get("state")}')
    return result
