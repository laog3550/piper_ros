"""只读核对真实录制服务状态；不加载 CAN 或模型依赖。"""
import json
import socket
import time

RECORDER_SOCKET_PATH='/tmp/piper_complete_task_recorder_20261117.sock'


class RecorderStatusError(RuntimeError):
    pass


def require_recorder_idle(path=RECORDER_SOCKET_PATH):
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
