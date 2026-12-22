"""按相邻推理入口启动间隔决定相机重启；时间状态与相机会话来源独立保存。"""
from datetime import datetime
import hashlib
import json
import math
from pathlib import Path
import shlex
import signal
import subprocess
import time

DAY_NS = 24 * 60 * 60 * 1_000_000_000
CAMERA_ROLES = ('top', 'left_wrist', 'right_wrist')
CAMERA_ERROR_MARKERS = ('相机停流', '相机重启', '重启相机', '固定相机', '推理相机',
                        '相机发布者', 'RGB 发布者', 'RGB 尺寸', 'RGB 数据',
                        'CameraInfo', 'USB 序列号', '发布者身份不唯一')


def atomic(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix('.tmp.json')
    temporary.write_text(json.dumps(value, ensure_ascii=False, indent=2) + '\n')
    temporary.replace(path)


def camera_basis(profile):
    keys = ('camera_map', 'intrinsics', 'calibration_version', 'installation_epoch_id', 'rgb_spec')
    value = {key: profile.get(key) for key in keys}
    value['cameras'] = {role: {key: camera.get(key) for key in (
        'serial', 'usb_serial', 'node', 'rgb_topic', 'info_topic', 'frame_id',
        'device_service', 'device_service_type')} for role, camera in profile['cameras'].items()}
    return hashlib.sha256(json.dumps(value, sort_keys=True).encode()).hexdigest()


def read_record(path):
    try:
        value = json.loads(path.read_text())
        return value if isinstance(value, dict) else {}
    except (OSError, ValueError):
        return {}


def camera_failure_reason(output, error=None):
    """用明确错误或观测流故障证据分类；不能将仅CAN缺失当作相机失败。"""
    output = Path(output)
    timing = read_record(output / 'camera_startup.json')
    if timing.get('counted') is False and timing.get('camera_failure_reason'):
        return timing['camera_failure_reason']
    result = read_record(output / 'result.json')
    if error is None and (result.get('passed') is True or result.get('camera_failure') is False):
        return None
    if error is None and result.get('camera_failure') is True:
        return result.get('camera_failure_reason') or result.get('error') or '已记录相机故障'
    message = str(error) if error is not None else (
        result.get('error') or read_record(output / 'status.json').get('error') or '')
    if not message:
        return None
    for marker in CAMERA_ERROR_MARKERS:
        if marker in message:
            return marker
    if not any(word in message for word in ('观测', '同步输入')):
        return None
    # 连续采集退出时父进程可能只报告“观测流退出”，详细原因在采集日志与诊断中。
    # 连续流已启动后只检查该阶段，避免预检首个诊断中的临时缺帧污染后续CAN故障分类。
    stages = ((output / 'live', output / 'capture.log'),) if (
        (output / 'live').exists() or (output / 'capture.log').exists()) else (
        (output / 'input_preflight', output / 'input_preflight.log'),)
    for directory, log in stages:
        diagnostic = read_record(directory / 'input_status.json')
        bad = set(diagnostic.get('missing_inputs', [])) | set(diagnostic.get('stale_inputs', []))
        cameras = set(CAMERA_ROLES) | {role + '_info' for role in CAMERA_ROLES}
        if diagnostic.get('stream_fatal_roles') or bad & cameras:
            return '相机输入缺失、过期或停流：' + ','.join(sorted(bad & cameras))
        try:
            with log.open('rb') as stream:
                stream.seek(max(0, log.stat().st_size - 8192))
                tail = stream.read().decode(errors='replace')
            for marker in CAMERA_ERROR_MARKERS:
                if marker in tail:
                    return marker
        except OSError:
            pass
    return None


def previous_start(root, current, now_ns):
    """仅首次迁移读取历史入口状态，不使用相机运行时间或上次重启时刻。"""
    candidates = []
    for path in (root / '.offline/real9999').glob('timed_*/status.json'):
        if path.parent.resolve() == current.resolve():
            continue
        try:
            if camera_failure_reason(path.parent):
                continue
            value = json.loads(path.read_text())
            stamp = value.get('started_at_unix_ns')
            if stamp is None:
                elapsed = value['elapsed_seconds']
                if type(elapsed) not in (int, float) or not math.isfinite(elapsed) or elapsed < 0:
                    continue
                instant = datetime.fromisoformat(value['updated_at'])
                if instant.tzinfo is None:
                    continue
                stamp = round((instant.timestamp() - elapsed) * 1e9)
            if type(stamp) is int and 0 < stamp <= now_ns:
                candidates.append((stamp, str(path)))
        except (OSError, ValueError, TypeError, KeyError, AttributeError):
            continue
    return max(candidates, default=(None, None))


def finalize_camera_startup(root, output, reason=None):
    """相机故障撤销本次计时；缓存的新来源独立保留，不改其他入口的记录。"""
    output = Path(output).resolve()
    path = output / 'camera_startup.json'
    report = read_record(path)
    if not report:
        return {'camera_failure': bool(reason), 'camera_failure_reason': reason,
                'camera_start_counted': False}
    report.update(counted=not bool(reason), camera_failure_reason=reason)
    atomic(path, report)
    if reason:
        state_path = Path(root) / '.offline/real17999/camera_startup_state.json'
        state = read_record(state_path)
        if (state.get('last_start_unix_ns') == report['started_at_unix_ns']
                and state.get('last_output_dir') == str(output)):
            state.update(last_start_unix_ns=report['previous_start_unix_ns'],
                         last_output_dir=report.get('previous_output_dir'))
            atomic(state_path, state)
    return {'camera_failure': bool(reason), 'camera_failure_reason': reason,
            'camera_start_counted': not bool(reason)}


def restart_camera_streams(root, profile, output, env):
    """独立ROS进程执行一次相机重启；不启动模型或CAN执行器。"""
    output.mkdir(parents=True, exist_ok=False)
    script = root / 'tools/episode_recorder/restart_inference_cameras.py'
    command = ('unset PYTHONPATH LD_LIBRARY_PATH; source /opt/ros/humble/setup.bash && source '
               + shlex.quote(str(root / 'install/setup.bash'))
               + ' && exec /usr/bin/python3 ' + shlex.quote(str(script))
               + ' --template-profile ' + shlex.quote(profile['_path'])
               + ' --output-dir ' + shlex.quote(str(output)))
    child_env = dict(env, PYTHONNOUSERSITE='1', PYTHONDONTWRITEBYTECODE='1')
    for key in ('FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE'):
        child_env[key] = str(root / 'config/collection_fastdds.xml')
    with (output / 'restart.log').open('x') as log:
        child = subprocess.Popen(['bash', '-c', command], cwd=root, env=child_env,
            stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            code = child.wait(timeout=90)
        except BaseException:
            child.send_signal(signal.SIGINT)
            try:
                child.wait(timeout=15)
            except subprocess.TimeoutExpired:
                child.terminate()
                try:child.wait(timeout=5)
                except subprocess.TimeoutExpired:child.kill();child.wait(timeout=3)
            raise
    result_path = output / 'result.json'
    if code != 0 or not result_path.exists():
        raise RuntimeError('长间隔相机重启未通过，未启动模型或机械臂：' + str(output / 'restart.log'))
    result = json.loads(result_path.read_text())
    if result.get('passed') is not True:
        raise RuntimeError('相机重启后验收失败：' + str(result_path))
    profile_path = Path(result['profile']).resolve()
    if (not profile_path.is_relative_to(root / 'config')
            or hashlib.sha256(profile_path.read_bytes()).hexdigest() != result.get('profile_sha256')):
        raise RuntimeError('重启相机会话来源路径或摘要不符')
    return profile_path


def prepare_camera_startup(root, profile, output, env, *, started_at_ns=None, inference_only=False,
                           explicit_profile=False, restart=None, loader=None):
    """调用者持有推理互斥锁；先暂记启动，最终相机故障须撤销本次计时。"""
    root, output = Path(root), Path(output).resolve()
    if loader is None:
        from capture_pi05_live import local_profile
        loader = local_profile
    state_path = root / '.offline/real17999/camera_startup_state.json'
    now_ns = time.time_ns() if started_at_ns is None else started_at_ns
    if type(now_ns) is not int or now_ns <= 0:
        raise ValueError('推理启动时刻必须为正整数纳秒')
    if state_path.exists():
        state = json.loads(state_path.read_text())
        previous = state.get('last_start_unix_ns')
        if ('last_start_unix_ns' not in state
                or state.get('schema_version') not in ('piper_camera_startup/1', 'piper_camera_startup/2')
                or (previous is not None and (type(previous) is not int or previous <= 0))):
            raise ValueError('相邻推理启动记录损坏，拒绝猜测重启间隔')
        last_output = state.get('last_output_dir')
        if not last_output and state.get('history_source'):
            last_output = str(Path(state['history_source']).parent)
        failed_previous = bool(last_output and camera_failure_reason(last_output))
        if state['schema_version'] == 'piper_camera_startup/1' or failed_previous:
            last, source = previous_start(root, output, now_ns)
            if not failed_previous and previous is not None and (last is None or previous > last):
                last, source = previous, None
            state.update(last_start_unix_ns=last, history_source=source,
                         last_output_dir=str(Path(source).parent) if source else last_output if last else None)
    else:
        last, source = previous_start(root, output, now_ns)
        state = {'last_start_unix_ns': last, 'history_source': source,
                 'last_output_dir': str(Path(source).parent) if source else None}
    state.update(schema_version='piper_camera_startup/2', counting_policy='exclude_camera_failures')
    selected = profile
    cached = state.get('camera_profile')
    basis = camera_basis(profile)
    if not explicit_profile and cached and state.get('camera_basis_sha256') == basis:
        path = Path(cached['path']).resolve()
        if not path.is_relative_to(root / 'config') or hashlib.sha256(path.read_bytes()).hexdigest() != cached['sha256']:
            raise ValueError('缓存相机会话来源路径或摘要不符')
        selected = loader(path)
        if camera_basis(selected) != basis:
            raise ValueError('缓存相机设备、话题或固定内参发生变化')
    previous = state['last_start_unix_ns']
    gap_ns = None if previous is None else now_ns - previous
    due = gap_ns is not None and gap_ns > DAY_NS
    report = {'schema_version': 'piper_camera_startup_report/1', 'started_at_unix_ns': now_ns,
              'previous_start_unix_ns': previous, 'gap_seconds': None if gap_ns is None else gap_ns / 1e9,
              'previous_output_dir': state.get('last_output_dir'),
              'threshold_seconds': DAY_NS / 1e9, 'restart_required': due, 'restarted': False,
              'basis': 'adjacent_eligible_inference_entry_starts', 'inference_only': inference_only,
              'counted': True, 'camera_failure_reason': None,
              'camera_profile': {'path': selected['_path'], 'sha256': selected['_sha256']}}
    atomic(output / 'camera_startup.json', report)
    # 暂记当前入口。若本次因相机失败，回退到上一次有效入口；其他失败仍计入。
    state['last_start_unix_ns'] = now_ns
    state['last_output_dir'] = str(output)
    atomic(state_path, state)
    if due:
        try:
            action = restart_camera_streams if restart is None else restart
            path = Path(action(root, selected, output / 'camera_restart', env)).resolve()
            if not path.is_relative_to(root / 'config'):
                raise ValueError('重启来源须写入本项目config目录')
            selected = loader(path)
            if camera_basis(selected) != basis:
                raise ValueError('相机重启后的设备、话题或固定内参与本次来源不一致')
        except Exception as error:
            finalize_camera_startup(root, output, '相机恢复或验收失败：' + str(error))
            raise
        state.update(camera_profile={'path': selected['_path'], 'sha256': selected['_sha256']},
                     camera_basis_sha256=basis)
        atomic(state_path, state)
        report['restarted'] = True
    report['camera_profile'] = {'path': selected['_path'], 'sha256': selected['_sha256']}
    atomic(output / 'camera_startup.json', report)
    return selected, report


def remember_camera_profile(root, profile):
    """三路预检通过后记住实际使用的来源，供短间隔默认命令复用新GID。"""
    state_path = Path(root) / '.offline/real17999/camera_startup_state.json'
    state = json.loads(state_path.read_text())
    state.update(camera_profile={'path': profile['_path'], 'sha256': profile['_sha256']},
                 camera_basis_sha256=camera_basis(profile))
    atomic(state_path, state)
