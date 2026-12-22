#!/usr/bin/env python3
"""一次性重启本装置相机驱动并验收新来源；不复位USB、不操作CAN或模型。"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'tools/vla_contract'))
from pi05_camera_startup import atomic, camera_basis

BASE_PROFILE = ROOT / 'config/camera_source_profile.20261210_top30_v2.json'
ROLES = ('left_wrist', 'right_wrist', 'top')


def validate_template(path):
    """沿用原装置安装确认，重新启动不等于新的几何标定或人工现场确认。"""
    from camera_source_profile import load_profile
    from capture_pi05_live import local_profile
    template = local_profile(path)
    basis = camera_basis(template)
    candidates = [BASE_PROFILE, *sorted((ROOT / 'config').glob('camera_source_profile*.json'))]
    for candidate in dict.fromkeys(candidates):
        try:
            if candidate != BASE_PROFILE:
                raw = json.loads(candidate.read_text())
                if raw.get('schema_version') != 'piper_fixed_camera_source/1' or camera_basis(raw) != basis:continue
            base = load_profile(candidate)
            if camera_basis(base) == basis:
                return base, {'kind': 'inherited_from_verified_template',
                    'path': template['_path'], 'sha256': template['_sha256'],
                    'installation_epoch_id': base['installation_epoch_id']}
        except (OSError, ValueError, KeyError, TypeError):continue
    raise ValueError('自动重启只适用于与既有验收完全相同的相机装置、话题和固定内参')


def process_snapshot(proc=Path('/proc')):
    rows = {}
    for path in proc.iterdir():
        if not path.name.isdigit():continue
        try:
            if path.stat().st_uid != os.getuid():continue
            text = (path / 'stat').read_text();fields = text[text.rfind(')') + 2:].split()
            argv = [s.decode(errors='replace') for s in (path / 'cmdline').read_bytes().split(b'\0') if s]
            rows[int(path.name)] = {'pid': int(path.name), 'ppid': int(fields[1]),
                'start_ticks': int(fields[19]), 'state': fields[0], 'argv': argv}
        except (OSError, ValueError, IndexError):continue
    return rows


def launch_roles(argv, mapping_path):
    for i, word in enumerate(argv):
        if Path(word).name == 'ros2' and argv[i + 1:i + 4] == ['launch', 'piper', 'start_cameras.launch.py']:
            options = dict(arg.split(':=', 1) for arg in argv[i + 4:] if ':=' in arg)
            role = options.get('camera', 'all')
            if role not in (*ROLES, 'all'):
                raise ValueError('已有相机启动器角色无效')
            if 'camera_map' in options and Path(options['camera_map']).resolve() != mapping_path.resolve():
                raise ValueError('已有相机启动器绑定了其他设备映射，不自动停止')
            return set(ROLES) if role == 'all' else {role}
    return set()


def descendants(rows, roots):
    selected = set(roots)
    while True:
        more = {pid for pid, row in rows.items() if row['ppid'] in selected} - selected
        if not more:return [rows[pid] for pid in sorted(selected) if pid in rows]
        selected.update(more)


def restart_plan(rows, base):
    mapping = (ROOT / base['camera_map']['path']).resolve()
    launches = [];covered = set()
    for row in rows.values():
        roles = launch_roles(row['argv'], mapping)
        if not roles:continue
        if covered & roles:raise ValueError('相机启动器角色重复，拒绝重复接管')
        covered.update(roles);launches.append(row)
    targets = descendants(rows, [r['pid'] for r in launches])
    target_ids = {r['pid'] for r in targets}
    namespaces = {c['node'].rsplit('/', 1)[0] for c in base['cameras'].values()}
    for row in rows.values():
        names = {Path(arg).name for arg in row['argv']}
        if row['pid'] in target_ids:
            if any('piper_direct_can' in n or 'episode_recorder' in n or 'execute_pi05' in n for n in names):
                raise ValueError('相机启动树中混入非相机控制或录制进程，不自动接管')
        elif names & {'realsense2_camera_node', 'orbbec_camera_node'} and any(
                arg in {'__ns:=' + ns for ns in namespaces} for arg in row['argv']):
            raise ValueError('存在无相机启动器管理的本装置驱动，拒绝重复启动')
    commands = [row['argv'] for row in launches]
    for role in ROLES:
        if role in covered:continue
        commands.append(['/usr/bin/python3', '/opt/ros/humble/bin/ros2', 'launch', 'piper',
            'start_cameras.launch.py', 'camera:=' + role, 'camera_map:=' + str(mapping),
            'camera_fps:=15', 'top_fps:=30', 'enable_depth:=false', 'top_fps_lock:=false',
            'camera_sync:=standalone', 'orbbec_uvc_backend:=v4l2'])
    return targets, commands


def stop_records(records, *, snapshot=process_snapshot, send=os.kill, clock=time):
    """只结束已验证的PID实例，不对终端进程组或名称正则发送信号。"""
    def remaining():
        current = snapshot()
        return [r for r in records if r['pid'] in current
                and current[r['pid']]['start_ticks'] == r['start_ticks']
                and current[r['pid']]['state'] != 'Z']
    for sig, seconds in ((signal.SIGINT, 5), (signal.SIGTERM, 5)):
        for row in remaining():
            current = snapshot().get(row['pid'])
            if current is None or current['start_ticks'] != row['start_ticks']:continue
            if current['argv'] != row['argv']:
                raise RuntimeError('相机PID实例的命令已改变，不发送信号')
            try:send(row['pid'], sig)
            except ProcessLookupError:pass
        deadline = clock.monotonic() + seconds
        while remaining() and clock.monotonic() < deadline:clock.sleep(.1)
        if not remaining():return
    raise RuntimeError('相机旧进程未退出，停止本次恢复，不重复启动')


def usb_serials():
    serials = []
    for path in Path('/sys/bus/usb/devices').iterdir():
        try:serials.append((path / 'serial').read_text().strip())
        except OSError:pass
    return serials


def execute(template_path, output):
    from pi05_recorder_gate import require_recorder_idle
    from capture_pi05_live import local_profile
    require_recorder_idle()
    base, confirmation = validate_template(template_path)
    serials = usb_serials()
    if any(serials.count(c['usb_serial']) != 1 for c in base['cameras'].values()):
        raise RuntimeError('三台已验收USB相机未唯一在位，不自动更换或复位设备')
    targets, commands = restart_plan(process_snapshot(), base)
    atomic(output / 'plan.json', {'targets': targets, 'commands': commands, 'confirmation': confirmation})
    stop_records(targets)
    started = [];owned = {};passed = False
    try:
        for index, command in enumerate(commands):
            with (output / f'camera_{index}.log').open('x') as log:
                child = subprocess.Popen(command, cwd=ROOT, stdin=subprocess.DEVNULL,
                    stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            started.append(child)
            instance = process_snapshot().get(child.pid)
            if instance is None:raise RuntimeError('无法绑定新相机启动器PID实例')
            owned[child.pid] = instance
            time.sleep(.5)
            if child.poll() is not None:raise RuntimeError('相机驱动启动后提前退出')
        rows = process_snapshot()
        roots = [p.pid for p in started if p.pid in rows
                 and rows[p.pid]['start_ticks'] == owned[p.pid]['start_ticks']
                 and rows[p.pid]['argv'] == owned[p.pid]['argv']]
        if len(roots) != len(started):raise RuntimeError('相机启动器在验收前退出或发生变化')
        for instance in descendants(rows, roots):owned[instance['pid']] = instance
        atomic(output / 'launchers.json', {'processes': list(owned.values())})
        with (output / 'watchdog.log').open('x') as log:
            subprocess.run(['/usr/bin/python3', str(ROOT / 'tools/episode_recorder/camera_watchdog.py'),
                '--profile', base.get('_path', str(BASE_PROFILE)), '--roles', *ROLES, '--seconds', '15',
                '--first-frame-timeout-s', '12', '--output', str(output / 'health.json')],
                cwd=ROOT, check=True, timeout=25, stdout=log, stderr=subprocess.STDOUT)
        stamp = time.time_ns()
        profile = ROOT / 'config' / f'camera_source_profile.pi05_autorestart_{stamp}.json'
        evidence = ROOT / '.offline/camera_auto_refresh' / str(stamp)
        with (output / 'refresh.log').open('x') as log:
            subprocess.run(['/usr/bin/python3', str(ROOT / 'tools/episode_recorder/refresh_runtime_camera_profile.py'),
                '--base-profile', base.get('_path', str(BASE_PROFILE)), '--template-profile', str(template_path),
                '--output-profile', str(profile), '--evidence-dir', str(evidence), '--seconds', '8',
                '--inherit-installation-confirmation'], cwd=ROOT, check=True, timeout=35,
                stdout=log, stderr=subprocess.STDOUT)
        fresh = local_profile(profile)
        if camera_basis(fresh) != camera_basis(base):raise RuntimeError('恢复后的相机固定装置来源改变')
        details = json.loads((evidence / 'result.json').read_text())
        atomic(output / 'result.json', {'passed': True, 'profile': str(profile),
            'profile_sha256': hashlib.sha256(profile.read_bytes()).hexdigest(),
            'frames': details['frames'], 'identity': details['identity'],
            'camera_restart': True, 'usb_reset': False, 'robot_commands': 0, 'can_frames_sent': 0})
        passed = True
    finally:
        if not passed and started:
            rows = process_snapshot()
            # 只从原启动器的同一PID实例扩展后代；PID已被复用时不能接管新进程。
            roots = [p.pid for p in started if p.pid in owned and p.pid in rows
                     and rows[p.pid]['start_ticks'] == owned[p.pid]['start_ticks']
                     and rows[p.pid]['argv'] == owned[p.pid]['argv']]
            for instance in descendants(rows, roots):owned[instance['pid']] = instance
            stop_records(list(owned.values()))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--template-profile', type=Path, required=True)
    parser.add_argument('--output-dir', type=Path, required=True)
    args = parser.parse_args()
    output = args.output_dir.resolve()
    if not output.is_relative_to(ROOT / '.offline') or (output / 'result.json').exists():
        parser.error('恢复证据目录无效或已执行过，不重复重启')
    output.mkdir(parents=True, exist_ok=True)
    def interrupt(*_args):raise KeyboardInterrupt('相机恢复已取消')
    signal.signal(signal.SIGINT, interrupt);signal.signal(signal.SIGTERM, interrupt)
    try:
        execute(args.template_profile, output)
        return 0
    except (Exception, KeyboardInterrupt) as error:
        atomic(output / 'failure.json', {'passed': False, 'error': str(error), 'robot_commands': 0})
        print(str(error), file=sys.stderr)
        return 1


if __name__ == '__main__':raise SystemExit(main())
