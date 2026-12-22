#!/usr/bin/env python3
"""单路 USB-CAN 运行时挂起/恢复；默认只展示方案，--apply 才操作设备。

针对自报 fw_7d59b2f 的 candleLight：其 ResumeCallback 清除 TxState。
不发送 CAN 帧，不切端口供电，不复位 USB、Hub、xHCI，不进入 DFU 或刷固件。
"""
import argparse
from contextlib import ExitStack
import datetime
import fcntl
import hashlib
import json
import os
from pathlib import Path
import socket
import stat
import struct
import subprocess
import time
from zoneinfo import ZoneInfo

ROOT = Path(__file__).resolve().parents[2]
DRIVER = Path('/sys/bus/usb/drivers/gs_usb')
CORE_IDS = {0x2A1, 0x2A2, 0x2A3, 0x2A4, 0x2A5, 0x2A6, 0x2A7, 0x2A8,
            *range(0x251, 0x257), *range(0x261, 0x267)}


def inspect(side):
    mapping = json.loads((ROOT / 'config/pi05_can_map.json').read_text())[side]
    interface = mapping['interface']
    if interface != 'can_' + side or mapping['bitrate'] != 1000000:
        raise ValueError('CAN 映射与本方法不匹配')
    device = (Path('/sys/class/net') / interface / 'device').resolve(strict=True)
    if device.name != mapping['usb_port'] or device.name not in ('1-4:1.0', '1-13:1.0'):
        raise ValueError('目标 USB 接口与固定端口不匹配')
    usb = device.parent
    if (usb / 'serial').read_text().strip() != mapping['serial']:
        raise ValueError('目标适配器序列号不匹配')
    if (device / 'driver').resolve() != DRIVER:
        raise ValueError('目标接口未绑定 gs_usb')
    for name, expected in (('idVendor', '1d50'), ('idProduct', '606f')):
        if (usb / name).read_text().strip() != expected:
            raise ValueError('目标 USB VID/PID 不匹配')
    configuration = (usb / 'configuration').read_text().strip()
    if not configuration.startswith('fw_7d59b2f_'):
        raise ValueError('本方法仅针对已核对 ResumeCallback 的 fw_7d59b2f')
    other = [str(p) for p in usb.glob(usb.name + ':*')
             if p != device and (p / 'driver').exists()]
    if other:
        raise ValueError('同一适配器还有其他已绑定接口，拒绝扩大解绑范围')
    link = json.loads(subprocess.check_output(
        ['/usr/sbin/ip', '-j', '-d', 'link', 'show', interface], text=True))[0]
    info = link['linkinfo']['info_data']
    if ('UP' not in link['flags'] or info.get('ctrlmode')
            or info.get('bittiming', {}).get('bitrate') != 1000000):
        raise ValueError('目标必须已经处于正常模式、UP、1 Mbps')
    timing = info['bittiming']
    if timing.get('sample_point') != .75 or timing.get('sjw') != 2:
        raise ValueError('本方法恢复的位时序须与现场 0.750 sample-point、sjw 2 一致')
    return {**mapping, 'usb_path': str(usb), 'device_path': str(device),
            'configuration': configuration, 'link_before': link,
            'power_control': (usb / 'power/control').read_text().strip(),
            'autosuspend_delay_ms': (usb / 'power/autosuspend_delay_ms').read_text().strip()}


class Operations:
    def __init__(self):
        self.steps = []

    def write(self, path, value):
        Path(path).write_text(value)
        self.steps.append({'write': str(path), 'value': value})

    def bound(self, snapshot):
        return (Path(snapshot['device_path']) / 'driver').exists()

    def verify(self, snapshot):
        if (Path(snapshot['usb_path']) / 'serial').read_text().strip() != snapshot['serial']:
            raise RuntimeError('操作期间目标适配器身份改变')

    def ip(self, *args):
        subprocess.run(['/usr/sbin/ip', 'link', 'set', *args],
                       check=True, capture_output=True, text=True, timeout=5)
        self.steps.append({'ip': list(args)})

    def wait(self, path, expected):
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            if Path(path).read_text().strip() == expected:
                self.steps.append({'observed': str(path), 'value': expected})
                return
            time.sleep(.05)
        raise RuntimeError('等待 ' + expected + ' 超时；不自动重试')


def suspend_resume(snapshot, ops):
    """无论成功失败，都尝试恢复原电源策略、驱动绑定及接口配置。"""
    usb = Path(snapshot['usb_path'])
    interface = snapshot['interface']
    errors = []
    changed = False
    suspended = resumed = False
    try:
        ops.verify(snapshot)
        changed = True
        ops.ip(interface, 'down')
        ops.write(DRIVER / 'unbind', snapshot['usb_port'])
        ops.write(usb / 'power/autosuspend_delay_ms', '0')
        ops.write(usb / 'power/control', 'auto')
        ops.wait(usb / 'power/runtime_status', 'suspended')
        suspended = True
        time.sleep(.25)
        ops.write(usb / 'power/control', 'on')
        ops.wait(usb / 'power/runtime_status', 'active')
        resumed = True
    except Exception as exc:
        errors.append(f'{type(exc).__name__}: {exc}')
    finally:
        if changed:
            # 先恢复可通信状态，再恢复原策略；清理失败要逐项报告。
            for path, value in ((usb / 'power/control', 'on'),
                                (usb / 'power/autosuspend_delay_ms', snapshot['autosuspend_delay_ms'])):
                try:
                    ops.verify(snapshot)
                    ops.write(path, value)
                except Exception as exc:
                    errors.append('恢复电源属性失败：' + str(exc))
            try:
                ops.verify(snapshot)
                if not ops.bound(snapshot):
                    ops.write(DRIVER / 'bind', snapshot['usb_port'])
                deadline = time.monotonic() + 5
                while not (Path('/sys/class/net') / interface).exists():
                    if time.monotonic() >= deadline:
                        raise RuntimeError('重新绑定后 CAN 接口没有出现')
                    time.sleep(.05)
                ops.ip(interface, 'type', 'can', 'bitrate', '1000000',
                       'sample-point', '0.750', 'sjw', '2')
                ops.ip(interface, 'up')
            except Exception as exc:
                errors.append('恢复驱动或 CAN 配置失败：' + str(exc))
            try:
                ops.verify(snapshot)
                ops.write(usb / 'power/control', snapshot['power_control'])
            except Exception as exc:
                errors.append('恢复原电源策略失败：' + str(exc))
    return {'suspend_observed': suspended, 'resume_observed': resumed,
            'errors': errors, 'steps': ops.steps}


def receive(interface, seconds):
    """只监听现有总线，不发送测试报文。"""
    counts = {}
    with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as receiver:
        receiver.bind((interface,))
        receiver.settimeout(.1)
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            try:
                frame = receiver.recv(72)
            except socket.timeout:
                continue
            ident = struct.unpack_from('=I', frame)[0]
            if ident & (socket.CAN_ERR_FLAG | socket.CAN_RTR_FLAG | socket.CAN_EFF_FLAG):
                continue
            ident &= socket.CAN_SFF_MASK
            counts[ident] = counts.get(ident, 0) + 1
    return {'received_frames': sum(counts.values()),
            'ids': {f'0x{k:03X}': v for k, v in sorted(counts.items())},
            'missing_core_ids': [f'0x{k:03X}' for k in sorted(CORE_IDS - counts.keys())]}


def take_lock(path, stack):
    """使用现有控制锁，避免与推理/回位争用；新文件归还 sudo 调用者。"""
    created = False
    try:
        fd = os.open(path, os.O_RDWR | os.O_NOFOLLOW)
    except FileNotFoundError:
        try:
            fd = os.open(path, os.O_CREAT | os.O_EXCL | os.O_RDWR | os.O_NOFOLLOW, 0o600)
            created = True
        except FileExistsError:
            fd = os.open(path, os.O_RDWR | os.O_NOFOLLOW)
    stream = stack.enter_context(os.fdopen(fd, 'r+'))
    metadata = os.fstat(fd)
    allowed_owners = {0, os.getuid(), int(os.environ.get('SUDO_UID', os.getuid()))}
    if not stat.S_ISREG(metadata.st_mode) or metadata.st_uid not in allowed_owners:
        raise RuntimeError('控制锁的文件类型或所有者不符合预期')
    if created and os.geteuid() == 0 and os.environ.get('SUDO_UID'):
        os.fchown(fd, int(os.environ['SUDO_UID']), int(os.environ['SUDO_GID']))
    fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--side', choices=('left', 'right'), default='right')
    parser.add_argument('--apply', action='store_true', help='执行一次单路挂起/恢复；不自动升级其他操作')
    args = parser.parse_args()
    snapshot = inspect(args.side)
    report = {'method': 'single_adapter_runtime_suspend_resume', 'side': args.side,
              'applied': False, 'before': snapshot, 'can_frames_sent': 0,
              'usb_reset': False, 'port_power_cut': False, 'firmware_written': False,
              'shared_controller_changed': False}
    if not args.apply:
        print(json.dumps({**report, 'status': 'plan_only', 'steps': [
            '取得推理锁及本路 CAN 控制锁', '本路 CAN down 后仅解绑本路 gs_usb 接口',
            '临时允许本设备 autosuspend，实际观察 suspended',
            '恢复 on，实际观察 active；重新绑定并恢复本路 1 Mbps',
            '恢复原电源策略，被动监听 5 秒并报告反馈 ID']}, ensure_ascii=False, indent=2))
        return 0
    if os.geteuid() != 0:
        parser.error('--apply 需要管理员权限')
    when = datetime.datetime.now(ZoneInfo('Asia/Shanghai')).strftime('%Y%m%d_%H%M%S')
    out = ROOT / '.offline' / f'can_runtime_pm_{when}_{args.side}'
    out.mkdir(exist_ok=False)
    (out / 'before.json').write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n')
    with ExitStack() as stack:
        take_lock(ROOT / '.offline/real17999/inference.lock', stack)
        digest = hashlib.sha256(snapshot['interface'].encode()).hexdigest()
        take_lock(Path('/tmp') / f'piper-can-{digest}.lock', stack)
        report['passive_before'] = receive(snapshot['interface'], 2)
        if report['passive_before']['received_frames']:
            report['status'] = 'already_receiving_no_change'
        else:
            report['applied'] = True
            report['recovery'] = suspend_resume(snapshot, Operations())
            try:
                report['passive_after'] = receive(snapshot['interface'], 5)
                report['after'] = inspect(args.side)
            except Exception as exc:
                report['postcheck_error'] = str(exc)
            report['status'] = ('feedback_recovered' if not report['recovery']['errors']
                                and not report.get('postcheck_error')
                                and report.get('passive_after', {}).get('received_frames', 0) > 0
                                and not report['passive_after']['missing_core_ids']
                                else 'not_recovered')
        (out / 'result.json').write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n')
    print(json.dumps({'status': report['status'], 'report': str(out / 'result.json'),
                      'recovery': report.get('recovery'),
                      'passive_after': report.get('passive_after'),
                      'can_frames_sent': 0}, ensure_ascii=False, indent=2))
    return 0 if report['status'] in ('feedback_recovered', 'already_receiving_no_change') else 1


if __name__ == '__main__':
    raise SystemExit(main())
