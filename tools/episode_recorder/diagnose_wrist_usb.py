#!/usr/bin/env python3
"""观察指定腕部相机的 USB 请求，可附带一次有时限的普通 V4L2 采集；不复位设备。"""

import argparse
import collections
import datetime
import json
import os
from pathlib import Path
import select
import signal
import subprocess
import time


SERIALS = {'left_wrist': 'CV27561000MR', 'right_wrist': 'CV275610002H'}


def parse_event(line, bus, device):
    """只保留指定设备的请求元数据，不保留图像或其他设备的数据。"""
    parts = line.split()
    if len(parts) < 5 or parts[2] not in ('S', 'C', 'E'):
        return None
    address = parts[3].split(':')
    if len(address) != 4 or len(address[0]) != 2:
        return None
    try:
        if (int(address[1]), int(address[2])) != (bus, device):
            return None
        endpoint = int(address[3])
    except ValueError:
        return None
    status = parts[4].split(':')[0]
    # 等时传输的长度位置不同；此处不对它报告有效载荷字节数。
    size = int(parts[5]) if address[0][0] == 'B' and len(parts) > 5 and parts[5].isdigit() else None
    return dict(phase=parts[2], kind=address[0][0], direction=address[0][1],
                endpoint=endpoint, status=status, bytes=size)


def find_device(serial):
    matches = [p for p in Path('/sys/bus/usb/devices').iterdir()
               if (p / 'serial').exists() and (p / 'serial').read_text().strip() == serial]
    if len(matches) != 1:
        raise RuntimeError(f'相机序列号必须唯一且在位：{serial}，匹配数={len(matches)}')
    return matches[0].resolve()


def checked_video(video, device):
    path = Path(video)
    if path.parent != Path('/dev') or not path.name.startswith('video'):
        raise RuntimeError('采集路径必须是 /dev/videoN')
    source = (Path('/sys/class/video4linux') / path.name / 'device').resolve(strict=True)
    if device != source and device not in source.parents:
        raise RuntimeError('视频设备不属于指定序列号，拒绝启动采集')
    return str(path)


def summarize(counts):
    result = collections.Counter()
    for (phase, kind, direction, endpoint, status, size), count in counts.items():
        if kind in ('B', 'Z') and direction == 'i':
            if phase == 'S':
                result['stream_in_submitted'] += count
            elif phase == 'C' and status == '0':
                result['stream_in_completed_ok'] += count
                if size is not None and size > 0:
                    result['bulk_in_completed_with_payload'] += count
            elif phase in ('C', 'E'):
                result[f'stream_in_status_{status}'] += count
        elif kind == 'C' and phase == 'C' and status == '0':
            result['control_completed_ok'] += count
    return dict(result)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--role', choices=SERIALS, default='right_wrist')
    parser.add_argument('--seconds', type=float, default=12)
    parser.add_argument('--capture-video', help='可选：仅一次普通采集，不修改格式、曝光或同步配置')
    args = parser.parse_args()
    if not 10 <= args.seconds <= 30:
        parser.error('观察窗口须为10～30秒')
    if os.geteuid() != 0:
        parser.error('usbmon 仅允许管理员读取；请使用 sudo，不需要改动硬件')
    device = find_device(SERIALS[args.role])
    bus, number = (int((device / name).read_text()) for name in ('busnum', 'devnum'))
    video = checked_video(args.capture_video, device) if args.capture_video else None
    if video and ('SUDO_UID' not in os.environ or int(os.environ['SUDO_UID']) == 0):
        parser.error('采集必须由普通用户通过 sudo 发起，子进程将降权到该用户')
    stamp = datetime.datetime.now().astimezone().isoformat()
    report = dict(started_at=stamp, serial=SERIALS[args.role], usb_port=device.name,
                  bus=bus, device=number, reset_performed=False, can_frames_sent=0,
                  capture_video=video, errors=[],
                  limitation='窗口开始前已提交的请求可能没有新事件；取消状态须结合采集退出时间判断。')
    counts = collections.Counter()
    recent = collections.deque(maxlen=80)
    process = None
    log = None
    started = time.monotonic()
    monitor = None
    try:
        # usbmon 已由本机诊断环境提供；不加载模块、不修改权限、不操作 USB 端点。
        monitor = os.open(f'/sys/kernel/debug/usb/usbmon/{bus}u', os.O_RDONLY | os.O_NONBLOCK)
        print('已开始只读 USB 观测。', flush=True)
        if video:
            import tempfile
            log = tempfile.TemporaryFile(mode='w+')
            command = ['/usr/bin/timeout', '--signal=INT', '--kill-after=2', '8',
                       '/usr/bin/v4l2-ctl', '--device=' + video, '--stream-mmap=4',
                       '--stream-poll', '--stream-count=5', '--verbose']
            process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                       user=int(os.environ['SUDO_UID']),
                                       group=int(os.environ['SUDO_GID']), extra_groups=(),
                                       start_new_session=True)
        while time.monotonic() - started < args.seconds:
            if find_device(SERIALS[args.role]) != device or int((device / 'devnum').read_text()) != number:
                raise RuntimeError('观测期间目标设备重新枚举，停止诊断')
            if not select.select([monitor], [], [], .1)[0]:
                continue
            # usbmon 文本接口每次 read 返回一条事件，不拼接不同事件。
            try:
                row = os.read(monitor, 4096).decode(errors='replace')
            except BlockingIOError:
                continue
            event = parse_event(row, bus, number)
            if event is not None:
                counts[tuple(event[k] for k in ('phase', 'kind', 'direction', 'endpoint', 'status', 'bytes'))] += 1
                recent.append(dict(elapsed_sec=round(time.monotonic() - started, 6), **event))
    except (Exception, KeyboardInterrupt) as exc:
        report['errors'].append(f'{type(exc).__name__}: {exc}')
    finally:
        if process is not None:
            try:
                process.wait(timeout=1)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
            log.seek(0)
            report['capture_log'] = log.read()[-16000:]
            report['capture_returncode'] = process.returncode
            # v4l2-ctl 在 select 超时后可能仍返回0，不能只以退出码判定出帧。
            report['dequeued_frames'] = report['capture_log'].count('cap dqbuf:')
            log.close()
        if monitor is not None:
            os.close(monitor)
    report.update(finished_at=datetime.datetime.now().astimezone().isoformat(),
                  summary=summarize(counts),
                  counts=[dict(phase=k[0], kind=k[1], direction=k[2], endpoint=k[3],
                               status=k[4], bytes=k[5], count=v) for k, v in counts.items()],
                  recent_target_events=list(recent))
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return int(bool(report['errors']))


if __name__ == '__main__':
    raise SystemExit(main())
