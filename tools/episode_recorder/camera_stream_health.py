"""按角色统计 RGB/CameraInfo 首帧、停流和低帧率；纯数值，不操作硬件。

供只读采集、被动看门狗和恢复脚本共用。健康状态只用于报告和快速失败，
不会触发 USB 复位、Hub/根总线重绑或失败设备循环重试。
"""
from collections import deque
import math
import time

SCHEMA = 'piper_camera_stream_health/1'
ROLES = ('left_wrist', 'right_wrist', 'top')
KINDS = ('image', 'info')
FATAL_STATES = ('no_frames', 'info_missing', 'image_stalled', 'info_stalled')


def _finite_positive(value, name):
    if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
        raise ValueError(f'{name} 必须为有限正数')


class CameraStreamHealth:
    """按角色维护 image/info 首帧、最后接收时间、最大间隔和帧率。

    状态优先级：
      no_frames > image_stalled > info_missing > info_stalled > low_fps > waiting > ok。
    low_fps 是降级而不是硬停流；是否停止由调用方决定。
    """

    def __init__(self, roles=ROLES, expected_fps=None, *, first_frame_timeout_s=8.,
                 stall_timeout_s=2., info_stall_timeout_s=2., min_fps_ratio=.5,
                 fps_window=20, started_monotonic=None):
        roles = tuple(roles)
        if not roles or any(role not in ROLES for role in roles):
            raise ValueError('相机角色必须来自 left_wrist、right_wrist、top')
        expected_fps = {'left_wrist': 15, 'right_wrist': 15, 'top': 30} if expected_fps is None else dict(expected_fps)
        for role in roles:
            _finite_positive(expected_fps.get(role), f'{role} 期望帧率')
        _finite_positive(first_frame_timeout_s, '首帧超时')
        _finite_positive(stall_timeout_s, '停流超时')
        _finite_positive(info_stall_timeout_s, 'CameraInfo 停流超时')
        _finite_positive(min_fps_ratio, '最低帧率比例')
        if type(fps_window) is not int or fps_window < 5:
            raise ValueError('帧率窗口必须为不小于 5 的整数')
        self.roles = roles
        self.expected_fps = expected_fps
        self.first_frame_timeout_s = float(first_frame_timeout_s)
        self.stall_timeout_s = float(stall_timeout_s)
        self.info_stall_timeout_s = float(info_stall_timeout_s)
        self.min_fps_ratio = float(min_fps_ratio)
        self.fps_window = fps_window
        self.started_monotonic = time.monotonic() if started_monotonic is None else started_monotonic
        if not math.isfinite(self.started_monotonic):
            raise ValueError('起始单调时间无效')
        self.observations = {
            role: {kind: {'count': 0, 'first_header_ns': None, 'last_header_ns': None,
                          'last_received_monotonic': None, 'max_gap_ns': 0,
                          'intervals': deque(maxlen=fps_window)}
                    for kind in KINDS}
            for role in roles
        }

    def observe(self, role, kind, *, header_ns, received_monotonic=None):
        """记录一条按 Header 时间前进的有效来源消息；乱序帧不参与统计。"""
        if role not in self.roles:
            raise ValueError(f'未知相机角色：{role}')
        if kind not in KINDS:
            raise ValueError(f'未知相机消息类型：{kind}')
        if type(header_ns) is not int or header_ns <= 0:
            raise ValueError('相机 Header 时间必须为正整数纳秒')
        received_monotonic = time.monotonic() if received_monotonic is None else received_monotonic
        if not math.isfinite(received_monotonic):
            raise ValueError('相机消息接收时间无效')
        row = self.observations[role][kind]
        if row['last_header_ns'] is not None and header_ns <= row['last_header_ns']:
            return False
        if row['first_header_ns'] is None:
            row['first_header_ns'] = header_ns
        if row['last_header_ns'] is not None:
            gap = header_ns - row['last_header_ns']
            row['max_gap_ns'] = max(row['max_gap_ns'], gap)
            row['intervals'].append(gap)
        row['last_header_ns'] = header_ns
        row['last_received_monotonic'] = received_monotonic
        row['count'] += 1
        return True

    def _fps(self, row):
        intervals = row['intervals']
        if len(intervals) < 5:
            return None
        total = sum(intervals)
        if total <= 0:
            return None
        return len(intervals) * 1e9 / total

    def _snapshot_role(self, role, now, wall_ns):
        image = self.observations[role]['image']
        info = self.observations[role]['info']
        elapsed = now - self.started_monotonic
        image_age = None if image['last_received_monotonic'] is None else now - image['last_received_monotonic']
        info_age = None if info['last_received_monotonic'] is None else now - info['last_received_monotonic']
        image_header_age_ms = None if image['last_header_ns'] is None else (wall_ns - image['last_header_ns']) / 1e6
        info_header_age_ms = None if info['last_header_ns'] is None else (wall_ns - info['last_header_ns']) / 1e6
        fps = self._fps(image)
        state = 'ok'
        message = '正常'
        if image['count'] == 0:
            if elapsed >= self.first_frame_timeout_s - 1e-9:
                state = 'no_frames'
                message = f'{role}：启动后 {elapsed:.1f} s 仍无 RGB 首帧'
            else:
                state = 'waiting_first_image'
                message = f'{role}：等待 RGB 首帧'
        elif image_age is not None and image_age > self.stall_timeout_s:
            state = 'image_stalled'
            message = f'{role}：RGB 已停流 {image_age:.2f} s'
        elif info['count'] == 0:
            if elapsed >= self.first_frame_timeout_s - 1e-9:
                state = 'info_missing'
                message = f'{role}：有 RGB 但启动后 {elapsed:.1f} s 仍无 CameraInfo'
            else:
                state = 'waiting_first_info'
                message = f'{role}：等待 CameraInfo'
        elif info_age is not None and info_age > self.info_stall_timeout_s:
            state = 'info_stalled'
            message = f'{role}：CameraInfo 已停流 {info_age:.2f} s'
        elif fps is not None and fps < self.expected_fps[role] * self.min_fps_ratio:
            state = 'low_fps'
            message = f'{role}：实测 {fps:.2f} fps，低于期望 {self.expected_fps[role]} fps'
        return {
            'state': state,
            'message': message,
            'expected_fps': self.expected_fps[role],
            'fps': None if fps is None else round(fps, 3),
            'image': {
                'count': image['count'],
                'last_age_ms': None if image_age is None else round(image_age * 1000, 2),
                'header_age_ms': None if image_header_age_ms is None else round(image_header_age_ms, 2),
                'max_gap_ms': round(image['max_gap_ns'] / 1e6, 2),
            },
            'info': {
                'count': info['count'],
                'last_age_ms': None if info_age is None else round(info_age * 1000, 2),
                'header_age_ms': None if info_header_age_ms is None else round(info_header_age_ms, 2),
                'max_gap_ms': round(info['max_gap_ns'] / 1e6, 2),
            },
        }

    def snapshot(self, now=None, wall_ns=None):
        now = time.monotonic() if now is None else now
        wall_ns = time.time_ns() if wall_ns is None else wall_ns
        if not math.isfinite(now):
            raise ValueError('健康快照的单调时间无效')
        roles = {role: self._snapshot_role(role, now, wall_ns) for role in self.roles}
        fatal = [role for role, row in roles.items() if row['state'] in FATAL_STATES]
        degraded = [role for role, row in roles.items() if row['state'] == 'low_fps']
        waiting = [role for role, row in roles.items() if row['state'].startswith('waiting')]
        if fatal:
            overall = 'fatal'
            message = '；'.join(roles[role]['message'] for role in fatal)
        elif degraded:
            overall = 'degraded'
            message = '；'.join(roles[role]['message'] for role in degraded)
        elif waiting:
            overall = 'waiting'
            message = '；'.join(roles[role]['message'] for role in waiting)
        else:
            overall = 'ok'
            message = f'{len(self.roles)} 路相机正常'
        return {
            'schema_version': SCHEMA,
            'overall': overall,
            'message': message,
            'fatal_roles': fatal,
            'degraded_roles': degraded,
            'waiting_roles': waiting,
            'roles': roles,
        }

    def fatal_roles(self, now=None):
        return list(self.snapshot(now).get('fatal_roles', ()))

    def healthy(self, now=None):
        snapshot = self.snapshot(now)
        return snapshot['overall'] == 'ok'

    def usable(self, now=None):
        """low_fps 仍可用；只有 no_frames/停流/CameraInfo 缺失视为不可用。"""
        return not self.fatal_roles(now)
