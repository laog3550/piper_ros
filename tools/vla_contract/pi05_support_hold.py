"""支撑臂保持：夹爪已夹稳且另一臂在执行任务时，锁定支撑臂关节和夹爪。

纯数值模块，不连接 ROS/CAN。控制器负责把保持目标写入下发状态，并在保持期间
复用锁定的夹爪载荷，避免模型噪声继续驱动支撑臂。
"""
from collections import deque
import math

import numpy as np

SCHEMA = 'piper_support_hold/1'

_FIELDS = {
    'schema_version',
    'enabled',
    'side',
    'contact_opening_span_mm',
    'contact_effort_nm',
    'contact_confirm_seconds',
    'latch_window_seconds',
    'latch_max_target_span_deg',
    'other_active_deg',
    'other_active_confirm_seconds',
    'latch_confirm_seconds',
    'release_delta_deg',
    'release_confirm_seconds',
    'min_hold_seconds',
    'max_hold_seconds',
    'rearm_seconds',
    'freeze_gripper',
    'hold_when_other_held',
    'model_target',
}

_RANGES = {
    'contact_opening_span_mm': (.1, 2.),
    'contact_effort_nm': (.02, 2.),
    'contact_confirm_seconds': (.2, 2.),
    'latch_window_seconds': (.2, 2.),
    'latch_max_target_span_deg': (2., 30.),
    'other_active_deg': (1., 20.),
    'other_active_confirm_seconds': (.1, 1.),
    'latch_confirm_seconds': (.2, 2.),
    'release_delta_deg': (2., 20.),
    'release_confirm_seconds': (.1, 1.),
    'min_hold_seconds': (.2, 5.),
    'max_hold_seconds': (5., 120.),
    'rearm_seconds': (0., 5.),
}


def validate_settings(settings):
    """校验并返回补全后的配置；未知字段直接拒绝，避免拼写错误静默失效。"""
    if not isinstance(settings, dict):
        raise ValueError('支撑臂保持配置必须是 JSON 对象')
    unknown = set(settings) - _FIELDS
    if unknown:
        raise ValueError('支撑臂保持配置含未知字段：' + '、'.join(sorted(unknown)))
    if settings.get('schema_version') != SCHEMA:
        raise ValueError('支撑臂保持配置版本错误')
    if type(settings.get('enabled')) is not bool:
        raise ValueError('支撑臂保持 enabled 必须为布尔值')
    side = settings.get('side')
    if side not in ('left', 'right'):
        raise ValueError('支撑臂保持侧别必须为 left 或 right')
    normalized = dict(settings)
    for key, (lower, upper) in _RANGES.items():
        value = settings.get(key)
        if type(value) not in (int, float) or not math.isfinite(value) or not lower <= value <= upper:
            raise ValueError(f'支撑臂保持参数 {key} 必须位于 {lower}～{upper}')
        normalized[key] = float(value)
    if type(settings.get('freeze_gripper')) is not bool:
        raise ValueError('支撑臂保持 freeze_gripper 必须为布尔值')
    if type(settings.get('hold_when_other_held')) is not bool:
        raise ValueError('支撑臂保持 hold_when_other_held 必须为布尔值')
    if normalized['max_hold_seconds'] <= normalized['min_hold_seconds']:
        raise ValueError('支撑臂保持 max_hold_seconds 必须大于 min_hold_seconds')
    if settings.get('model_target') is not None:
        from pi05_support_target import validate_target
        normalized['model_target'] = validate_target(settings['model_target'])
    return normalized


class SupportArmHold:
    """在另一臂活跃且支撑夹爪已稳定接触时，锁定支撑臂的七维位置与力矩目标。

    update() 每控制周期调用一次：
      - contact：夹爪开口在确认窗内稳定，实测力矩绝对值高于阈值；
      - other_active：另一臂在当前模型块 1.6 秒末的净位移超过阈值；
      - target_span：支撑臂上一条已下发指令在锁存窗内没有大幅变化。
    三者持续 latch_confirm_seconds 后锁存最后一条已下发指令。锁存后不再随观测
    或反馈刷新；模型对支撑臂给出持续、足够大的离区意图，或夹爪失稳、超过最长
    保持时间时释放。
    """

    def __init__(self, settings, dim=16):
        self.settings = validate_settings(settings)
        if dim not in (14, 16):
            raise ValueError('支撑臂保持只支持 14 或 16 维状态')
        self.dim = dim
        self.arm = 0 if self.settings['side'] == 'left' else 1
        self.other = 1 - self.arm
        self.joints = np.arange(self.arm * 7, self.arm * 7 + 6)
        self.gripper = self.arm * 7 + 6
        self.hold_indices = np.r_[self.joints, self.gripper]
        self.effort = 14 + self.arm if dim == 16 else None
        self.phase = 'idle'
        self.target = None
        self.locked_at = None
        self.released_at = None
        self.release_reason = None
        self.lock_opening = None
        self.lock_effort = None
        self.candidate_since = None
        self.release_since = None
        self.contact_lost_since = None
        self.contact_ready = False
        self.other_ready = False
        self.target_ready = False
        self.other_held = False
        self.contact_samples = deque()
        self.other_samples = deque()
        self.target_samples = deque()
        self.transitions = []

    @property
    def active(self):
        return self.phase == 'holding'

    @property
    def indices(self):
        """与阶段保持的恢复过渡兼容：包含七维位置和可选力矩目标。"""
        return self.hold_indices if self.effort is None else np.r_[self.hold_indices, self.effort]

    def _contact_ready(self, now, feedback, actual):
        values = feedback[self.arm]
        status = values.get('status')
        opening = values.get('position_m')
        effort = values.get('effort_nm')
        if status is None or status & 0x3f or not status & 0x40:
            self.contact_samples.append((now, None, None))
        elif opening is None or effort is None or not math.isfinite(opening) or not math.isfinite(effort):
            self.contact_samples.append((now, None, None))
        else:
            self.contact_samples.append((now, float(opening) * 1000, abs(float(effort))))
        window = self.settings['contact_confirm_seconds']
        while len(self.contact_samples) > 2 and self.contact_samples[1][0] <= now - window:
            self.contact_samples.popleft()
        if len(self.contact_samples) < 2 or now - self.contact_samples[0][0] < window - 1e-9:
            return False
        if any(opening is None for _, opening, _ in self.contact_samples):
            return False
        openings = np.array([opening for _, opening, _ in self.contact_samples])
        efforts = np.array([effort for _, _, effort in self.contact_samples])
        return bool(np.ptp(openings) <= self.settings['contact_opening_span_mm'] + 1e-9
                    and float(np.median(efforts)) >= self.settings['contact_effort_nm'] - 1e-9)

    def _other_active(self, now, predicted, observed):
        other = self.other * 7
        net = np.rad2deg(np.max(np.abs(predicted[-1, other:other + 6] - observed[other:other + 6])))
        self.other_samples.append((now, float(net)))
        window = self.settings['other_active_confirm_seconds']
        while len(self.other_samples) > 2 and self.other_samples[1][0] <= now - window:
            self.other_samples.popleft()
        if len(self.other_samples) < 2 or now - self.other_samples[0][0] < window - 1e-9:
            return False
        return bool(float(np.median([value for _, value in self.other_samples])) >= self.settings['other_active_deg'] - 1e-9)

    def _target_span_ready(self, now, command):
        self.target_samples.append((now, np.asarray(command, dtype=float)[self.joints].copy()))
        window = self.settings['latch_window_seconds']
        while len(self.target_samples) > 2 and self.target_samples[1][0] <= now - window:
            self.target_samples.popleft()
        if len(self.target_samples) < 2 or now - self.target_samples[0][0] < window - 1e-9:
            return False
        span = np.ptp(np.asarray([value for _, value in self.target_samples]), axis=0)
        return bool(float(np.rad2deg(np.max(span))) <= self.settings['latch_max_target_span_deg'] + 1e-9)

    def _latch(self, now, command, feedback):
        values = feedback[self.arm]
        self.target = np.asarray(command, dtype=float).copy()
        self.lock_opening = float(values['position_m']) * 1000
        self.lock_effort = abs(float(values['effort_nm']))
        self.phase = 'holding'
        self.locked_at = now
        self.released_at = None
        self.release_reason = None
        self.candidate_since = None
        self.release_since = None
        self.contact_lost_since = None
        self.transitions.append({'event': 'locked', 'monotonic_s': now})
        return 'locked'

    def _release(self, now, reason):
        self.phase = 'released'
        self.released_at = now
        self.release_reason = reason
        self.release_since = None
        self.contact_lost_since = None
        self.transitions.append({'event': 'released', 'reason': reason, 'monotonic_s': now})
        return 'released'

    def update(self, *, now, actual, command, feedback, predicted, observed, elapsed,
               other_held=False, sequence=None):
        """返回 'locked'、'released' 或 None；所有输入必须是有限的同维数值。"""
        actual = np.asarray(actual, dtype=float)
        command = np.asarray(command, dtype=float)
        predicted = np.asarray(predicted, dtype=float)
        observed = np.asarray(observed, dtype=float)
        if (actual.shape != (self.dim,) or command.shape != (self.dim,)
                or observed.shape != (self.dim,) or predicted.shape != (16, self.dim)
                or not all(np.isfinite(value).all() for value in (actual, command, predicted, observed))
                or not math.isfinite(now) or not math.isfinite(elapsed)):
            raise ValueError('支撑臂保持输入维度或数值无效')
        contact = self._contact_ready(now, feedback, actual)
        other_active = self._other_active(now, predicted, observed)
        other = other_active or (self.settings['hold_when_other_held'] and bool(other_held))
        target_ok = self._target_span_ready(now, command)
        self.contact_ready, self.other_ready, self.target_ready = contact, other, target_ok
        self.other_held = bool(other_held)
        if self.phase in ('idle', 'released'):
            if self.released_at is not None and now - self.released_at < self.settings['rearm_seconds'] - 1e-9:
                self.candidate_since = None
                return None
            if contact and other and target_ok:
                if self.candidate_since is None:
                    self.candidate_since = now
                if now - self.candidate_since >= self.settings['latch_confirm_seconds'] - 1e-9:
                    return self._latch(now, command, feedback)
            else:
                self.candidate_since = None
            return None
        if self.phase == 'holding':
            if now - self.locked_at >= self.settings['max_hold_seconds']:
                return self._release(now, 'max_hold')
            values = feedback[self.arm]
            status = values.get('status')
            opening = values.get('position_m')
            effort = values.get('effort_nm')
            lost = (status is None or status & 0x3f or not status & 0x40
                    or opening is None or effort is None
                    or not math.isfinite(opening) or not math.isfinite(effort)
                    or abs(float(opening) * 1000 - self.lock_opening)
                        > self.settings['contact_opening_span_mm'] * 2 + 1e-9
                    or abs(float(effort)) < self.settings['contact_effort_nm'] * .5 - 1e-9)
            if lost:
                if self.contact_lost_since is None:
                    self.contact_lost_since = now
                elif now - self.contact_lost_since >= self.settings['contact_confirm_seconds'] - 1e-9:
                    return self._release(now, 'contact_lost')
            else:
                self.contact_lost_since = None
            deviation = np.rad2deg(np.max(np.abs(
                predicted[-1, self.joints] - self.target[self.joints])))
            if (deviation > self.settings['release_delta_deg'] + 1e-9
                    and now - self.locked_at >= self.settings['min_hold_seconds'] - 1e-9):
                if self.release_since is None:
                    self.release_since = now
                elif now - self.release_since >= self.settings['release_confirm_seconds'] - 1e-9:
                    return self._release(now, 'model_intent')
            else:
                self.release_since = None
            return None
        raise ValueError('支撑臂保持状态无效')

    def apply(self, value):
        """把锁定的七维位置和力矩目标写回当前下发目标。"""
        result = np.asarray(value, dtype=float).copy()
        if result.ndim not in (1, 2) or result.shape[-1] != self.dim or not np.isfinite(result).all():
            raise ValueError('支撑臂保持目标维度不符或包含非有限数')
        if self.active:
            result[..., self.hold_indices] = self.target[self.hold_indices]
            if self.effort is not None:
                result[..., self.effort] = self.target[self.effort]
        return result

    def release_for_transport(self, now):
        """搬运夹持已确认正常松爪时同步交回关节，避免旧保持覆盖释放目标。"""
        return self._release(now, 'transport_gripper_release') if self.active else None

    def record(self):
        return {
            'side': self.settings['side'],
            'phase': self.phase,
            'active': self.active,
            'reason': self.release_reason,
            'target': None if self.target is None else self.target.tolist(),
            'lock_opening_mm': self.lock_opening,
            'lock_effort_nm': self.lock_effort,
            'held_indices': self.hold_indices.tolist(),
            'effort_index': self.effort,
            'contact_ready': self.contact_ready,
            'other_ready': self.other_ready,
            'other_held': self.other_held,
            'target_ready': self.target_ready,
            'locked_at_monotonic': self.locked_at,
            'released_at_monotonic': self.released_at,
            'transitions': list(self.transitions),
        }

    def metadata(self):
        return {'schema_version': SCHEMA, 'settings': dict(self.settings),
                '说明': '另一臂活跃且支撑夹爪稳定接触时锁定支撑臂；保持期间复用锁定的夹爪载荷。'}
