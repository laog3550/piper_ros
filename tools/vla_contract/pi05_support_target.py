"""从连续模型预测选取停留目标，先到位，再进入右臂静止保持。"""
from collections import deque
import math

import numpy as np

from pi05_motion_handoff import desired_at
from pi05_support_hold import SupportArmHold

SCHEMA = 'piper_support_model_target/1'
_RANGES = {
    'lookahead_start_seconds': (.2, .8),
    'lookahead_end_seconds': (.6, 1.5),
    'forecast_span_deg': (1., 10.),
    'history_span_deg': (1., 12.),
    'history_window_seconds': (.6, 3.),
    'confirm_seconds': (.3, 2.),
    'arrival_error_deg': (.2, 2.),
    'arrival_span_deg': (.1, 2.),
    'arrival_confirm_seconds': (.2, 2.),
    'transition_seconds': (.1, .5),
    'reach_timeout_seconds': (1., 20.),
    'acquisition_timeout_seconds': (2., 30.),
}


def validate_target(settings):
    if not isinstance(settings, dict) or settings.get('schema_version') != SCHEMA:
        raise ValueError('模型停留目标配置版本无效')
    if set(settings) - (set(_RANGES) | {'schema_version', 'min_chunks', 'release_min_chunks'}):
        raise ValueError('模型停留目标配置含未知字段')
    for key, (lo, hi) in _RANGES.items():
        v = settings.get(key)
        if type(v) not in (int, float) or not math.isfinite(v) or not lo <= v <= hi:
            raise ValueError('模型停留目标参数无效：' + key)
    for key in ('min_chunks', 'release_min_chunks'):
        if type(settings.get(key)) is not int or not 3 <= settings[key] <= 10:
            raise ValueError('模型停留目标至少需要3个不同的新动作块：' + key)
    if (settings['lookahead_start_seconds'] >= settings['lookahead_end_seconds']
            or settings['history_window_seconds'] < settings['confirm_seconds']
            or settings['reach_timeout_seconds'] <= settings['arrival_confirm_seconds']):
        raise ValueError('模型停留目标时间窗口冲突')
    return dict(settings)


class GoalSupportArmHold(SupportArmHold):
    """夹持、预测平台与跨块一致性满足后，追踪固定目标并实测到位再静止。

    一次夹持只选择一个目标，抵达前不追逐后续模型噪声。只保持六关节；夹爪
    由独立搬运保持管理。完成后的持续同向新预测触发恢复模型放置动作。
    """
    def __init__(self, settings, dim=16):
        super().__init__(settings, dim)
        self.cfg = validate_target(settings['model_target'])
        self.hold_indices = self.joints.copy()
        self.effort = None
        self.goal_lower = self.goal_upper = None
        self.goal_samples = deque()
        self.arrival_samples = deque()
        self.last_sequence = -1
        self.last_forecast_time = None
        self.last_update_time = None
        self.forecast = None
        self.forecast_span_deg = None
        self.acquisition_started = None
        self.reach_started = None
        self.goal_source_sequences = []
        self.arrival_error_deg = None
        self.command_error_deg = None
        self.departure_direction = None
        self.departure_sequences = set()
        self.cycle_complete = False

    @property
    def engaged(self):
        return self.target is not None and self.phase in ('reaching', 'holding', 'fault')

    @property
    def allows_gripper_release(self):
        return self.cycle_complete and self.phase == 'released' and self.release_reason == 'model_intent'

    def configure_goal_limits(self, lower, upper):
        lower, upper = np.asarray(lower, float), np.asarray(upper, float)
        if (lower.shape != (6,) or upper.shape != (6,) or not np.isfinite(lower).all()
                or not np.isfinite(upper).all() or np.any(lower >= upper)):
            raise ValueError('模型停留目标缺少有效的本次执行限位')
        self.goal_lower, self.goal_upper = lower.copy(), upper.copy()

    def reset_for_transport(self, now):
        if self.engaged:
            raise ValueError('右臂目标保持尚未结束，不能重置搬运周期')
        self.phase = 'idle'
        self.target = None
        self.cycle_complete = False
        self.acquisition_started = now
        self.reach_started = self.locked_at = self.released_at = None
        self.release_reason = self.release_since = None
        self.last_sequence = -1
        self.last_forecast_time = None
        self.last_update_time = None
        self.departure_direction = None
        self.departure_sequences.clear()
        self.goal_source_sequences = []
        self.forecast = self.forecast_span_deg = None
        self.arrival_error_deg = self.command_error_deg = None
        self.target_ready = self.contact_ready = self.other_ready = False
        for samples in (self.goal_samples, self.arrival_samples, self.contact_samples, self.other_samples):
            samples.clear()

    def _fail(self, now, message):
        self.phase = 'fault'
        self.release_reason = message
        self.transitions.append({'event': 'fault', 'reason': message, 'monotonic_s': now})
        raise ValueError(message)

    def _forecast(self, predicted, observed, elapsed):
        start = elapsed + self.cfg['lookahead_start_seconds']
        end = min(elapsed + self.cfg['lookahead_end_seconds'], 1.599999)
        if start >= end:
            return None
        poses = np.array([desired_at(predicted, observed, t)[self.joints]
                          for t in np.linspace(start, end, 7)])
        poses = np.clip(poses, self.goal_lower, self.goal_upper)
        self.forecast_span_deg = float(np.rad2deg(np.ptp(poses, axis=0).max()))
        return np.median(poses, axis=0)

    def update(self, *, now, actual, command, feedback, predicted, observed, elapsed,
               other_held=False, sequence=None):
        actual, command, predicted, observed = (np.asarray(v, float) for v in (actual, command, predicted, observed))
        if (actual.shape != (self.dim,) or command.shape != actual.shape or observed.shape != actual.shape
                or predicted.shape != (16, self.dim)
                or not all(np.isfinite(v).all() for v in (actual, command, predicted, observed))
                or not math.isfinite(now) or not math.isfinite(elapsed) or not 0 <= elapsed < 1.6
                or type(sequence) is not int or sequence < self.last_sequence):
            raise ValueError('模型停留目标缺少有效反馈、动作块或时刻')
        if self.goal_lower is None:
            raise ValueError('模型停留目标尚未绑定执行限位')
        if self.last_update_time is not None and not 0 < now - self.last_update_time <= .1 + 1e-9:
            raise ValueError('模型到位保持反馈周期中断或时间回退')
        self.last_update_time = now
        if self.phase == 'fault':
            raise ValueError(self.release_reason)
        if self.cycle_complete:
            return None
        if self.acquisition_started is None:
            self.acquisition_started = now
        self.contact_ready = self._contact_ready(now, feedback, actual)
        self.other_ready = (self._other_active(now, predicted, observed)
                            or self.settings['hold_when_other_held'] and bool(other_held))
        self.other_held = bool(other_held)
        fresh = sequence != self.last_sequence
        if fresh:
            if self.last_forecast_time is not None and now - self.last_forecast_time > .4:
                self.goal_samples.clear()
                self.release_since = None
                self.departure_sequences.clear()
                self.departure_direction = None
            self.last_sequence, self.last_forecast_time = sequence, now
            self.forecast = self._forecast(predicted, observed, elapsed)
        if self.phase == 'idle':
            if now - self.acquisition_started >= self.cfg['acquisition_timeout_seconds']:
                self._fail(now, '右臂尚未形成稳定的模型停留目标，停止推进并保持夹持')
            if not self.contact_ready or not self.other_ready:
                self.goal_samples.clear()
                return None
            while self.goal_samples and self.goal_samples[0][0] < now - self.cfg['history_window_seconds']:
                self.goal_samples.popleft()
            if not fresh or self.forecast is None or self.forecast_span_deg > self.cfg['forecast_span_deg']:
                return None
            self.goal_samples.append((now, sequence, self.forecast.copy()))
            span = float(np.rad2deg(np.ptp([x[2] for x in self.goal_samples], axis=0).max()))
            self.target_ready = bool(len(self.goal_samples) >= self.cfg['min_chunks']
                and now - self.goal_samples[0][0] >= self.cfg['confirm_seconds'] - 1e-9
                and span <= self.cfg['history_span_deg'])
            if not self.target_ready:
                return None
            self.target = command.copy()
            self.target[self.joints] = np.median([x[2] for x in self.goal_samples], axis=0)
            self.lock_opening = float(feedback[self.arm]['position_m']) * 1000
            self.lock_effort = abs(float(feedback[self.arm]['effort_nm']))
            self.goal_source_sequences = [x[1] for x in self.goal_samples]
            self.reach_started = now
            self.phase = 'reaching'
            self.transitions.append({'event': 'target_selected', 'monotonic_s': now})
            return 'target_selected'
        if self.phase == 'reaching':
            self.arrival_error_deg = float(np.rad2deg(abs(actual[self.joints] - self.target[self.joints])).max())
            self.command_error_deg = float(np.rad2deg(abs(command[self.joints] - self.target[self.joints])).max())
            if self.arrival_error_deg <= self.cfg['arrival_error_deg'] and self.command_error_deg <= 1e-6:
                self.arrival_samples.append((now, actual[self.joints].copy()))
                while len(self.arrival_samples) > 2 and self.arrival_samples[1][0] <= now - self.cfg['arrival_confirm_seconds']:
                    self.arrival_samples.popleft()
                span = float(np.rad2deg(np.ptp([x[1] for x in self.arrival_samples], axis=0)).max())
                if (now - self.arrival_samples[0][0] >= self.cfg['arrival_confirm_seconds'] - 1e-9
                        and span <= self.cfg['arrival_span_deg']):
                    self.phase = 'holding'
                    self.locked_at = now
                    self.transitions.append({'event': 'locked', 'monotonic_s': now})
                    return 'locked'
            else:
                self.arrival_samples.clear()
            if now - self.reach_started >= self.cfg['reach_timeout_seconds']:
                self._fail(now, f'右臂未到模型停留目标，停止推进并保持夹持；最大误差 {self.arrival_error_deg:.3f}°')
            return None
        if self.phase != 'holding':
            raise ValueError('模型停留目标保持状态无效')
        if now - self.locked_at >= self.settings['max_hold_seconds']:
            self._fail(now, '右臂静止保持超时，停止推进并保留夹持指令')
        if fresh and self.forecast is not None:
            delta = self.forecast - self.target[self.joints]
            direction = np.where(abs(delta) > np.deg2rad(self.settings['release_delta_deg']), np.sign(delta), 0).astype(int)
            common = direction if self.departure_direction is None else np.where(direction == self.departure_direction, direction, 0)
            if not np.any(direction) or now - self.locked_at < self.settings['min_hold_seconds']:
                self.release_since = None
                self.departure_sequences.clear()
                self.departure_direction = None
            else:
                if self.release_since is None or not np.any(common):
                    self.release_since = now
                    self.departure_sequences.clear()
                    common = direction
                self.departure_direction = common
                self.departure_sequences.add(sequence)
                if (now - self.release_since >= self.settings['release_confirm_seconds'] - 1e-9
                        and len(self.departure_sequences) >= self.cfg['release_min_chunks']):
                    self.cycle_complete = True
                    return self._release(now, 'model_intent')
        elif fresh:
            self.release_since = None
            self.departure_sequences.clear()
            self.departure_direction = None
        return None

    def apply(self, value):
        result = np.asarray(value, float).copy()
        if result.ndim not in (1, 2) or result.shape[-1] != self.dim or not np.isfinite(result).all():
            raise ValueError('模型停留目标维度或数值无效')
        if self.engaged:
            result[..., self.joints] = self.target[self.joints]
        return result

    def release_for_transport(self, now):
        if self.engaged:
            raise ValueError('右臂到位保持尚未交回模型，不能提前松爪')
        return None

    def record(self):
        return {**super().record(), 'engaged': self.engaged,
                'goal_source_sequences': list(self.goal_source_sequences),
                'forecast_span_deg': self.forecast_span_deg,
                'arrival_error_deg': self.arrival_error_deg, 'command_error_deg': self.command_error_deg,
                'arrival_confirmation_seconds': 0. if not self.arrival_samples else self.arrival_samples[-1][0] - self.arrival_samples[0][0],
                'release_confirmed_chunks': len(self.departure_sequences),
                'allows_gripper_release': self.allows_gripper_release}

    def metadata(self):
        return {**super().metadata(), 'held_indices': self.joints.tolist(),
                '说明': '连续模型平台预测确认目标，按原限幅到位并实测稳定后保持六关节；夹爪独立保持，同向新预测确认后恢复放置。'}
