"""动作块的位置/速度连续交接与明确抓取阶段的空闲臂保持；不连接硬件。"""
import math
from collections import deque
import hashlib
import json
from pathlib import Path

import numpy as np

from pi05_chunk_guard import desired_at, numeric_chunk, LOWER, UPPER
from pi05_action_interpolation import ActionInterpolator, INTERPOLATION_METHODS

ROOT = Path(__file__).resolve().parents[2]


def load_return_wait_config(settings):
    """加载与现场、抓取侧及摘要绑定的回撤等待区域；缺省不启用。"""
    cfg = settings.get('post_release_return_hold')
    if cfg is None:
        return None
    ranges = {'entry_confirm_seconds': (.2, 3.), 'resume_confirm_seconds': (.1, 1.),
              'resume_margin_deg': (.5, 5.), 'settle_span_deg': (.5, 5.),
              'lookahead_start_seconds': (0., .5), 'lookahead_end_seconds': (.5, 1.2)}
    if not isinstance(cfg, dict) or set(cfg) != {'region', *ranges}:
        raise ValueError('回撤等待保持配置字段不完整或含未知字段')
    for key, (lower, upper) in ranges.items():
        value = cfg[key]
        if type(value) not in (int, float) or not math.isfinite(value) or not lower <= value <= upper:
            raise ValueError('回撤等待保持参数无效：' + key)
    if cfg['lookahead_end_seconds'] <= cfg['lookahead_start_seconds']:
        raise ValueError('回撤等待保持的前瞻窗口无效')
    binding = cfg['region']
    if not isinstance(binding, dict) or not isinstance(binding.get('path'), str):
        raise ValueError('回撤等待保持缺少区域绑定')
    path = (ROOT / binding['path']).resolve()
    if not path.is_relative_to(ROOT/'config'):
        raise ValueError('回撤等待区域须位于项目config目录')
    content = path.read_bytes()
    if hashlib.sha256(content).hexdigest() != binding.get('sha256'):
        raise ValueError('回撤等待区域摘要不匹配')
    region = json.loads(content)
    if (not isinstance(region, dict) or region.get('schema_version') != 'piper_return_wait_region/1'
            or region.get('side') != settings.get('side')
            or region.get('site_id') != settings.get('site_id')):
        raise ValueError('回撤等待区域与抓取侧或现场不一致')
    lower, upper = (np.asarray(region.get(k), float) for k in ('joint_lower_rad', 'joint_upper_rad'))
    if (lower.shape != (6,) or upper.shape != (6,) or not np.isfinite(lower).all()
            or not np.isfinite(upper).all() or np.any(lower >= upper)
            or np.any(lower < LOWER) or np.any(upper > UPPER)
            or np.any(upper-lower > np.deg2rad(30.))):
        raise ValueError('回撤等待区域须为驱动范围内的六关节局部区域')
    return {**cfg, 'lower': lower, 'upper': upper, 'region_sha256': binding['sha256']}


def velocity_at(actions, state, elapsed):
    """与 desired_at 使用同一段线性插值。"""
    if not math.isfinite(elapsed) or not 0 <= elapsed < 1.6:
        raise ValueError('动作块速度采样时刻无效')
    index = int(elapsed/.1)
    before = state if index == 0 else actions[index-1]
    return (actions[index]-before)/.1


class VelocityContinuousTransition:
    """用三次 Hermite 偏置衔接新块，起点继承已下发位置和速度。"""
    def __init__(self, seconds, *, interpolation='linear'):
        if not math.isfinite(seconds) or not 0 < seconds <= .5:
            raise ValueError('连续交接时长须大于0且不超过0.5秒')
        self.seconds = seconds
        if interpolation not in INTERPOLATION_METHODS:
            raise ValueError('未知关节插值方式')
        self.interpolation = interpolation
        self.offset = None
        self.velocity_offset = None
        self.started = None

    def begin(self, actions, state, reference, *, position, velocity, anchor_time):
        actions, state = numeric_chunk(actions, state)
        position, velocity = np.asarray(position, float), np.asarray(velocity, float)
        if (position.shape != state.shape or velocity.shape != state.shape
                or not np.isfinite(position).all() or not np.isfinite(velocity).all()
                or not all(math.isfinite(x) for x in (reference, anchor_time))):
            raise ValueError('连续交接缺少有限的同维位置、速度和时间')
        elapsed = anchor_time-reference
        curve = ActionInterpolator(actions, state, self.interpolation)
        if elapsed < 0:
            # 极快推理时锚点早于新观测；仅为计算连续偏置延长首段，不执行过去的动作。
            slope = curve.velocity(0.)
            target = state+elapsed*slope
        else:
            target, slope = curve.position(elapsed), curve.velocity(elapsed)
        self.offset = position-target
        self.velocity_offset = velocity-slope
        self.started = anchor_time

    def weight(self, now):
        if self.started is None or not math.isfinite(now):
            raise ValueError('连续交接尚未初始化或采样时间无效')
        u = min(1., max(0., (now-self.started)/self.seconds))
        return (1+2*u)*(1-u)**2

    def apply(self, desired, now):
        desired = np.asarray(desired, float)
        if self.offset is None or desired.shape != self.offset.shape or not np.isfinite(desired).all():
            raise ValueError('连续交接目标未初始化、维度不符或包含非有限数')
        weight = self.weight(now)
        u = min(1., max(0., (now-self.started)/self.seconds))
        return desired + weight*self.offset + self.seconds*u*(1-u)**2*self.velocity_offset


class InactiveArmHold:
    """首次抓取只锁定另一臂，released 后一次性恢复双臂模型控制。"""
    def __init__(self, initial_command, *, active_side):
        initial = np.asarray(initial_command, float)
        if initial.shape not in ((14,), (16,)) or not np.isfinite(initial).all() or active_side not in ('left', 'right'):
            raise ValueError('阶段保持缺少有效起始目标或抓取侧')
        self.arm = 1 if active_side == 'left' else 0
        self.side = ('left', 'right')[self.arm]
        self.indices = np.r_[self.arm*7:self.arm*7+7]
        if initial.size == 16:
            self.indices = np.r_[self.indices, 14+self.arm]
        self.target = initial.copy()
        self.active = True
        self.released_at = None

    def apply(self, value):
        result = np.asarray(value, float).copy()
        if result.ndim not in (1, 2) or result.shape[-1] != self.target.size or not np.isfinite(result).all():
            raise ValueError('阶段保持目标维度不符或包含非有限数')
        if self.active:
            result[..., self.indices] = self.target[self.indices]
        return result

    def release(self, phase, now):
        if self.active and phase == 'released':
            if not math.isfinite(now):
                raise ValueError('阶段保持释放时间无效')
            self.active = False
            self.released_at = now
            return True
        return False

    def record(self):
        return {'side': self.side, 'active': self.active, 'release_phase': 'released',
                'held_indices': self.indices.tolist(), 'target': self.target[self.indices].tolist(),
                'released_at_monotonic': self.released_at}


class ReturnedArmHold:
    """释放、回撤到已绑定等待区域后锁定六关节；持续离区意图恢复一次。"""
    def __init__(self, cfg, *, side, dim):
        if side not in ('left', 'right') or dim not in (14, 16):
            raise ValueError('回撤等待保持的侧别或维度无效')
        self.cfg = cfg
        self.side = side
        self.arm = ('left', 'right').index(side)
        self.dim = dim
        self.indices = np.arange(self.arm*7, self.arm*7+6)
        self.phase = 'await_release'
        self.active = False
        self.target = None
        self.last_sequence = -1
        self.last_time = None
        self.samples = deque()
        self.resume_since = None
        self.resume_direction = None
        self.locked_at = None
        self.released_at = None
        self.forecast = None
        self.transitions = []

    def apply(self, value):
        result = np.asarray(value, float).copy()
        if result.ndim not in (1, 2) or result.shape[-1] != self.dim or not np.isfinite(result).all():
            raise ValueError('回撤等待保持目标维度不符或包含非有限数')
        if self.active:
            result[..., self.indices] = self.target
        return result

    def update(self, phase, now, sequence, actual, command, actions, state, elapsed):
        if phase != 'released' or self.phase == 'completed':
            return None
        if not math.isfinite(now) or type(sequence) is not int or sequence < self.last_sequence:
            raise ValueError('回撤等待保持的时间或动作序号无效')
        if self.phase == 'await_release':
            self.phase = 'await_return'
        actions, state = numeric_chunk(actions, state)
        actual, command = np.asarray(actual, float), np.asarray(command, float)
        if (state.size != self.dim or actual.shape != state.shape or command.shape != state.shape
                or not np.isfinite(actual).all() or not np.isfinite(command).all()
                or not math.isfinite(elapsed) or not 0 <= elapsed < 1.6
                or self.last_time is not None and now < self.last_time):
            raise ValueError('回撤等待保持缺少有效的反馈、指令或块内时刻')
        if sequence == self.last_sequence:
            # 反馈离区仍须清空进入候选；同一模型块不能累计预测确认。
            if not self.active and any(np.any((value < self.cfg['lower']) | (value > self.cfg['upper']))
                                       for value in (actual[self.indices],command[self.indices])):
                self.samples.clear()
            return None
        if self.last_time is not None and now-self.last_time > .4:
            self.samples.clear();self.resume_since = None;self.resume_direction = None
        self.last_sequence, self.last_time = sequence, now
        start = elapsed+self.cfg['lookahead_start_seconds']
        end = min(elapsed+self.cfg['lookahead_end_seconds'], 1.599999)
        if start >= end:
            self.samples.clear();self.resume_since = None;self.resume_direction = None
            return None
        poses = np.array([desired_at(actions, state, t)[self.indices] for t in np.linspace(start, end, 7)])
        self.forecast = np.median(poses, axis=0)
        lower, upper = self.cfg['lower'], self.cfg['upper']
        if self.active:
            margin = np.deg2rad(self.cfg['resume_margin_deg'])
            direction = (self.forecast > upper+margin).astype(int)-(self.forecast < lower-margin).astype(int)
            common = direction if self.resume_direction is None else np.where(direction == self.resume_direction, direction, 0)
            if not np.any(direction):
                self.resume_since = None;self.resume_direction = None
            elif not np.any(common):
                self.resume_since = now;self.resume_direction = direction
            elif self.resume_since is None:
                self.resume_since = now;self.resume_direction = direction
            else:
                self.resume_direction = common
                if now-self.resume_since >= self.cfg['resume_confirm_seconds']-1e-9:
                    self.active = False;self.phase = 'completed';self.released_at = now
                    self.transitions.append({'event':'resumed','monotonic_s':now})
                    return 'resumed'
            return None
        inside = all(np.all((value >= lower) & (value <= upper))
                     for value in (actual[self.indices], command[self.indices], self.forecast))
        if not inside:
            self.samples.clear()
            return None
        self.samples.append((now, actual[self.indices].copy(), command[self.indices].copy()))
        duration = self.cfg['entry_confirm_seconds']
        while len(self.samples) > 1 and self.samples[1][0] <= now-duration:
            self.samples.popleft()
        if len(self.samples) < 2 or now-self.samples[0][0] < duration-1e-9:
            return None
        settled = np.max(np.ptp(np.array([s[1:] for s in self.samples]), axis=0)) <= np.deg2rad(self.cfg['settle_span_deg'])
        if not settled:
            self.samples.clear()
            self.samples.append((now, actual[self.indices].copy(), command[self.indices].copy()))
            return None
        self.target = command[self.indices].copy()
        self.active = True;self.phase = 'holding';self.locked_at = now
        self.transitions.append({'event':'locked','monotonic_s':now})
        return 'locked'

    def record(self):
        return {'side':self.side,'phase':self.phase,'active':self.active,
                'held_indices':self.indices.tolist(),'target_joint_rad':None if self.target is None else self.target.tolist(),
                'region_sha256':self.cfg['region_sha256'],'locked_at_monotonic':self.locked_at,
                'released_at_monotonic':self.released_at,
                'forecast_joint_rad':None if self.forecast is None else self.forecast.tolist(),
                'transitions':list(self.transitions)}
