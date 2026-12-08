"""动作块的位置/速度连续交接与明确抓取阶段的空闲臂保持；不连接硬件。"""
import math

import numpy as np

from pi05_chunk_guard import desired_at, numeric_chunk


def velocity_at(actions, state, elapsed):
    """与 desired_at 使用同一段线性插值。"""
    if not math.isfinite(elapsed) or not 0 <= elapsed < 1.6:
        raise ValueError('动作块速度采样时刻无效')
    index = int(elapsed/.1)
    before = state if index == 0 else actions[index-1]
    return (actions[index]-before)/.1


class VelocityContinuousTransition:
    """用三次 Hermite 偏置衔接新块，起点继承已下发位置和速度。"""
    def __init__(self, seconds):
        if not math.isfinite(seconds) or not 0 < seconds <= .5:
            raise ValueError('连续交接时长须大于0且不超过0.5秒')
        self.seconds = seconds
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
        if elapsed < 0:
            # 极快推理时锚点早于新观测；仅为计算连续偏置延长首段，不执行过去的动作。
            slope = velocity_at(actions, state, 0.)
            target = state+elapsed*slope
        else:
            target, slope = desired_at(actions, state, elapsed), velocity_at(actions, state, elapsed)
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
