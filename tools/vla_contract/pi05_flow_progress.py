"""香蕉装盒流程的实测进展检查。依据上一条下发指令与新反馈，不产生补偿力矩。"""
from collections import deque
import math

import numpy as np

from pi05_chunk_guard import gripper_command_counts


def validate_progress(cfg):
    limits = {'preopen_mm': (30., 65.), 'no_progress_seconds': (5., 15.),
              'trim_speed_mm_s': (.03, .15), 'unload_timeout_seconds': (1., 2.)}
    if not isinstance(cfg, dict) or set(cfg) != set(limits):
        raise ValueError('双臂进展检查配置字段错误')
    for key, (lo, hi) in limits.items():
        x = cfg[key]
        if type(x) not in (int, float) or not math.isfinite(x) or not lo <= x <= hi:
            raise ValueError('双臂进展检查参数无效：' + key)


def feedback_time(fb, now):
    source = fb.get('source_monotonic_ns')
    if (type(source) is not int or source < 0 or not 0 <= round(now * 1e9) - source <= 80_000_000
            or type(fb.get('status')) is not int or fb['status'] & 0x3f or not fb['status'] & 0x40
            or not all(isinstance(fb.get(k), (float, int, np.floating)) and not isinstance(fb[k], bool)
                       and math.isfinite(fb[k]) for k in ('position_m', 'effort_nm'))):
        raise ValueError('夹爪进展检查缺少新鲜有效的原始反馈')
    return source


class FlowProgress:
    """大开口偏差时检查两爪进展，另按任务阶段检查长期无位移。"""
    def __init__(self, settings):
        validate_progress(settings)
        self.timeout = settings['no_progress_seconds']
        self.key = self.anchor = self.since = None
        self.reset_reason = None
        self.samples = [deque(), deque()]
        self.direction = [0, 0]
        self.last_source = [None, None]
        self.started_open = [False, False]
        self.record = {}

    def _gripper(self, i, now, fb, command, active):
        window = self.samples[i]
        if not active:
            window.clear()
            return
        source = feedback_time(fb, now)
        last = self.last_source[i]
        if last is not None and source < last:
            raise ValueError('夹爪进展检查反馈时间回退')
        self.last_source[i] = source
        actual = fb['position_m'] * 1000
        target = gripper_command_counts(command[7*i+6], i) / 1000
        gap = target - actual
        direction = 1 if gap >= 20 else -1 if gap <= -20 else 0
        if direction != self.direction[i] or not direction:
            window.clear()
        self.direction[i] = direction
        if not direction or source == last:
            return
        window.append((source, actual))
        while len(window) > 1 and window[1][0] <= source - 300_000_000:
            window.popleft()
        if source - window[0][0] >= 300_000_000:
            # 反向运动同样不算进展。预期接触及锁存状态由专门的夹持保护负责。
            if direction * (actual - window[0][1]) <= .5:
                action = '张开' if direction > 0 else '闭合'
                raise ValueError(f'{"左右"[i]}爪{action}停滞，停止推进，指令 {target:.3f} mm，'
                                 f'实测 {actual:.3f} mm，负载 {fb["effort_nm"]:.3f} N·m')

    def check(self, now, actual, command, feedback, sequence, banana, grip):
        phase = sequence.phase
        left = phase == 'left_banana' and banana.phase in ('await_closing', 'preclosing', 'releasing')
        right = (phase == 'right_lift' and grip.phase in ('await_open', 'await_contact')
                 or phase == 'right_place' and grip.phase in ('releasing', 'release_finishing'))
        for i, active in enumerate((left, right)):
            self._gripper(i, now, feedback[i], command, active)
        key = (phase, banana.phase, grip.phase, sequence.final_ready)
        # 锁存意图的反复出现、动作块刷新、微小抖动都不重置停滞时间。
        reason = None
        if key != self.key:
            reason = 'phase'
        elif np.max(abs(actual[[6, 13]] - self.anchor[[6, 13]])) >= .003:
            reason = 'gripper'
        elif (np.max(abs(actual[:6]-self.anchor[:6])) >= math.radians(2)
              or np.max(abs(actual[7:13]-self.anchor[7:13])) >= math.radians(2)):
            reason = 'joint'
        if reason:
            self.reset_reason = reason
            self.since, self.key, self.anchor = now, key, actual.copy()
        seconds = now - self.since
        waiting = sequence.waiting_for or ('return_intent' if sequence.final_ready else
                  'handoff_settle' if sequence.pending_handoff_at is not None else
                  'approach_reference' if sequence.goal is None else 'arrival_or_intent')
        self.record = dict(phase=phase, waiting_for=waiting, stationary_seconds=seconds,
                           last_progress_monotonic_ns=round(self.since*1e9), reset_reason=self.reset_reason)
        # 预紧等细微运动另有带标定依据的超时，不能被大位移判断误杀。
        if seconds >= self.timeout and banana.phase not in ('preclosing','acquiring','await_fresh'):
            raise ValueError(f'阶段 {phase} 连续 {seconds:.2f} s 无实测进展，等待 {waiting}，'
                             f'左爪 {banana.phase}，右爪 {grip.phase}，停止推进')

    def guard_start(self, desired, command, actual, phase, banana, grip):
        """首次预张开之前，空闭合区内保持上次指令，不反复压紧机械止点。"""
        for i, active in enumerate((phase == 'left_banana' and banana == 'await_closing',
                                    phase == 'right_lift' and grip == 'await_open')):
            if not active or self.started_open[i]:
                continue
            pos = 7*i + 6
            if max(gripper_command_counts(v[pos], i) for v in (desired, command, actual)) >= 5000:
                self.started_open[i] = True
                continue
            desired = desired.copy()
            desired[[pos,14+i]] = command[[pos,14+i]]
            return desired, i
        return desired, None
