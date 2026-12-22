"""示教阶段交接：单臂执行，另一臂锁定；末段回位才放行双臂。无硬件依赖。"""
from collections import deque
import hashlib
import json
import math
from pathlib import Path

import numpy as np

from pi05_pregrasp_motion import checked_evidence, flange_transform
from pi05_release_retreat import tool_segment, retreat_distance

ROOT = Path(__file__).resolve().parents[2]
SCHEMA = 'piper_arm_sequence/2'
ROLES = ('left_wait', 'right_hold', 'left_raised', 'right_place', 'left_post', 'right_finish', 'return_left', 'return_right')
_RANGES = {
    'capture_max_deg': (5., 25.), 'capture_rms_deg': (3., 12.),
    'capture_speed_deg_s': (5., 45.), 'arrival_span_deg': (.2, 2.),
    'arrival_confirm_seconds': (.3, 1.), 'minimum_phase_seconds': (.5, 3.),
    'guide_velocity_deg_s': (5., 25.), 'guide_acceleration_deg_s2': (20., 90.),
    'reach_timeout_seconds': (3., 15.), 'phase_timeout_seconds': (20., 120.),
    'max_reference_projection_deg': (.2, 8.),
    'return_progress_deg': (5., 25.), 'return_alignment': (.7, 1.),
    'return_confirm_seconds': (.3, 2.),
    'held_drift_deg': (1., 5.), 'held_drift_confirm_seconds': (.2, 1.),
    'handoff_intent_deg': (5., 15.), 'handoff_remaining_deg': (5., 15.),
    'handoff_confirm_seconds': (.3, 1.), 'handoff_span_deg': (1., 4.),
    'handoff_direction_cosine': (.5, 1.),
}
_LID_SETTLE_RANGES = {
    'entry_confirm_seconds': (.08, .3), 'entry_span_deg': (1., 3.),
    'settle_seconds': (.3, 1.), 'settle_span_deg': (.5, 2.),
    'exit_margin_deg': (.2, 2.), 'max_wait_seconds': (1., 5.),
}


def validate_lid_settle(cfg):
    required = {'schema_version', 'enabled', 'entry_min_chunks', *_LID_SETTLE_RANGES}
    if (not isinstance(cfg, dict) or cfg.get('schema_version') != 'piper_lid_handoff_settle/1'
            or type(cfg.get('enabled')) is not bool
            or required - set(cfg) or set(cfg) - required - {'entry_region_deg', 'next_arm_intent_source'}):
        raise ValueError('托盖交接保持配置字段或版本无效')
    if 'entry_region_deg' in cfg:
        region = np.asarray(cfg['entry_region_deg'], float)
        if (region.shape != (6,) or not np.isfinite(region).all()
                or np.any(region < 2.) or np.any(region > 8.)):
            raise ValueError('托盖交接识别区域须为六轴2～8°，不能代替指令限位')
    if cfg.get('next_arm_intent_source', 'short_horizon') not in ('short_horizon', 'chunk_end'):
        raise ValueError('托盖后的接续意图来源必须为短期预测或动作块末点')
    for name, (lo, hi) in _LID_SETTLE_RANGES.items():
        value = cfg[name]
        if type(value) not in (int, float) or not math.isfinite(value) or not lo <= value <= hi:
            raise ValueError('托盖交接保持参数无效：' + name)
    if type(cfg['entry_min_chunks']) is not int or not 2 <= cfg['entry_min_chunks'] <= 4:
        raise ValueError('托盖预确认需要至少2个不同的新动作块')
    if cfg['max_wait_seconds'] <= cfg['settle_seconds'] or cfg['entry_confirm_seconds'] >= cfg['settle_seconds']:
        raise ValueError('托盖交接保持时间窗口冲突')


def validate_place_settle(cfg, *, schema='piper_place_handoff_settle/1', label='放盒'):
    if not isinstance(cfg, dict) or cfg.get('schema_version') != schema:
        raise ValueError(label + '交接保持配置版本无效')
    region = np.asarray(cfg.get('entry_region_deg'), float)
    if (region.shape != (6,) or not np.isfinite(region).all()
            or np.any(region < 2.) or np.any(region > 8.)):
        raise ValueError(label + '交接识别区域须为六轴2～8°，不能代替指令限位')
    if cfg.get('next_arm_intent_source', 'short_horizon') not in ('short_horizon', 'chunk_end'):
        raise ValueError(label + '后的接续意图来源必须为短期预测或动作块末点')
    if 'verify_tracking_after_hold' in cfg and (schema != 'piper_place_handoff_settle/1'
            or type(cfg['verify_tracking_after_hold']) is not bool):
        raise ValueError('暂停后跟随确认开关只能用于放盒阶段，且须为布尔值')
    mode = cfg.get('entry_mode', 'reference')
    if mode not in ('reference', 'released_retreat') or (mode != 'reference' and schema != 'piper_place_handoff_settle/1'):
        raise ValueError('释放退出入口只适用于放盒交接')
    if mode == 'released_retreat':
        distance = cfg.get('release_retreat_mm')
        if (type(distance) not in (int, float) or not math.isfinite(distance) or not 100. <= distance <= 200.
                or cfg.get('verify_tracking_after_hold') is not True):
            raise ValueError('放盒退出须为100～200 mm，并保留暂停后的精确跟随确认')
        binding = cfg.get('kinematics_evidence')
        if not isinstance(binding, dict) or set(binding) != {'path', 'sha256'}:
            raise ValueError('放盒退出缺少正解来源摘要绑定')
        checked_evidence(binding, 'right')
    elif 'release_retreat_mm' in cfg or 'kinematics_evidence' in cfg:
        raise ValueError('放盒退出参数须显式启用释放退出入口')
    base = {k: v for k, v in cfg.items() if k not in (
        'entry_region_deg', 'next_arm_intent_source', 'verify_tracking_after_hold',
        'entry_mode', 'release_retreat_mm', 'kinematics_evidence')}
    base['schema_version'] = 'piper_lid_handoff_settle/1'
    validate_lid_settle(base)


def load_settings(settings):
    cfg = settings.get('arm_sequence')
    if cfg is None:
        return None
    required = {'schema_version', 'enabled', 'references', 'arrival_error_deg',
                'return_min_chunks', 'handoff_region_deg', 'handoff_min_chunks', *_RANGES}
    if (not isinstance(cfg, dict) or cfg.get('schema_version') != SCHEMA
            or type(cfg.get('enabled')) is not bool
            or required - set(cfg) or set(cfg) - required - {
                'lid_handoff_settle', 'place_handoff_settle', 'post_handoff_settle', 'final_handoff_settle'}):
        raise ValueError('双臂阶段配置字段或版本无效')
    if 'lid_handoff_settle' in cfg:
        validate_lid_settle(cfg['lid_handoff_settle'])
    if 'place_handoff_settle' in cfg:
        validate_place_settle(cfg['place_handoff_settle'])
        if cfg['place_handoff_settle'].get('entry_mode') == 'released_retreat':
            close = settings.get('transport_grip', {}).get('post_release_hold', {}).get('empty_close', {})
            if (not settings.get('transport_grip', {}).get('post_release_hold', {}).get('enabled')
                    or not close.get('enabled')):
                raise ValueError('释放退出交接需要实测释放保持及空爪闭合确认')
    for key, schema, label in [('post_handoff_settle', 'piper_post_handoff_settle/1', '回落'),
                                ('final_handoff_settle', 'piper_final_handoff_settle/1', '末段')]:
        if key in cfg:validate_place_settle(cfg[key], schema=schema, label=label)
    for key, (lo, hi) in _RANGES.items():
        v = cfg[key]
        if type(v) not in (int, float) or not math.isfinite(v) or not lo <= v <= hi:
            raise ValueError('双臂阶段参数无效：' + key)
    tol = np.asarray(cfg['arrival_error_deg'], float)
    if (tol.shape != (6,) or not np.isfinite(tol).all() or np.any(tol < .5)
            or np.any(tol > [3., 3., 3., 3., 5., 3.])):
        raise ValueError('阶段识别需要六轴局部到位范围，不能代替安全限位')
    region = np.asarray(cfg['handoff_region_deg'], float)
    if region.shape != (6,) or not np.isfinite(region).all() or np.any(region < 2.) or np.any(region > 8.):
        raise ValueError('交接区域需要六轴2～8°的局部范围')
    if type(cfg['handoff_min_chunks']) is not int or not 3 <= cfg['handoff_min_chunks'] <= 10:
        raise ValueError('动作交接需要至少3个不同的新块')
    if type(cfg['return_min_chunks']) is not int or not 3 <= cfg['return_min_chunks'] <= 10:
        raise ValueError('末段回位需要至少3个不同的新动作块')
    if (cfg['capture_rms_deg'] > cfg['capture_max_deg']
            or cfg['reach_timeout_seconds'] >= cfg['phase_timeout_seconds']):
        raise ValueError('双臂阶段距离或超时参数冲突')
    binding = cfg['references']
    if not isinstance(binding, dict) or set(binding) != {'path', 'sha256'}:
        raise ValueError('缺少示教阶段参考摘要绑定')
    path = (ROOT / binding['path']).resolve()
    if not path.is_relative_to(ROOT / 'config'):
        raise ValueError('示教阶段参考须位于项目config目录')
    data = path.read_bytes()
    if hashlib.sha256(data).hexdigest() != binding['sha256']:
        raise ValueError('示教阶段参考摘要不一致')
    refs = json.loads(data)
    count = refs.get('episode_count')
    if (refs.get('schema_version') != 'piper_demonstration_arm_phases/2'
            or refs.get('training_split') != 'train' or type(count) is not int or count < 3
            or set(refs.get('references', {})) != set(ROLES)):
        raise ValueError('阶段参考只能来自可追溯的训练示教')
    ids = None
    for role in ROLES:
        rows = refs['references'][role]
        if not isinstance(rows, list) or len(rows) != count:
            raise ValueError('阶段参考数量不完整')
        role_ids = [r.get('episode_id') for r in rows]
        if len(set(role_ids)) != count or any(not isinstance(i, str) or not i for i in role_ids):
            raise ValueError('示教来源标识无效或重复')
        if ids is not None and role_ids != ids:
            raise ValueError('各阶段的示教对应关系不一致')
        ids = role_ids
        for row in rows:
            pose = np.asarray(row.get('joint_pose_rad'), float)
            frames = row.get('frame_range')
            if (pose.shape != (6,) or not np.isfinite(pose).all()
                    or not isinstance(frames, list) or len(frames) != 2
                    or any(type(v) is not int for v in frames) or not 0 <= frames[0] <= frames[1]
                    or not isinstance(row.get('data_file_sha256'), str)
                    or len(row['data_file_sha256']) != 64):
                raise ValueError('示教姿态、帧区间或来源摘要无效')
    return {'settings': dict(cfg), 'references': refs['references']}


class ArmSequence:
    """用近场示教参考收敛停留姿态，实测到位后交接，不依赖模型输出静止目标。"""
    def __init__(self, config, initial, lower, upper):
        self.cfg, self.refs = config['settings'], config['references']
        self.lower, self.upper = np.asarray(lower, float), np.asarray(upper, float)
        initial = np.asarray(initial, float)
        if (initial.shape != (16,) or not np.isfinite(initial).all()
                or self.lower.shape != (12,) or self.upper.shape != (12,)
                or not np.isfinite(self.lower).all() or not np.isfinite(self.upper).all()
                or np.any(self.lower >= self.upper)):
            raise ValueError('阶段交接缺少16维初始指令或12维执行限位')
        self.phase = 'left_banana'
        self.active_arm = 0
        self.holds = {1: initial.copy()}
        self.started = self.last_now = self.phase_at = None
        self.last_sequence = -1
        self.history = deque()
        self.arrival = deque()
        self.goal = self.goal_at = self.goal_role = self.goal_source = None
        self.guide_velocity = np.zeros(6)
        self.exemplar = None
        self.final_ready = False
        self.return_since = None
        self.return_sequences = set()
        self.events = deque(maxlen=20)
        self.arrival_error = None
        self.command_error = None
        self.nearest_error = None
        self.reason = None
        self.return_arrival = deque()
        self.hold_actual = {}
        self.hold_drift_since = {}
        self.actual = initial.copy()
        self.intent_since = None
        self.intent_direction = None
        self.intent_sequences = set()
        self.pending_handoff_at = None
        self.pending_entry_chunks = 0
        self.waiting_for = None
        self.placement_release_confirmed = False
        self.handoff_metrics = None
        self.release_anchor = None
        self.release_retreat_mm = None
        self.natural_place_goal = False

    @staticmethod
    def indices(arm):
        return np.r_[np.arange(arm * 7, arm * 7 + 7), 14 + arm]

    def frozen(self, arm):
        return arm in self.holds

    def gripper_frozen(self, arm):
        return self.frozen(arm) and not (arm == 1 and self.allows_empty_close)

    @property
    def release_retreat_enabled(self):
        cfg = self.cfg.get('place_handoff_settle', {})
        return cfg.get('enabled', False) and cfg.get('entry_mode') == 'released_retreat'

    @property
    def allows_empty_close(self):
        # 退出达标后右爪即可按模型目标空爪闭合，不再等待左臂接续意图。
        return self.release_retreat_enabled and self.phase == 'right_place' and self.natural_place_goal

    def hold_indices(self, arm):
        return np.arange(7, 13) if arm == 1 and self.allows_empty_close else self.indices(arm)

    def retreat_is_clear(self, actual, command):
        return (self.release_anchor is not None and retreat_distance(self.release_anchor,
            [tool_segment(actual[7:13]), tool_segment(command[7:13])])
            >= self.cfg['place_handoff_settle']['release_retreat_mm'])

    def guard_retreat(self, desired, command):
        """退出达标后禁止右臂指令目标回退靠近盒体，只保持或继续增大退出距离。"""
        result = np.asarray(desired, float).copy()
        if not (self.release_retreat_enabled and self.phase == 'right_place' and self.natural_place_goal):
            return result
        if self.release_anchor is None:
            return result
        command = np.asarray(command, float)
        current = retreat_distance(self.release_anchor, [tool_segment(command[7:13])])
        proposed = retreat_distance(self.release_anchor, [tool_segment(result[7:13])])
        if proposed < current - 1e-6:
            result[7:13] = command[7:13]
        return result

    def apply(self, value):
        result = np.asarray(value, float).copy()
        if result.ndim not in (1, 2) or result.shape[-1] != 16 or not np.isfinite(result).all():
            raise ValueError('阶段目标维度或数值无效')
        for arm, target in self.holds.items():
            i = self.hold_indices(arm)
            result[..., i] = target[i]
        return result

    @property
    def allows_gripper_release(self):
        return (self.phase in ('right_place', 'right_final') and not self.final_ready
                and self.pending_handoff_at is None)

    def _fail(self, message):
        self.reason = message
        raise ValueError(message)

    def _change(self, phase, active, now, command):
        old = self.phase
        self.phase, self.active_arm, self.phase_at = phase, active, now
        self.holds = {arm: command.copy() for arm in range(2) if active != arm}
        if active == 'both':
            self.holds = {}
        self.hold_actual = {arm: self.actual.copy() for arm in self.holds}
        self.hold_drift_since.clear()
        self.goal = self.goal_at = self.goal_role = self.goal_source = None
        self.guide_velocity[:] = 0.
        self.arrival.clear()
        self.arrival_error = self.command_error = None
        self._clear_intent()
        self.pending_handoff_at = None
        self.pending_entry_chunks = 0
        self.waiting_for = None
        self.placement_release_confirmed = False
        self.handoff_metrics = None
        self.nearest_error = None
        self.release_anchor = None
        self.release_retreat_mm = None
        self.natural_place_goal = False
        self.events.append({'from': old, 'to': phase, 'monotonic_s': now})

    def _pose(self, role, row):
        arm = 0 if role in ('left_wait', 'left_raised', 'left_post', 'return_left') else 1
        lo, hi = self.lower[arm * 6:arm * 6 + 6], self.upper[arm * 6:arm * 6 + 6]
        raw = np.asarray(row['joint_pose_rad'], float)
        goal = np.clip(raw, lo, hi)
        # 只允许内侧指令余量等小幅投影，不能把远处示教夹到本次可达边缘。
        if np.max(abs(goal - raw)) > np.deg2rad(self.cfg['max_reference_projection_deg']):
            return None
        return goal

    def _candidate(self, role, actual, command=None):
        arm = 0 if role.startswith('left') else 1
        rows = self.refs[role]
        candidates = []
        for row in rows:
            goal = self._pose(role, row)
            if goal is None:
                continue
            delta = np.rad2deg(goal - actual[arm * 7:arm * 7 + 6])
            maximum, rms = float(np.max(abs(delta))), float(np.sqrt(np.mean(delta ** 2)))
            candidates.append((rms, maximum, goal, row))
        if not candidates:
            self._fail('本次限位内没有可用的示教阶段参考，停止推进')
        def distance(item):
            if role in ('left_wait', 'right_hold'):
                return item[0]
            joints = slice(arm * 7, arm * 7 + 6)
            # 区域判定优先逐轴均合格的实例，避免RMS较小却单轴出界的实例挡住交接。
            values = (actual,) if command is None else (actual, command)
            return max(float(np.max(abs(np.rad2deg(item[2] - v[joints]))
                                     / self.handoff_region())) for v in values)
        best = min(candidates, key=distance)
        self.nearest_error = {'max_deg': best[1], 'rms_deg': best[0]}
        return best

    @property
    def goal_guided(self):
        return self.goal_role in ('left_wait', 'right_hold')

    def arrival_tolerance(self):
        if self.goal_guided:
            return self.cfg['arrival_error_deg']
        tolerance = np.asarray(self.handoff_region(), float)
        cfg = self._handoff_settle_config()
        if cfg is not None and self.goal is not None:
            # 进入仍用原范围；短时预确认和固定后的反馈采用退出滞回，避免边界抖动清零。
            tolerance = tolerance + cfg['exit_margin_deg']
        return tolerance.tolist()

    def _handoff_settle_config(self):
        key = {'left_lid': 'lid_handoff_settle', 'right_place': 'place_handoff_settle',
               'left_settle': 'post_handoff_settle', 'right_final': 'final_handoff_settle'}.get(self.phase)
        cfg = self.cfg.get(key, {})
        return cfg if cfg.get('enabled', False) else None

    def handoff_region(self):
        cfg = self._handoff_settle_config()
        return self.cfg['handoff_region_deg'] if cfg is None else cfg.get('entry_region_deg', self.cfg['handoff_region_deg'])

    def _stable_arrival(self, now, actual, command, arm, goal):
        joints = slice(arm * 7, arm * 7 + 6)
        error = abs(np.rad2deg(actual[joints] - goal))
        self.arrival_error = error.tolist()
        self.command_error = abs(np.rad2deg(command[joints] - goal)).tolist()
        if (self.pending_handoff_at is not None and self._handoff_settle_config().get('verify_tracking_after_hold', False)
                and np.any(abs(np.rad2deg(actual[joints] - command[joints])) > self.cfg['arrival_error_deg'])):
            self.waiting_for = 'held_feedback_tracking'
            self.arrival.clear()
            return False
        command_limit = .1 if self.goal_guided else np.asarray(self.arrival_tolerance())
        if (np.any(error > self.arrival_tolerance()) or np.any(np.asarray(self.command_error) > command_limit)):
            self.arrival.clear()
            return False
        self.arrival.append((now, actual[joints].copy()))
        seconds = self.cfg['arrival_confirm_seconds'] if self.goal_guided else self.cfg['handoff_confirm_seconds']
        span = self.cfg['arrival_span_deg'] if self.goal_guided else self.cfg['handoff_span_deg']
        if self.pending_handoff_at is not None:
            cfg = self._handoff_settle_config()
            seconds, span = cfg['settle_seconds'], cfg['settle_span_deg']
        while len(self.arrival) > 2 and self.arrival[1][0] <= now - seconds:
            self.arrival.popleft()
        return (now - self.arrival[0][0] >= seconds - 1e-9
                and np.max(np.ptp([p for _, p in self.arrival], axis=0))
                <= np.deg2rad(span))

    def _return_intent(self, now, actual, model, sequence, transport_active):
        good = not transport_active
        for arm, role in enumerate(('return_left', 'return_right')):
            rows = [r for r in self.refs[role] if r['episode_id'] == self.exemplar]
            goal = self._pose(role, rows[0])
            if goal is None:
                return False
            joints = slice(arm * 7, arm * 7 + 6)
            towards = goal - actual[joints]
            delta = model[joints] - actual[joints]
            distance, progress = np.linalg.norm(towards), np.linalg.norm(delta)
            if np.max(abs(towards)) <= np.deg2rad(5.):
                continue
            good &= (progress >= np.deg2rad(self.cfg['return_progress_deg'])
                     and np.dot(towards, delta) >= self.cfg['return_alignment'] * distance * progress
                     and np.linalg.norm(goal - model[joints]) < distance)
        if not good:
            self.return_since = None
            self.return_sequences.clear()
            return False
        if self.return_since is None:
            self.return_since = now
        self.return_sequences.add(sequence)
        return (now - self.return_since >= self.cfg['return_confirm_seconds']
                and len(self.return_sequences) >= self.cfg['return_min_chunks'])

    def _clear_intent(self):
        self.intent_since = self.intent_direction = None
        self.intent_sequences.clear()

    def _handoff_intent(self, now, command, model, sequence):
        arm = self.active_arm
        joints = slice(arm * 7, arm * 7 + 6)
        other = slice((1 - arm) * 7, (1 - arm) * 7 + 6)
        delta = model[other] - command[other]
        if (np.max(abs(model[joints] - command[joints])) > np.deg2rad(self.cfg['handoff_remaining_deg'])
                or np.max(abs(delta)) < np.deg2rad(self.cfg['handoff_intent_deg'])):
            self._clear_intent()
            return False
        direction = delta / np.linalg.norm(delta)
        if (self.intent_direction is not None
                and np.dot(direction, self.intent_direction) < self.cfg['handoff_direction_cosine']):
            self._clear_intent()
        if self.intent_since is None:
            self.intent_since, self.intent_direction = now, direction
        self.intent_sequences.add(sequence)
        return (now - self.intent_since >= self.cfg['handoff_confirm_seconds']
                and len(self.intent_sequences) >= self.cfg['handoff_min_chunks'])

    def _final_stop_intent(self, now, command, model, sequence):
        # 只确认右臂短期动作已经收尾；双臂回位仍由原独立方向与新块门禁放行。
        if np.max(abs(model[7:13] - command[7:13])) > np.deg2rad(self.cfg['handoff_remaining_deg']):
            self._clear_intent()
            return False
        if self.intent_since is None:self.intent_since = now
        self.intent_sequences.add(sequence)
        return (now - self.intent_since >= self.cfg['handoff_confirm_seconds']
                and len(self.intent_sequences) >= self.cfg['handoff_min_chunks'])

    def _begin_handoff_hold(self, now, command, actual):
        cfg = self._handoff_settle_config()
        if (self.intent_since is None or now - self.intent_since < cfg['entry_confirm_seconds']
                or len(self.intent_sequences) < cfg['entry_min_chunks']
                or not self.history or now - self.history[0][0] < .15):
            return False
        arm = self.active_arm
        joints = slice(arm * 7, arm * 7 + 6)
        samples = np.asarray([value[joints] for _, value in self.history])
        tracking = abs(np.rad2deg(actual[joints] - command[joints]))
        if self.phase == 'right_place' and cfg.get('verify_tracking_after_hold', False):
            # 已释放后可先暂停追噪声，再按原跟随门槛确认；捕获活动与偏差均受现有上限约束。
            activity = float(np.max(np.sum(abs(np.diff(np.rad2deg(samples), axis=0)), axis=0))
                             / (now - self.history[0][0]))
            tracking_limit = np.maximum(self.cfg['arrival_error_deg'], self.cfg['held_drift_deg'])
            motion_ok = activity <= self.cfg['capture_speed_deg_s']
            if self.handoff_metrics is not None:
                self.handoff_metrics.update(entry_activity_deg_s=activity, prehold_tracking_deg=tracking.tolist(),
                                            prehold_tracking_limit_deg=tracking_limit.tolist())
        else:
            tracking_limit = self.cfg['arrival_error_deg']
            motion_ok = np.max(np.ptp(samples, axis=0)) <= np.deg2rad(cfg['entry_span_deg'])
        if not motion_ok or np.any(tracking > tracking_limit):
            return False
        self.holds[arm] = command.copy()
        self.hold_actual[arm] = actual.copy()
        self.hold_drift_since.pop(arm, None)
        self.pending_handoff_at = now
        self.pending_entry_chunks = len(self.intent_sequences)
        self.arrival.clear()
        self._clear_intent()
        self.events.append({'event': 'hold_for_handoff', 'role': self.goal_role,
                            'monotonic_s': now, 'command_joint_rad': command[joints].tolist()})
        return True

    def update(self, *, now, actual, command, model, sequence, banana_phase, transport_active, handoff_model=None,
               transport_confirmed=None, transport_released=False, transport_empty_closed=False, right_end_pose=None):
        actual, command, model = (np.asarray(v, float) for v in (actual, command, model))
        handoff_model = model if handoff_model is None else np.asarray(handoff_model, float)
        if (any(v.shape != (16,) or not np.isfinite(v).all() for v in (actual, command, model, handoff_model))
                or not math.isfinite(now) or type(sequence) is not int or sequence < self.last_sequence
                or type(transport_released) is not bool or type(transport_empty_closed) is not bool
                or self.last_now is not None and not 0 < now - self.last_now <= .1):
            self._fail('双臂阶段反馈周期中断、序号回退或数值无效')
        intent_source = 'short_horizon'
        settle_cfg = self._handoff_settle_config()
        if (settle_cfg is not None and settle_cfg.get('next_arm_intent_source') == 'chunk_end'
                and type(self.active_arm) is int):
            # 工作臂完成度仍看短期预测；被保持臂的接续意图取完整动作块末点。
            # 这只影响交接分类，不能把末点直接作为机械臂执行目标。
            handoff_model = handoff_model.copy()
            other = slice((1 - self.active_arm) * 7, (1 - self.active_arm) * 7 + 6)
            handoff_model[other] = model[other]
            intent_source = 'chunk_end'
        if type(self.active_arm) is int:
            arm = self.active_arm
            joints, other = slice(arm * 7, arm * 7 + 6), slice((1 - arm) * 7, (1 - arm) * 7 + 6)
            self.handoff_metrics = {
                'active_remaining_deg': float(np.max(abs(np.rad2deg(handoff_model[joints] - command[joints])))),
                'next_arm_intent_deg': float(np.max(abs(np.rad2deg(handoff_model[other] - command[other])))),
                'next_arm_intent_source': intent_source,
            }
        else:self.handoff_metrics = None
        if self.started is None:
            self.started = self.phase_at = now
        self.last_now, self.last_sequence = now, sequence
        self.actual = actual.copy()
        self.placement_release_confirmed = self.phase == 'right_place' and transport_released and not transport_active
        if self.phase == 'right_place' and self.release_retreat_enabled:
            end_pose = np.asarray(right_end_pose, float)
            if (end_pose.shape != (6,) or not np.isfinite(end_pose).all()
                    or np.max(abs(flange_transform(actual[7:13])[:3, 3] - end_pose[:3])) > 1.):
                self._fail('放盒退出正解与新鲜右臂末端反馈不符，停止推进')
            current = [tool_segment(actual[7:13]), tool_segment(command[7:13])]
            if self.placement_release_confirmed:
                if self.release_anchor is None:
                    self.release_anchor = current
                    self.events.append({'event': 'release_retreat_anchor', 'monotonic_s': now})
                self.release_retreat_mm = retreat_distance(self.release_anchor, current)
                self.handoff_metrics['release_retreat_mm'] = self.release_retreat_mm
        for arm in self.holds:
            joints = slice(arm * 7, arm * 7 + 6)
            if arm not in self.hold_actual or now - self.phase_at < .6:
                self.hold_actual[arm] = actual.copy()
                continue
            drift = np.max(abs(np.rad2deg(actual[joints] - self.hold_actual[arm][joints])))
            if drift > self.cfg['held_drift_deg']:
                self.hold_drift_since.setdefault(arm, now)
                if now - self.hold_drift_since[arm] >= self.cfg['held_drift_confirm_seconds']:
                    self._fail(('左', '右')[arm] + '臂固定指令期间实测持续漂移，停止推进并保留夹持')
            else:
                self.hold_drift_since.pop(arm, None)
        self.history.append((now, actual.copy()))
        while len(self.history) > 2 and self.history[1][0] < now - .2:
            self.history.popleft()
        if now - self.phase_at > self.cfg['phase_timeout_seconds']:
            detail = '（右夹爪尚未确认稳定夹持）' if self.waiting_for == 'right_gripper_contact' else ''
            ending = '，停止推进并保留最后指令' if detail else '，停止推进并保留夹持'
            self._fail('双臂阶段超时：' + self.phase + detail + ending)
        if self.phase == 'left_banana':
            if banana_phase == 'released':
                self._change('left_retract', 0, now, command)
            return None
        if self.phase == 'returned':
            return None
        if self.phase == 'both_return':
            near = True
            for arm, role in enumerate(('return_left', 'return_right')):
                row = next(r for r in self.refs[role] if r['episode_id'] == self.exemplar)
                goal = self._pose(role, row)
                joints = slice(arm * 7, arm * 7 + 6)
                near &= (goal is not None and np.max(abs(actual[joints] - goal)) <= np.deg2rad(5.)
                         and np.max(abs(command[joints] - goal)) <= np.deg2rad(5.))
            if not near:
                self.return_arrival.clear()
                return None
            self.return_arrival.append((now, actual.copy()))
            while len(self.return_arrival) > 2 and self.return_arrival[1][0] <= now - .6:
                self.return_arrival.popleft()
            joints = np.r_[np.arange(6), np.arange(7, 13)]
            if (now - self.return_arrival[0][0] >= .6
                    and np.max(np.ptp([v[joints] for _, v in self.return_arrival], axis=0))
                    <= np.deg2rad(self.cfg['arrival_span_deg'])):
                self._change('returned', None, now, command)
                return 'returned'
            return None  # 这是示教末段识别，不是视觉任务成功判定。
        if self.final_ready:
            if self._return_intent(now, actual, model, sequence, transport_active):
                self._change('both_return', 'both', now, command)
                return 'handoff'
            return None
        role = {'left_retract': 'left_wait', 'right_lift': 'right_hold',
                'left_lid': 'left_raised', 'right_place': 'right_place',
                'left_settle': 'left_post', 'right_final': 'right_finish'}[self.phase]
        arm = self.active_arm
        if now - self.phase_at < self.cfg['minimum_phase_seconds']:
            return None
        ready = transport_active if transport_confirmed is None else transport_confirmed
        if self.phase == 'right_lift' and not ready:
            self.waiting_for = 'right_gripper_contact'
            return None
        self.waiting_for = None
        settle_cfg = self._handoff_settle_config()
        if self.pending_handoff_at is not None:
            placing = self.phase == 'right_place'
            final = self.phase == 'right_final'
            label = {'right_place': '右臂放盒', 'left_lid': '左臂托盖',
                     'left_settle': '左臂回落', 'right_final': '右臂末段'}[self.phase]
            if placing and not self.placement_release_confirmed:
                self._fail(label + '已锁存，但右爪未保持卸载；保持双臂，停止交接')
            if placing and self.natural_place_goal and not self.retreat_is_clear(actual, command):
                self._fail('放盒后右臂退出距离不足，保持双臂，不闭合夹爪或交接')
            if final and transport_active:
                self._fail(label + '已锁存，但右爪重新形成夹持；保持双臂，不放行回位')
            if now - self.pending_handoff_at > settle_cfg['max_wait_seconds']:
                self._fail(label + '已锁存，但稳定或另一臂接续确认超时；保持双臂并保留夹爪指令')
            stable = self._stable_arrival(now, actual, command, arm, self.goal)
            intent = (self._final_stop_intent(now, command, handoff_model, sequence) if final
                      else self._handoff_intent(now, command, handoff_model, sequence))
            if placing and self.natural_place_goal and not transport_empty_closed:
                self.waiting_for = 'right_empty_close'
            if stable and intent and not (placing and self.natural_place_goal and not transport_empty_closed):
                if final:
                    self.final_ready = True
                    self.pending_handoff_at = None
                    self.return_since = None;self.return_sequences.clear()
                    self.events.append({'event': 'final_hold_confirmed', 'role': 'right_finish',
                                        'monotonic_s': now})
                    return 'final_held'
                next_phase, active = {'right_place': ('left_settle', 0), 'left_lid': ('right_place', 1),
                                      'left_settle': ('right_final', 1)}[self.phase]
                self._change(next_phase, active, now, command)
                return 'handoff'
            return None
        if self.phase in ('right_place', 'right_final') and transport_active:
            # 未卸载的盒子不能据关节姿态认定已放置，更不能解锁双臂回位。
            return None
        if self.phase == 'right_place' and settle_cfg is not None and not self.placement_release_confirmed:
            self.waiting_for = 'right_gripper_unload'
            self._clear_intent()
            return None
        if self.phase == 'right_place' and self.release_retreat_enabled:
            if self.release_retreat_mm is None or self.release_retreat_mm < settle_cfg['release_retreat_mm']:
                self.waiting_for = 'right_release_retreat'
                self._clear_intent()
                return None
            # 用这次释放后的自然停留指令作为待确认目标，不驱动右臂追历史示教角度。
            self.goal, self.goal_at, self.goal_role = command[7:13].copy(), now, 'right_place'
            self.goal_source = None
            self.natural_place_goal = True
            self._handoff_intent(now, command, handoff_model, sequence)
            if self._begin_handoff_hold(now, command, actual):
                return 'holding_for_handoff'
            self.waiting_for = 'right_place_stop_intent_or_tracking'
            return None
        if self.goal is None:
            rms, maximum, goal, row = self._candidate(role, actual, command)
            speed = float('inf')
            if now - self.history[0][0] >= .15:
                speed = np.max(abs(np.rad2deg(actual[arm * 7:arm * 7 + 6]
                    - self.history[0][1][arm * 7:arm * 7 + 6]))) / (now - self.history[0][0])
            if role in ('left_wait', 'right_hold'):
                if (maximum > self.cfg['capture_max_deg'] or rms > self.cfg['capture_rms_deg']
                        or speed > self.cfg['capture_speed_deg_s']):
                    return None
            else:
                # 只在模型已走到交接区域时观察，不为接近区域而替换工作臂的路径。
                joints = slice(arm * 7, arm * 7 + 6)
                region = np.deg2rad(self.handoff_region())
                if np.any(abs(actual[joints] - goal) > region) or np.any(abs(command[joints] - goal) > region):
                    self._clear_intent()
                    return None
            self.goal, self.goal_at, self.goal_role, self.goal_source = goal, now, role, row
            if role in ('right_hold', 'right_finish'):
                self.exemplar = row['episode_id']
            self.events.append({'event': 'near_reference', 'role': role,
                                'episode_id': row['episode_id'], 'monotonic_s': now})
        if self.goal_guided and now - self.goal_at > self.cfg['reach_timeout_seconds']:
            blocked = [] if self.arrival_error is None else [
                f'joint{i + 1}误差{error:.3f}°/门槛{limit:g}°'
                for i, (error, limit) in enumerate(zip(self.arrival_error, self.arrival_tolerance()))
                if error > limit]
            detail = '（' + '；'.join(blocked) + '）' if blocked else ''
            self._fail('示教近场目标未实测到位：' + role + detail + '，停止推进并保留夹持')
        stable = self._stable_arrival(now, actual, command, arm, self.goal)
        if self.phase == 'right_final' and settle_cfg is not None:
            intent = self._final_stop_intent(now, command, handoff_model, sequence)
        else:
            intent = self.goal_guided or self.phase == 'right_final' or self._handoff_intent(
                now, command, handoff_model, sequence)
        if settle_cfg is not None:
            within = (np.all(np.asarray(self.arrival_error) <= self.arrival_tolerance())
                      and np.all(np.asarray(self.command_error) <= self.arrival_tolerance()))
            if within and self._begin_handoff_hold(now, command, actual):
                return 'holding_for_handoff'
            if not within:
                self.goal = self.goal_at = self.goal_role = self.goal_source = None
                self._clear_intent()
            return None
        if not stable or not intent:
            if not self.goal_guided and (np.any(np.asarray(self.arrival_error) > self.arrival_tolerance())
                    or np.any(np.asarray(self.command_error) > self.arrival_tolerance())):
                self.goal = self.goal_at = self.goal_role = self.goal_source = None
                self._clear_intent()
            return None
        if self.phase == 'right_final':
            self.final_ready = True
            self.holds[1] = command.copy()
            self.hold_actual[1] = actual.copy()
            return None
        next_phase, active = {'left_retract': ('right_lift', 1),
                              'right_lift': ('left_lid', 0), 'left_lid': ('right_place', 1),
                              'right_place': ('left_settle', 0), 'left_settle': ('right_final', 1)}[self.phase]
        self._change(next_phase, active, now, command)
        return 'handoff'

    def guide(self, desired, command, dt):
        result = self.apply(desired)
        if self.goal is not None and self.goal_guided and not self.final_ready:
            if not math.isfinite(dt) or not 0 < dt <= .04:
                raise ValueError('示教近场收敛周期无效')
            arm = self.active_arm
            joints = slice(arm * 7, arm * 7 + 6)
            error = self.goal - command[joints]
            acceleration = np.deg2rad(self.cfg['guide_acceleration_deg_s2'])
            # 为本周期位移预留制动距离，避免连续制动公式在离散末步产生速度骤降。
            speed = np.minimum(np.sqrt((acceleration * dt) ** 2 + 2 * acceleration * abs(error))
                               - acceleration * dt,
                               np.deg2rad(self.cfg['guide_velocity_deg_s']))
            velocity = np.sign(error) * np.minimum(speed, abs(error) / dt)
            self.guide_velocity += np.clip(velocity - self.guide_velocity, -acceleration * dt, acceleration * dt)
            step = self.guide_velocity * dt
            step = np.sign(error) * np.minimum(abs(step), abs(error))
            result[joints] = command[joints] + step
        return result

    def record(self):
        settled_final = self.final_ready and self.phase == 'right_final'
        return {'phase': self.phase, 'active_arm': None if self.pending_handoff_at is not None or settled_final else (
                    ('left', 'right')[self.active_arm] if type(self.active_arm) is int else self.active_arm),
                'held_arms': [('left', 'right')[arm] for arm in sorted(self.holds)],
                'trajectory_source': 'handoff_hold' if self.pending_handoff_at is not None or settled_final else (
                    'demonstration_near_goal' if self.goal is not None and self.goal_guided else 'model'),
                'handoff_pending': self.pending_handoff_at is not None,
                'handoff_hold_seconds': 0. if self.pending_handoff_at is None else self.last_now - self.pending_handoff_at,
                'handoff_entry_chunks': self.pending_entry_chunks,
                'waiting_for': self.waiting_for,
                'placement_release_confirmed': self.placement_release_confirmed,
                'place_entry_mode': 'released_retreat' if self.release_retreat_enabled else 'reference',
                'release_retreat_mm': self.release_retreat_mm,
                'natural_place_goal': self.natural_place_goal,
                'handoff_metrics': self.handoff_metrics,
                'handoff_intent_chunks': len(self.intent_sequences),
                'goal_role': self.goal_role, 'goal_joint_rad': None if self.goal is None else self.goal.tolist(),
                'goal_episode_id': None if self.goal_source is None else self.goal_source['episode_id'],
                'arrival_error_deg': self.arrival_error, 'nearest_reference_error': self.nearest_error,
                'arrival_tolerance_deg': self.arrival_tolerance(), 'command_error_deg': self.command_error,
                'arrival_blocking_joints': [] if self.arrival_error is None else [
                    'joint' + str(i + 1) for i, (error, limit) in enumerate(zip(
                        self.arrival_error, self.arrival_tolerance())) if error > limit],
                'final_work_reference_reached': self.final_ready, 'reason': self.reason,
                'events': list(self.events)}
