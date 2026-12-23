"""搬运夹持保持及接触验证：验证期暂停右臂，夹稳后只保持夹爪；纯数值模块。"""
from collections import deque
import math

import numpy as np

from pi05_chunk_guard import RAW_CLOSED, gripper_command_counts
from pi05_action_interpolation import ACTION_PERIOD_SECONDS

SCHEMA = 'piper_transport_grip/2'
_ACQUISITION_RANGES = {'confirm_seconds': (.04, .2), 'effort_nm': (.2, .8),
                       'max_opening_mm': (5., 20.), 'opening_span_mm': (.2, 1.),
                       'min_closing_gap_mm': (.2, 1.), 'max_closing_gap_mm': (1., 2.),
                       'settle_timeout_seconds': (1., 3.)}
_RANGES = {
    'arm_opening_mm': (5., 5.),
    'closing_travel_mm': (1., 20.),
    'min_contact_opening_mm': (1., 10.),
    'contact_effort_nm': (.05, 1.),
    'stable_seconds': (.4, 2.),
    'stable_opening_span_mm': (.1, .4),
    'closing_command_margin_mm': (0., 1.),
    'release_opening_delta_mm': (2., 20.),
    'release_effort_nm': (0., .1),
    'release_confirm_seconds': (.2, 2.),
    'release_commit_seconds': (.1, .5),
    'min_hold_seconds': (.5, 5.),
    'max_hold_seconds': (10., 300.),
    'slip_opening_delta_mm': (.5, 5.),
    'slip_confirm_seconds': (.1, 1.),
}


class TransportGripRefused(ValueError):
    """夹持失稳时停止推进，保留最后已发送的夹持指令。"""


def validate_settings(settings):
    if not isinstance(settings, dict):
        raise ValueError('搬运夹持配置必须为JSON对象')
    allowed = set(_RANGES) | {'schema_version', 'enabled', 'side', 'release_min_chunks', 'acquisition_hold', 'post_release_hold', 'contraction_mode', 'max_contact_opening_mm'}
    if set(settings) - allowed:
        raise ValueError('搬运夹持配置含未知字段')
    if settings.get('schema_version') != SCHEMA or type(settings.get('enabled')) is not bool:
        raise ValueError('搬运夹持版本或开关无效')
    if settings.get('side') != 'right':
        raise ValueError('本流程的搬运夹持只适用于右夹爪')
    if settings.get('contraction_mode', 'strict_width') not in ('strict_width', 'load_supported'):
        raise ValueError('夹持收窄模式须为strict_width或load_supported')
    for key, (lo, hi) in _RANGES.items():
        value = settings.get(key)
        if type(value) not in (int, float) or not math.isfinite(value) or not lo <= value <= hi:
            raise ValueError('搬运夹持参数无效：' + key)
    count = settings.get('release_min_chunks')
    if type(count) is not int or not 2 <= count <= 10:
        raise ValueError('搬运释放须由2～10个不同的新动作块确认')
    if (settings['release_effort_nm'] >= settings['contact_effort_nm']
            or settings['min_contact_opening_mm'] >= settings['arm_opening_mm']
            or settings['max_hold_seconds'] <= settings['min_hold_seconds']
            or settings['slip_opening_delta_mm'] <= settings['stable_opening_span_mm']):
        raise ValueError('搬运夹持接触、失稳或释放范围冲突')
    if 'max_contact_opening_mm' in settings:
        limit = settings['max_contact_opening_mm']
        if (type(limit) not in (int, float) or not math.isfinite(limit)
                or not settings['min_contact_opening_mm'] < limit <= 100.):
            raise ValueError('搬运夹持接触开口上限无效：max_contact_opening_mm')
    acquisition = settings.get('acquisition_hold')
    if acquisition is not None:
        if (not isinstance(acquisition, dict) or acquisition.get('schema_version') != 'piper_grip_acquisition_hold/1'
                or type(acquisition.get('enabled')) is not bool
                or set(acquisition) != {'schema_version', 'enabled', 'min_source_samples', *_ACQUISITION_RANGES}):
            raise ValueError('接触预确认配置字段或版本无效')
        for key, (lo, hi) in _ACQUISITION_RANGES.items():
            v = acquisition[key]
            if type(v) not in (int, float) or not math.isfinite(v) or not lo <= v <= hi:
                raise ValueError('接触预确认参数无效：' + key)
        if (type(acquisition['min_source_samples']) is not int or not 3 <= acquisition['min_source_samples'] <= 10
                or acquisition['effort_nm'] < settings['contact_effort_nm']
                or acquisition['max_opening_mm'] <= settings['min_contact_opening_mm']
                or acquisition['min_closing_gap_mm'] >= acquisition['max_closing_gap_mm']
                or acquisition['max_closing_gap_mm'] > settings['slip_opening_delta_mm']
                or acquisition['settle_timeout_seconds'] <= settings['stable_seconds']):
            raise ValueError('接触预确认不能削弱正式夹稳条件')
    released = settings.get('post_release_hold')
    if released is not None:
        if (not isinstance(released, dict) or set(released) - {'schema_version', 'enabled', 'unload_timeout_seconds', 'empty_close'}
                or {'schema_version', 'enabled', 'unload_timeout_seconds'} - set(released)
                or released.get('schema_version') != 'piper_post_release_hold/1'
                or type(released.get('enabled')) is not bool):
            raise ValueError('放盒后开爪保持配置字段或版本无效')
        seconds = released['unload_timeout_seconds']
        if type(seconds) not in (int, float) or not math.isfinite(seconds) or not 1. <= seconds <= 3.:
            raise ValueError('放盒后实测释放确认时限须为1～3秒')
        close = released.get('empty_close')
        if close is not None:
            ranges = {'opening_mm': (.2, 1.), 'speed_mm_s': (10., 50.),
                      'effort_cap_nm': (.1, .2), 'timeout_seconds': (2., 3.)}
            required = {'schema_version', 'enabled', *ranges}
            if (not isinstance(close, dict) or required - set(close) or set(close) - required - {'target_source'}
                    or close.get('schema_version') != 'piper_empty_close/1' or type(close.get('enabled')) is not bool
                    or close.get('target_source', 'fixed') not in ('fixed', 'model')):
                raise ValueError('放盒后空爪闭合配置字段或版本无效')
            for name, (lo, hi) in ranges.items():
                value = close[name]
                if type(value) not in (int, float) or not math.isfinite(value) or not lo <= value <= hi:
                    raise ValueError('放盒后空爪闭合参数无效：' + name)
            if close['opening_mm'] >= settings['min_contact_opening_mm'] or not released['enabled']:
                raise ValueError('空爪闭合须小于原空闭合排除开口，且需先验证释放')
            if close.get('target_source') != 'model' and 100. / close['speed_mm_s'] + settings['stable_seconds'] >= close['timeout_seconds']:
                raise ValueError('空爪闭合时限不足以覆盖最大开口行程和原稳定确认时间')
    return dict(settings)


def grasp_intent(actions, elapsed, model, peak_mm, settings, sign):
    """按当前闭合方向与相邻预测检查单点噪声，绝不等待关节停稳或下发未来点。"""
    ceiling = peak_mm - settings['closing_travel_mm']
    def closing(point):
        return (gripper_command_counts(point[13], 1)/1000 <= ceiling and sign*point[15] > 0)
    if peak_mm < settings['arm_opening_mm'] or not closing(model):
        return False
    # 第一个预测点在 0.1 s；只检查当前插值段附近的相邻预测。
    index = min(len(actions)-1, int(elapsed/ACTION_PERIOD_SECONDS))
    return any(closing(actions[i]) and closing(actions[i+1])
               for i in range(max(0,index-2), min(index+1,len(actions)-1)))


def limit_grasp_opening(desired, command, model, *, peak_mm, intent, travel_mm, closing_sign=-1):
    """限制跨块开爪过冲；孤立的明显闭合跳点不带动夹爪。"""
    issued, wanted, predicted = (gripper_command_counts(v[13],1)/1000 for v in (command,desired,model))
    adjusted = desired
    if wanted > issued and wanted > predicted:
        adjusted = desired.copy()
        adjusted[13] = RAW_CLOSED[1] + max(issued,predicted)/1000
    elif (not intent and wanted < issued and predicted <= peak_mm-travel_mm
          and predicted <= issued-travel_mm and closing_sign*model[15] > 0):
        adjusted = desired.copy()
        adjusted[[13,15]] = command[[13,15]]
    return adjusted


class TransportGripHold:
    """持续接触后锁存上一条夹爪指令及PI输出，夹稳后关节继续模型。

    可选预确认只固定已经下发的右臂和夹爪指令，待原正式夹稳条件通过才恢复关节。
    松爪同时要求开口增大、目标卸载、持续确认和多个不同的新动作块。
    接触丢失或超时不会自动松开；由调用者停止关节推进。未借用左侧香蕉的
    绝对触物开口、预紧曲线或力矩标定，也不声称已识别盒子或翻盖完成。
    """
    arm = 1
    pos = 13
    effort = 15
    indices = np.array([13, 15])
    all_indices = np.r_[np.arange(7, 14), 15]

    def __init__(self, settings, *, closing_sign):
        self.settings = validate_settings(settings)
        if type(closing_sign) is not int or closing_sign not in (-1, 1):
            raise ValueError('搬运夹持缺少已核对的闭合符号')
        self.sign = closing_sign
        self.phase = 'await_open'
        self.peak_opening_mm = 0.
        self.target = None
        self.lock_opening_mm = None
        self.locked_at = None
        self.release_at = None
        self.release_goal = None
        self.release_since = None
        self.release_sequences = set()
        self.lost_since = None
        self.last_now = None
        self.last_sequence = None
        self.samples = deque()
        self.transitions = deque(maxlen=20)
        self.reason = None
        self.model_command_mm = None
        self.model_effort_nm = None
        self.release_allowed = True
        self.acquisition_samples = deque()
        self.acquisition_started = None
        self.acquisition_opening_mm = None
        self.last_feedback_source_ns = None
        self.fault_holds_joints = False
        self.acquisition_hold_allowed = True
        self.feedback_effort_nm = None
        self.release_opening_observed = False
        self.feedback_opening_mm = None
        self.release_hold_started = self.release_hold_verified_at = None
        self.release_settle_started = None
        self.release_command_ready = False
        self.release_hold_allowed = False
        self.empty_close_started = None
        self.empty_close_goal = None
        self.empty_close_target = None
        self.empty_close_samples = deque()
        self.contact_monitoring = False
        self.minimum_held_opening_mm = None
        self.contraction_accepted = False

    @property
    def active(self):
        return self.phase in ('settling', 'holding', 'released_hold', 'post_release_parked', 'empty_closed', 'fault')

    @property
    def empty_closed(self):
        return self.phase == 'empty_closed'

    @property
    def closes_from_model(self):
        close = self.settings.get('post_release_hold', {}).get('empty_close', {})
        return close.get('enabled', False) and close.get('target_source') == 'model'

    @property
    def empty_effort_cap_nm(self):
        if self.phase in ('post_release_follow', 'post_release_parked', 'empty_closing', 'empty_closed'):
            return self.settings['post_release_hold']['empty_close']['effort_cap_nm']
        return None

    def at_empty_close_lead_limit(self, raw_position, measured_m):
        """空爪仍有明确闭合需求，且已发开口到达反馈领先限制。"""
        if self.phase != 'post_release_follow':
            return False
        target_mm, effort = self.empty_close_target
        issued_mm = gripper_command_counts(raw_position, self.arm) / 1000
        lead_mm = self.settings['post_release_hold']['empty_close']['speed_mm_s'] * .1
        return (target_mm < issued_mm and self.sign * effort > self.settings['release_effort_nm']
                and measured_m * 1000 - issued_mm >= lead_mm - .001)

    @property
    def blocks_handoff(self):
        return self.phase in ('settling', 'holding', 'releasing', 'release_finishing', 'fault')

    @property
    def confirmed(self):
        return self.phase == 'holding'

    @property
    def release_completed(self):
        # 曾执行释放、实测确实张开且窗口已结束、当前已卸载；不声称识别盒体支撑。
        if self.phase in ('released_hold', 'post_release_follow', 'post_release_parked', 'empty_closing', 'empty_closed'):
            return self.release_hold_verified_at is not None
        return (self.release_at is not None and self.phase in ('await_open', 'await_contact')
                and self.release_opening_observed
                and self.feedback_effort_nm is not None
                and (abs(self.feedback_effort_nm) <= self.settings['contact_effort_nm']
                     or self.empty_closed_after_release))

    def _release_feedback_clear(self, target):
        cfg = self.settings
        target_mm = gripper_command_counts(target[self.pos], self.arm) / 1000
        return (self.release_opening_observed
                and self.feedback_opening_mm >= self.lock_opening_mm + cfg['release_opening_delta_mm']
                and self.sign * self.feedback_effort_nm <= cfg['contact_effort_nm']
                and abs(self.feedback_opening_mm - target_mm) <= cfg['slip_opening_delta_mm'])

    def _set_empty_close_goal(self, command, command_mm, target, cycle_dt):
        speed = self.settings['post_release_hold']['empty_close']['speed_mm_s']
        travel = speed * cycle_dt
        # 目标按当前插值刷新。两方向均限速，并约束指令相对反馈的领先量。
        if target[0] > command_mm and self.closes_from_model:
            opening = max(command_mm, min(target[0], command_mm + travel, self.feedback_opening_mm + speed*.1))
        else:
            opening = min(command_mm, max(target[0], command_mm - travel, self.feedback_opening_mm - speed*.1))
        self.empty_close_goal = command.copy()
        self.empty_close_goal[self.pos] = RAW_CLOSED[self.arm] + opening / 1000
        self.empty_close_goal[self.effort] = target[1]

    @property
    def empty_closed_after_release(self):
        # 沿用原正式夹持排除空闭合的2 mm门槛；必须先有实测开爪历史。
        return (self.release_opening_observed and self.feedback_opening_mm is not None
                and 0 <= self.feedback_opening_mm < self.settings['min_contact_opening_mm'])

    @property
    def joints_held(self):
        return self.phase == 'settling' or self.fault_holds_joints

    @property
    def held_indices(self):
        return self.all_indices if self.joints_held else self.indices

    def _phase(self, phase, now):
        self.transitions.append({'from': self.phase, 'to': phase, 'monotonic_s': now})
        self.phase = phase

    def _refuse(self, reason, now):
        self.reason = reason
        self.fault_holds_joints = self.phase == 'settling'
        self._phase('fault', now)
        raise TransportGripRefused(reason)

    def update(self, *, now, command, feedback, model, sequence, allow_release=True, allow_acquisition_hold=True,
               hold_after_release=False, close_after_release=False,
               allow_contact=True):
        command = np.asarray(command, dtype=float)
        model = np.asarray(model, dtype=float)
        if (command.shape != (16,) or model.shape != (16,)
                or not np.isfinite(command).all() or not np.isfinite(model).all()
                or not math.isfinite(now) or type(sequence) is not int or sequence < 0
                or type(allow_release) is not bool or type(allow_acquisition_hold) is not bool
                or type(hold_after_release) is not bool or type(close_after_release) is not bool):
            raise TransportGripRefused('搬运夹持输入维度、数值或动作块序号无效')
        if self.last_now is not None and not 0 < now - self.last_now <= .1:
            raise TransportGripRefused('搬运夹持反馈周期已中断或时间回退')
        if self.last_sequence is not None and sequence < self.last_sequence:
            raise TransportGripRefused('搬运夹持动作块序号回退')
        cycle_dt = .02 if self.last_now is None else min(.04, now - self.last_now)
        self.last_now, self.last_sequence = now, sequence
        self.contraction_accepted = False
        self.release_allowed = allow_release
        self.acquisition_hold_allowed = allow_acquisition_hold
        self.release_hold_allowed = hold_after_release and self.settings.get('post_release_hold', {}).get('enabled', False)
        if not isinstance(feedback, (tuple, list)) or len(feedback) != 2 or not isinstance(feedback[self.arm], dict):
            raise TransportGripRefused('搬运夹持缺少右夹爪反馈')
        value = feedback[self.arm]
        status, opening, effort = (value.get(k) for k in ('status', 'position_m', 'effort_nm'))
        if (type(status) is not int or status & 0x3f or not status & 0x40
                or opening is None or effort is None or not math.isfinite(opening)
                or not math.isfinite(effort) or not -32.768 <= effort <= 32.767):
            raise TransportGripRefused('右夹爪反馈无效、未使能或存在故障')
        opening *= 1000
        self.feedback_effort_nm = effort
        self.feedback_opening_mm = opening
        if (self.release_at is not None and self.lock_opening_mm is not None
                and self.phase in ('releasing', 'release_finishing', 'released_hold', 'await_open', 'await_contact')
                and opening >= self.lock_opening_mm + self.settings['release_opening_delta_mm']):
            self.release_opening_observed = True
        load = self.sign * effort
        source_ns = value.get('source_monotonic_ns')
        source_valid = type(source_ns) is int and source_ns >= 0 and 0 <= round(now * 1e9) - source_ns <= 80_000_000
        if source_ns is not None and not source_valid:
            raise TransportGripRefused('右夹爪原始反馈源时间戳过期、无效或来自未来')
        source_new = source_valid and (self.last_feedback_source_ns is None or source_ns > self.last_feedback_source_ns)
        if source_new:self.last_feedback_source_ns = source_ns
        cfg = self.settings
        model_mm = gripper_command_counts(model[self.pos], self.arm) / 1000
        self.model_command_mm = model_mm
        self.model_effort_nm = float(model[self.effort])
        command_mm = gripper_command_counts(command[self.pos], self.arm) / 1000
        if self.phase == 'fault':
            raise TransportGripRefused(self.reason)
        if close_after_release and self.phase not in ('released_hold', 'post_release_follow', 'post_release_parked', 'empty_closing', 'empty_closed'):
            self._refuse('尚未实测释放，拒绝放盒后的空爪闭合', now)
        close = cfg.get('post_release_hold', {}).get('empty_close', {})
        use_model = self.closes_from_model
        fixed_target = (close.get('opening_mm'), self.sign * cfg['release_effort_nm'])
        close_target = (model_mm, float(model[self.effort])) if use_model else fixed_target
        if use_model and ((self.phase == 'released_hold' and close_after_release)
                          or self.phase in ('post_release_follow', 'post_release_parked')):
            if self.release_hold_verified_at is None or not source_valid:
                self._refuse('放盒后模型跟随缺少实测释放确认或新鲜反馈', now)
            if close_after_release:
                starting = self.phase != 'post_release_follow'
                self.empty_close_target = close_target
                self._set_empty_close_goal(command, command_mm, close_target, cycle_dt)
                if starting:
                    self._phase('post_release_follow', now)
                    return 'post_release_follow_started'
            elif self.release_hold_allowed:
                if self.phase != 'post_release_parked':
                    self.target = command.copy()
                    self._phase('post_release_parked', now)
            else:
                self.peak_opening_mm = opening
                self.samples.clear()
                self.acquisition_samples.clear()
                self._phase('await_open', now)
                return 'release_hold_resumed'
            return None
        if self.phase in ('empty_closing', 'empty_closed'):
            if not self.release_hold_allowed:
                if self.phase == 'empty_closing':
                    self._refuse('空爪闭合尚未实测确认，不能提前交接', now)
                self.peak_opening_mm = opening
                self.samples.clear();self.acquisition_samples.clear()
                self._phase('await_open', now)
                return 'release_hold_resumed'
            if self.phase == 'empty_closed':
                if opening >= cfg['min_contact_opening_mm'] or abs(effort) > cfg['contact_effort_nm']:
                    if self.lost_since is None:self.lost_since = now
                    if now - self.lost_since >= cfg['slip_confirm_seconds'] - 1e-9:
                        self._refuse('放盒后空爪保持期间开口或负载持续异常，停止推进', now)
                else:self.lost_since = None
                if now - self.release_hold_started >= cfg['max_hold_seconds']:
                    self._refuse('放盒后空爪保持超时，停止推进', now)
                return None
            self.target = command.copy()
            if not close_after_release:
                self._refuse('空爪闭合期间释放或阶段条件消失，停止推进', now)
            if not source_valid:
                self._refuse('空爪闭合缺少新鲜原始反馈时间戳', now)
            self.empty_close_target = close_target
            target_reached = (abs(command_mm - close_target[0]) <= .0011
                              and abs(command[self.effort] - close_target[1]) <= .001)
            reached = (0 <= opening < cfg['min_contact_opening_mm']
                       and abs(effort) <= cfg['contact_effort_nm'] and target_reached)
            if reached and source_new:
                self.empty_close_samples.append((now, opening))
                while len(self.empty_close_samples) > 2 and self.empty_close_samples[1][0] <= now - cfg['stable_seconds']:
                    self.empty_close_samples.popleft()
            elif not reached:self.empty_close_samples.clear()
            if (len(self.empty_close_samples) >= 3
                    and now - self.empty_close_samples[0][0] >= cfg['stable_seconds'] - 1e-9
                    and np.ptp([v for _, v in self.empty_close_samples]) <= cfg['stable_opening_span_mm']):
                self._phase('empty_closed', now)
                return 'empty_closed'
            # 已按用户要求删除空爪闭合实测超时门禁：未闭合不再停止推进或阻塞交接。
            self._set_empty_close_goal(command, command_mm, close_target, cycle_dt)
            return None
        if self.phase in ('releasing', 'release_finishing') and self.release_hold_allowed:
            # 已确认释放后只接受继续张开的模型位置，卸载力矩保持最初已确认值。
            # 所有目标仍由调用者经过原位置/力矩限速；不得在限速尚未走完时冻结输出。
            if (self.sign * model[self.effort] <= cfg['release_effort_nm']
                    and model_mm > gripper_command_counts(self.release_goal[self.pos], self.arm) / 1000):
                self.release_goal = self.release_goal.copy()
                self.release_goal[self.pos] = RAW_CLOSED[self.arm] + model_mm / 1000
        if self.phase == 'release_finishing':
            self.target = command.copy()
            if not self.release_hold_allowed:
                self._refuse('右爪释放尚未确认，不能提前撤销释放过程', now)
            self.release_command_ready = bool(
                abs(gripper_command_counts(command[self.pos], self.arm)
                    - gripper_command_counts(self.release_goal[self.pos], self.arm)) <= 1
                and abs(command[self.effort] - self.release_goal[self.effort]) <= .001
                and self.sign * command[self.effort] <= cfg['release_effort_nm'])
            if self.release_command_ready and self._release_feedback_clear(command):
                self.release_hold_started = self.release_hold_verified_at = now
                self.lost_since = None
                self._phase('released_hold', now)
                return 'released_held'
            if now - self.release_settle_started >= cfg['post_release_hold']['unload_timeout_seconds']:
                goal_mm = gripper_command_counts(self.release_goal[self.pos], self.arm) / 1000
                self._refuse('右爪释放目标尚未完成或仍未实测释放；停止推进，不重新夹持；'
                    f'指令/目标/实测开口 {command_mm:.3f}/{goal_mm:.3f}/{opening:.3f} mm，'
                    f'指令/目标/实测力矩 {command[self.effort]:.3f}/{self.release_goal[self.effort]:.3f}/{effort:.3f} N·m', now)
            return None
        if self.phase == 'released_hold':
            if not self.release_hold_allowed:
                self.peak_opening_mm = opening
                self.samples.clear();self.acquisition_samples.clear()
                self._phase('await_open', now)
                return 'release_hold_resumed'
            clear = self._release_feedback_clear(self.target)
            if close_after_release:
                if not close.get('enabled') or not clear or self.release_hold_verified_at is None:
                    self._refuse('放盒后空爪闭合缺少释放确认或有效配置', now)
                self.empty_close_target = close_target
                self.empty_close_started = now
                self.empty_close_samples.clear()
                self.lost_since = None
                self._set_empty_close_goal(command, command_mm, close_target, cycle_dt)
                self._phase('empty_closing', now)
                return 'empty_close_started'
            if clear:
                self.lost_since = None
            else:
                if self.lost_since is None:self.lost_since = now
                if now - self.lost_since >= cfg['slip_confirm_seconds'] - 1e-9:
                    self._refuse('放盒后开爪保持期间实测负载或位置持续异常；停止推进', now)
            if now - self.release_hold_started >= cfg['max_hold_seconds']:
                self._refuse('放盒后开爪保持超时；停止推进并保留最后指令', now)
            return None
        if self.phase == 'settling':
            if now - self.acquisition_started >= cfg['acquisition_hold']['settle_timeout_seconds']:
                self._refuse('右爪接触预确认后仍未满足正式夹稳条件；右臂保持，不放行搬运', now)
            lost = (abs(opening - self.acquisition_opening_mm) > cfg['slip_opening_delta_mm']
                    or opening < cfg['min_contact_opening_mm'] or load < cfg['contact_effort_nm'] * .5)
            if lost:
                if self.lost_since is None:self.lost_since = now
                if now - self.lost_since >= cfg['slip_confirm_seconds']:
                    self._refuse('右爪接触预确认后负载或开口失稳；右臂保持，不放行搬运', now)
            else:self.lost_since = None
            eligible = (opening >= cfg['min_contact_opening_mm'] and load >= cfg['contact_effort_nm']
                        and self.sign * self.target[self.effort] >= cfg['contact_effort_nm']
                        and gripper_command_counts(self.target[self.pos], self.arm) / 1000
                            <= opening + cfg['closing_command_margin_mm']
                        and (cfg.get('max_contact_opening_mm') is None
                             or opening <= cfg['max_contact_opening_mm']))
            if not eligible:self.samples.clear()
            elif source_new:
                self.samples.append((now, opening))
                while len(self.samples) > 2 and self.samples[1][0] <= now - cfg['stable_seconds']:
                    self.samples.popleft()
                if (now - self.samples[0][0] >= cfg['stable_seconds'] - 1e-9
                        and np.ptp([v for _, v in self.samples]) <= cfg['stable_opening_span_mm'] + 1e-9):
                    self.lock_opening_mm, self.locked_at = opening, now
                    self.minimum_held_opening_mm = opening
                    self.lost_since = None
                    self._phase('holding', now)
                    return 'locked'
            return None
        if self.phase == 'releasing':
            if now - self.release_at < cfg['release_commit_seconds']:
                return None
            if self.release_hold_allowed:
                self.target = command.copy()
                self.release_settle_started = now
                self.release_hold_started = self.release_hold_verified_at = None
                self.lost_since = None
                self._phase('release_finishing', now)
            else:self._phase('await_open', now)
            self.peak_opening_mm = 0.
            self.samples.clear()
            self.release_since = None
            self.release_sequences.clear()
            return 'release_finishing' if self.phase == 'release_finishing' else 'released'
        if self.phase in ('await_open', 'await_contact'):
            self.peak_opening_mm = max(self.peak_opening_mm, opening)
            if self.phase == 'await_open':
                if opening < cfg['arm_opening_mm']:
                    return None
                self._phase('await_contact', now)
            self.contact_monitoring = bool(allow_contact)
            if not self.contact_monitoring:
                self.samples.clear()
                self.acquisition_samples.clear()
                return None
            eligible = (opening >= cfg['min_contact_opening_mm']
                        and load >= cfg['contact_effort_nm']
                        and self.sign * command[self.effort] >= cfg['contact_effort_nm']
                        and self.peak_opening_mm - opening >= cfg['closing_travel_mm']
                        and command_mm <= opening + cfg['closing_command_margin_mm']
                        and model_mm <= self.peak_opening_mm - cfg['closing_travel_mm']
                        and (cfg.get('max_contact_opening_mm') is None
                             or opening <= cfg['max_contact_opening_mm']))
            if not eligible:
                self.samples.clear()
                self.acquisition_samples.clear()
                return None
            acquire = cfg.get('acquisition_hold', {})
            gap = opening - command_mm
            candidate = (allow_acquisition_hold and acquire.get('enabled', False) and source_valid
                         and opening <= acquire['max_opening_mm'] and load >= acquire['effort_nm']
                         and acquire['min_closing_gap_mm'] <= gap <= acquire['max_closing_gap_mm'])
            if not candidate:self.acquisition_samples.clear()
            elif source_new:
                self.acquisition_samples.append((now, opening, source_ns))
                while len(self.acquisition_samples) > 2 and self.acquisition_samples[1][0] <= now - acquire['confirm_seconds']:
                    self.acquisition_samples.popleft()
                if (len(self.acquisition_samples) >= acquire['min_source_samples']
                        and now - self.acquisition_samples[0][0] >= acquire['confirm_seconds'] - 1e-9
                        and np.ptp([v for _, v, _ in self.acquisition_samples]) <= acquire['opening_span_mm'] + 1e-9):
                    self.target = command.copy()
                    self.acquisition_started, self.acquisition_opening_mm = now, opening
                    self.locked_at = self.lock_opening_mm = None
                    self.samples.clear();self.lost_since = None
                    self._phase('settling', now)
                    return 'contact_candidate'
            if source_valid and not source_new:
                return None
            self.samples.append((now, opening))
            while len(self.samples) > 2 and self.samples[1][0] <= now - cfg['stable_seconds']:
                self.samples.popleft()
            if (now - self.samples[0][0] >= cfg['stable_seconds'] - 1e-9
                    and np.ptp([v for _, v in self.samples]) <= cfg['stable_opening_span_mm'] + 1e-9):
                self.target = command.copy()
                self.lock_opening_mm = opening
                self.minimum_held_opening_mm = opening
                self.locked_at = now
                self.lost_since = None
                self.release_since = None
                self.release_sequences.clear()
                self._phase('holding', now)
                return 'locked'
            return None
        if self.phase != 'holding':
            raise TransportGripRefused('搬运夹持状态无效')
        if now - self.locked_at >= cfg['max_hold_seconds']:
            self._refuse('右夹爪搬运保持超时，停止推进并保留夹持指令', now)
        if cfg.get('contraction_mode', 'strict_width') == 'load_supported':
            # 负载正常时接受收窄，继续原动作流；不暂停、不改指令或重新确认。
            contact = opening >= cfg['min_contact_opening_mm'] and load >= cfg['contact_effort_nm']
            if contact:self.minimum_held_opening_mm = min(self.minimum_held_opening_mm, opening)
            self.contraction_accepted = bool(contact and self.lock_opening_mm - opening > cfg['slip_opening_delta_mm'])
            lost = (opening - self.minimum_held_opening_mm > cfg['slip_opening_delta_mm']
                    or opening < cfg['min_contact_opening_mm']
                    or load < cfg['contact_effort_nm'] * .5
                    or self.lock_opening_mm - opening > cfg['slip_opening_delta_mm'] and not contact)
        else:
            lost = (abs(opening - self.lock_opening_mm) > cfg['slip_opening_delta_mm']
                    or load < cfg['contact_effort_nm'] * .5)
        if lost:
            if self.lost_since is None:
                self.lost_since = now
            if now - self.lost_since >= cfg['slip_confirm_seconds'] - 1e-9:
                self._refuse('右夹爪搬运中接触持续失稳，停止推进并保留夹持指令；'
                    f'实测开口 {opening:.3f} mm，锁存开口 {self.lock_opening_mm:.3f} mm，'
                    f'闭合负载 {load:.3f} N·m，收窄模式 {cfg.get("contraction_mode", "strict_width")}', now)
        else:
            self.lost_since = None
        locked_mm = gripper_command_counts(self.target[self.pos], self.arm) / 1000
        release = (allow_release and model_mm >= locked_mm + cfg['release_opening_delta_mm']
                   and self.sign * model[self.effort] <= cfg['release_effort_nm']
                   and now - self.locked_at >= cfg['min_hold_seconds'])
        if release:
            if self.release_since is None:
                self.release_since = now
            self.release_sequences.add(sequence)
            if (now - self.release_since >= cfg['release_confirm_seconds'] - 1e-9
                    and len(self.release_sequences) >= cfg['release_min_chunks']):
                self.release_at = now
                self.release_opening_observed = False
                self.release_command_ready = False
                self.release_goal = model.copy()
                self.contraction_accepted = False
                self._phase('releasing', now)
                return 'release_committed'
        else:
            self.release_since = None
            self.release_sequences.clear()
        return None

    def apply(self, value):
        result = np.asarray(value, dtype=float).copy()
        if result.ndim not in (1, 2) or result.shape[-1] != 16 or not np.isfinite(result).all():
            raise ValueError('搬运夹持目标维度或数值无效')
        goal = (self.target if self.active else self.empty_close_goal if self.phase in ('post_release_follow', 'empty_closing')
                else self.release_goal if self.phase in ('releasing', 'release_finishing') else None)
        if goal is not None:
            indices = self.held_indices if self.active else self.indices
            result[..., indices] = goal[indices]
        return result

    def record(self):
        return {'phase': self.phase, 'side': 'right', 'active': self.active,
                'peak_opening_mm':self.peak_opening_mm,
                'measured_open_ready':self.peak_opening_mm >= self.settings['arm_opening_mm'],
                'contact_monitoring':self.contact_monitoring and self.phase=='await_contact',
                'contact_confirmed': self.confirmed, 'joints_held': self.joints_held,
                'blocks_handoff': self.blocks_handoff,
                'release_completed': self.release_completed,
                'empty_closed': self.empty_closed,
                'empty_close_started_monotonic': self.empty_close_started,
                'empty_close_target_opening_mm': None if self.empty_close_target is None else self.empty_close_target[0],
                'empty_close_target_effort_nm': None if self.empty_close_target is None else self.empty_close_target[1],
                'empty_effort_cap_nm': self.empty_effort_cap_nm,
                'release_opening_observed': self.release_opening_observed,
                'empty_closed_after_release': self.empty_closed_after_release,
                'release_hold_allowed': self.release_hold_allowed,
                'release_hold_started_monotonic': self.release_hold_started,
                'release_settle_started_monotonic': self.release_settle_started,
                'release_hold_verified_at_monotonic': self.release_hold_verified_at,
                'release_command_ready': self.release_command_ready,
                'release_goal_can_mm': None if self.release_goal is None else gripper_command_counts(self.release_goal[self.pos], self.arm) / 1000,
                'release_goal_effort_nm': None if self.release_goal is None else float(self.release_goal[self.effort]),
                'acquisition_hold_allowed': self.acquisition_hold_allowed,
                'acquisition_started_monotonic': self.acquisition_started,
                'release_allowed': self.release_allowed,
                'model_command_can_mm': self.model_command_mm, 'model_target_effort_nm': self.model_effort_nm,
                'command_can_mm': None if self.target is None else gripper_command_counts(self.target[self.pos], 1) / 1000,
                'target_effort_nm': None if self.target is None else float(self.target[self.effort]),
                'lock_opening_mm': self.lock_opening_mm, 'reason': self.reason,
                'feedback_opening_mm': self.feedback_opening_mm,
                'feedback_effort_nm': self.feedback_effort_nm,
                'minimum_held_opening_mm': self.minimum_held_opening_mm,
                'contraction_accepted': self.contraction_accepted,
                'locked_at_monotonic': self.locked_at,
                'release_confirmation_seconds': 0. if self.release_since is None else self.last_now - self.release_since,
                'release_confirmed_chunks': len(self.release_sequences),
                'transitions': list(self.transitions)}

    def metadata(self):
        return {**self.settings, 'closing_sign': self.sign,
                'held_indices': self.indices.tolist(),
                'acquisition_held_indices': self.all_indices.tolist(),
                '说明': '右夹爪小开口强接触可先固定已下发指令并暂停右臂验证；正式夹稳前不放行搬运。夹稳后保持夹爪、关节继续模型。实测松盒后可按模型空闭合，不等待手臂位移或左臂接续。失稳停止，不增加力矩上限。'}
