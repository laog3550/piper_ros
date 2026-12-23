"""首次香蕉抓取的接触、夹持和抬升协调；纯数值模块，不连接硬件。"""
from collections import deque
import hashlib
import json
import math
from pathlib import Path

import numpy as np

from pi05_chunk_guard import RAW_CLOSED, gripper_command_counts
from pi05_flow_progress import validate_progress, feedback_time
from pi05_motion_handoff import load_return_wait_config
from pi05_pregrasp_motion import (PregraspMotionGuard,checked_evidence,validate_parameters,
                                  flange_transform,MODEL)

SCHEMA = 'piper_grasp_flow/2'


class GraspFlowRefused(ValueError):
    """显式抓取流程无法在本次标定和等待范围内继续。"""


def validate_settings(settings, calibration):
    if not isinstance(settings, dict):
        raise ValueError('抓取流程配置必须是JSON对象')
    legacy = (settings.get('schema_version') == 'piper_grasp_flow/1'
              and not any(k in settings for k in ('progress_control','arm_sequence','closing_intent_min_chunks')))
    if (settings.get('schema_version') != SCHEMA and not legacy) or settings.get('task_phase') != 'banana_first_pick_and_place':
        raise ValueError('抓取流程版本或任务阶段不正确')
    if settings.get('reviewed') is not True:
        raise ValueError('抓取流程配置尚未核验，模板不能用于真机执行')
    if type(settings.get('hold_inactive_arm_until_released', False)) is not bool:
        raise ValueError('空闲臂阶段保持开关必须为布尔值')
    if settings.get('release_mode','air_drop_into_box')!='air_drop_into_box':
        raise ValueError('本任务释放方式须与示教一致：盒口上方空中开爪下落')
    gate=settings.get('release_gate','joint_region')
    if gate not in ('model_intent','joint_region'):raise ValueError('释放门槛类型无效')
    acquisition=settings.get('acquire_gate','opening_window')
    if acquisition not in ('opening_window','closing_intent'):raise ValueError('抓取接管门槛类型无效')
    motion=settings.get('acquire_motion_mode','hold')
    if motion not in ('hold','parallel_guarded') or (motion=='parallel_guarded' and acquisition!='closing_intent'):
        raise ValueError('并行接近模式只能用于闭合意图接管')
    if motion=='parallel_guarded':validate_parameters(settings.get('parallel_motion'))
    retain_latched=settings.get('retain_latched_effort_on_model_overshoot',False)
    if type(retain_latched) is not bool or (retain_latched and acquisition!='closing_intent'):
        raise ValueError('保留已核验夹持目标的策略只能由闭合意图模式显式启用')
    commit=settings.get('release_commit_seconds',0.)
    if (type(commit) not in (int,float) or not math.isfinite(commit)
            or not (commit==0 or .1<=commit<=.5) or (commit>0 and gate!='model_intent')):
        raise ValueError('夹爪释放执行窗口须为0或0.1～0.5秒，且只能用于模型意图释放')
    side = settings.get('side')
    if side not in ('left', 'right') or side not in calibration['sides']:
        raise ValueError('抓取侧缺少实测接触配置')
    if settings.get('support_hold') is not None:
        from pi05_support_hold import validate_settings as validate_support_hold
        support = validate_support_hold(settings['support_hold'])
        if support['enabled'] and support['side'] == side:
            raise ValueError('支撑臂保持侧不能与抓取侧相同')
        if (support['enabled'] and support.get('model_target')
                and not settings.get('transport_grip', {}).get('enabled')):
            raise ValueError('模型到位保持需要独立的搬运夹持')
    if settings.get('transport_grip') is not None:
        from pi05_transport_grip import validate_settings as validate_transport_grip
        transport = validate_transport_grip(settings['transport_grip'])
        if transport['enabled'] and transport['side'] == side:
            raise ValueError('搬运夹持侧不能与首次香蕉抓取侧相同')
    from pi05_arm_sequence import load_settings as load_sequence
    sequence = load_sequence(settings)
    if sequence is not None and sequence['settings']['enabled']:
        if (side != 'left' or not settings.get('transport_grip', {}).get('enabled')
                or settings.get('support_hold', {}).get('enabled')
                or settings.get('post_release_return_hold') is not None):
            raise ValueError('示教阶段交接需要左侧首次抓取及右侧夹持，不能叠加旧支撑或回撤保持')
    if 'progress_control' in settings:
        validate_progress(settings['progress_control'])
        if (not sequence or not sequence['settings']['enabled'] or motion != 'parallel_guarded'
                or gate != 'model_intent' or commit <= 0
                or 'closing_intent_min_chunks' not in settings
                or sequence['settings'].get('place_handoff_settle',{}).get('entry_mode')!='released_model'):
            raise ValueError('实测进展检查需要并行双臂、两个新动作块及模型释放交接')
    if 'closing_intent_min_chunks' in settings and (
            acquisition!='closing_intent' or type(settings['closing_intent_min_chunks']) is not int
            or settings['closing_intent_min_chunks']!=2):
        raise ValueError('左爪闭合意图必须由两个不同动作块确认')
    load_return_wait_config(settings)
    v = calibration['sides'][side]
    limits = {'stable_seconds': (v['contact_settle_seconds'], 5.),
              'stable_opening_span_mm': (.001, .5), 'acquire_timeout_seconds': (.5, 30.),
              'resume_timeout_seconds': (.2, 5.),
              'release_confirm_seconds': (.1, 2.)}
    if acquisition=='closing_intent':
        limits.update(closing_intent_travel_mm=(.5,20.),closing_intent_confirm_seconds=(.05,1.))
        if 'progress_control' in settings:
            limits.update(stable_seconds=(max(.5,v['contact_settle_seconds']),5.),
                          stable_opening_span_mm=(.001,.2),closing_intent_travel_mm=(2.,3.))
    else:limits.update(approach_mm=(0.,5.),open_margin_mm=(.1,20.))
    if gate=='joint_region':limits['release_opening_delta_mm']=(.5,20.)
    for key, (lo, hi) in limits.items():
        x = settings.get(key)
        if type(x) not in (int, float) or not math.isfinite(x) or not lo <= x <= hi:
            raise ValueError('抓取流程参数无效：' + key)
    if settings['acquire_timeout_seconds'] <= settings['stable_seconds']:
        raise ValueError('接触等待期限必须长于稳定确认时间')
    speed_override = settings.get('acquire_speed_mm_s')
    if speed_override is not None and (type(speed_override) not in (int, float)
            or not math.isfinite(speed_override) or not v['speed_mm_s'] <= speed_override <= 3.):
        raise ValueError('抓取流程预紧速度须为标定速度至3.0 mm/s的有限数值')
    if gate=='model_intent':return side,v
    zone = settings.get('release_joint_bounds_rad', {})
    if not isinstance(zone, dict):
        raise ValueError('释放区域必须提供六关节上下界')
    lo, hi = np.asarray(zone.get('lower'), dtype=float), np.asarray(zone.get('upper'), dtype=float)
    if (lo.shape != (6,) or hi.shape != (6,) or not np.isfinite(lo).all() or not np.isfinite(hi).all()
            or np.any(lo >= hi) or np.any(hi - lo > np.deg2rad(60.))):
        raise ValueError('释放必须绑定已核验的六关节放置区域，每轴宽度不超过60°')
    return side, v


def add_grasp_flow_arguments(parser):
    parser.add_argument('--grasp-flow-profile', type=Path, help='显式启用香蕉抓取及可选搬运夹持；需要实测闭合控制及释放核验配置')
    parser.add_argument('--grasp-flow-profile-sha256', help='父子进程绑定同一抓取流程配置')


def grasp_flow_from_args(parser, args, control, execution_mode='bimanual'):
    path = args.grasp_flow_profile
    if path is None:
        if args.grasp_flow_profile_sha256:
            parser.error('抓取流程摘要缺少配置文件')
        return None
    try:
        if not control.measured or control.contact is None:
            raise ValueError('抓取流程需要16维反馈控制和经实测绑定的接触配置')
        path = path.resolve()
        content = path.read_bytes()
        sha = hashlib.sha256(content).hexdigest()
        if args.grasp_flow_profile_sha256 and args.grasp_flow_profile_sha256 != sha:
            raise ValueError('推理与控制器的抓取流程配置摘要不一致')
        settings = json.loads(content)
        side, _ = validate_settings(settings, control.contact.profile)
        if settings.get('acquire_motion_mode')=='parallel_guarded':
            checked_evidence(settings['parallel_motion'].get('kinematics_evidence'),side)
        if settings.get('contact_profile_sha256') != control.contact_sha:
            raise ValueError('抓取流程绑定的接触标定摘要不一致')
        from pi05_grasp_setup import validate_flow_evidence
        validate_flow_evidence(settings, control.contact_sha)
        if execution_mode == 'left_hold_right' and side != 'left':
            raise ValueError('右臂保持模式只允许左侧抓取流程')
        if settings.get('hold_inactive_arm_until_released') and execution_mode != 'bimanual':
            raise ValueError('释放后恢复双臂的阶段保持不能与整次固定右臂模式同时使用')
        if settings.get('transport_grip', {}).get('enabled') and execution_mode != 'bimanual':
            raise ValueError('右夹爪搬运保持需要双臂模型执行模式')
        return GraspFlow(settings, control.contact.profile, path=path, sha=sha)
    except (ValueError, OSError, KeyError, TypeError) as exc:
        parser.error(str(exc))


class GraspFlow:
    """只管理已声明的首次抓取；释放后不干预后续翻盖、扣盖动作。"""
    def __init__(self, settings, calibration, *, path=None, sha=None):
        self.side, self.v = validate_settings(settings, calibration)
        self.settings = dict(settings)
        self.return_wait_config = load_return_wait_config(settings)
        from pi05_arm_sequence import load_settings as load_sequence
        self.sequence_config = load_sequence(settings)
        self.closing_intent=settings.get('acquire_gate','opening_window')=='closing_intent'
        self.parallel=settings.get('acquire_motion_mode','hold')=='parallel_guarded'
        self.motion_guard=PregraspMotionGuard(settings['parallel_motion'],self.side) if self.parallel else None
        self.kinematics_verified=False
        self.preclose_started=None
        self.preclose_braking=False
        self.preclose_samples=deque()
        self.preclose_model_effort=None
        self.retain_latched_effort=settings.get('retain_latched_effort_on_model_overshoot',False)
        self.arm = ('left', 'right').index(self.side)
        self.pos, self.effort = self.arm*7+6, 14+self.arm
        self.path, self.sha = path, sha
        self.phase = 'await_closing' if self.closing_intent else 'await_open'
        self.model_peak_mm=None
        self.closing_since=None
        self.closing_sequences=set()
        self.closing_min_chunks=settings.get('closing_intent_min_chunks', 1)
        self.closing_start_command_mm=None
        self.closing_takeover_ready=None
        self.latched_model_effort_nm=None
        self.hold_pose = None
        self.target_nm = None
        self.goal_mm = None
        self.preload_goal_mm = None
        curve=calibration.get('response_curves',{}).get(self.side)
        self.curve=None
        if curve is not None:
            forces=np.array([self.v['closing_sign']*row['effort_nm'] for row in curve],dtype=float)
            commands=np.array([row['command_mm'] for row in curve],dtype=float)
            if (len(forces)<2 or not np.isfinite(forces).all() or not np.isfinite(commands).all()
                    or np.any(np.diff(forces)<=0) or np.any(np.diff(commands)>=0)
                    or np.any(commands<self.v['min_command_mm']) or np.any(commands>self.v['max_command_mm'])):
                raise ValueError('实测预紧曲线无效')
            self.curve=(forces,commands)
        self.contact_anchor_mm = None
        self.started = None
        self.resume_after_ns = None
        self.resume_started = None
        self.samples = deque()
        self.release_since = None
        self.outside_release_since = None
        self.release_started = None
        self.progress = settings.get('progress_control')
        self.release_anchor_mm = self.unloaded_since_ns = None
        self.release_verified = False
        self.ever_stable = False
        self.trim_active = False
        self.release_position_m = None
        self.release_effort_nm = None
        self.bounds = None
        self.speed = None
        self.last_now = None
        self.transitions = []

    @property
    def blocks_motion(self):
        return not self.parallel and self.phase in ('acquiring', 'await_fresh')

    def verify_motion_kinematics(self,joints,end_pose):
        if not self.parallel:return None
        self.kinematics_verified=False
        pose=np.asarray(end_pose,dtype=float)
        if pose.shape!=(6,) or not np.isfinite(pose).all():raise GraspFlowRefused('并行夹持缺少新鲜末端反馈')
        error=float(np.max(abs(flange_transform(joints)[:3,3]-pose[:3])))
        if error>1.:raise GraspFlowRefused('并行夹持正解与驱动末端反馈不符')
        self.kinematics_verified=True
        return {'model':MODEL,'max_xyz_error_mm':error,'robot_commands':0}

    def guard_command(self,proposed,previous,dt,*,joint_lower,joint_upper):
        if not self.parallel:return proposed,{}
        if not self.kinematics_verified:raise GraspFlowRefused('并行夹持尚未完成在线正解核对')
        command=self.motion_guard.apply(proposed,previous,dt,
            guarding=self.phase in ('preclosing','acquiring','await_fresh'),
            joint_lower=joint_lower,joint_upper=joint_upper)
        return command,self.motion_guard.record

    def configure(self, *, initial_can_positions, excursion_mm, speed_limit_mm_s):
        if np.asarray(initial_can_positions).shape != (2,) or not np.isfinite(initial_can_positions).all():
            raise ValueError('抓取流程起始开口无效')
        start = initial_can_positions[self.arm]*1000
        if not all(math.isfinite(x) and x > 0 for x in (excursion_mm, speed_limit_mm_s)):
            raise ValueError('抓取流程缺少执行位移及速度范围')
        self.bounds = (max(0., start-excursion_mm), min(100., start+excursion_mm))
        acquire_speed = self.settings.get('acquire_speed_mm_s', self.v['speed_mm_s'])
        self.speed = min(acquire_speed, speed_limit_mm_s)
        upper=self.bounds[1] if self.closing_intent else min(self.bounds[1],self.v['max_command_mm'])
        if max(self.bounds[0], self.v['min_command_mm']) >= upper:
            raise ValueError('执行器位移范围与接触标定没有有效交集')

    def metadata(self):
        return {'schema_version': self.settings['schema_version'], 'profile': None if self.path is None else str(self.path),
                'sha256': self.sha, 'side': self.side, 'task_phase': self.settings['task_phase'],
                'contact_profile_sha256': self.settings.get('contact_profile_sha256'),
                'acquire_gate':self.settings.get('acquire_gate','opening_window'),
                'acquire_motion_mode':self.settings.get('acquire_motion_mode','hold'),
                'hold_inactive_arm_until_released':self.settings.get('hold_inactive_arm_until_released',False),
                'post_release_return_hold':None if self.return_wait_config is None else {
                    'side':self.side,'region_sha256':self.return_wait_config['region_sha256']},
                'support_hold':None if self.settings.get('support_hold') is None else dict(self.settings['support_hold']),
                'transport_grip':None if self.settings.get('transport_grip') is None else dict(self.settings['transport_grip']),
                'arm_sequence':self.settings.get('arm_sequence'),
                'precontact_speed_source':'model_with_bounded_creep_and_global_limits' if self.parallel else None,
                'contact_speed_mm_s':self.v['speed_mm_s'],
                'progress_control':self.progress,
                'acquire_speed_mm_s':self.settings.get('acquire_speed_mm_s', self.v['speed_mm_s']),
                'absolute_opening_gate_applied':not self.closing_intent,
                'closing_intent_requires_feasible_command':self.closing_intent,
                'closing_intent_min_chunks':self.closing_min_chunks,
                'closing_intent_travel_mm':self.settings.get('closing_intent_travel_mm'),
                'closing_intent_confirm_seconds':self.settings.get('closing_intent_confirm_seconds'),
                'retain_latched_effort_on_model_overshoot':self.retain_latched_effort,
                'release_confirm_seconds':self.settings['release_confirm_seconds'],
                'release_commit_seconds':self.settings.get('release_commit_seconds',0.),
                'effective_effort_limit_nm':self.v['baseline_effort_nm']+self.v['closing_sign']*self.v['max_effort_delta_nm'],
                '说明': '夹持阶段显式保持目标并记录原模型值；稳定条件是反馈代理，不代表视觉抓取成功。'}

    def controller_args(self):
        return [] if self.path is None else ['--grasp-flow-profile', str(self.path), '--grasp-flow-profile-sha256', self.sha]

    def _phase(self, phase, now):
        if phase != self.phase:
            self.transitions.append({'from': self.phase, 'to': phase, 'monotonic_s': now})
            self.phase = phase

    def packet_is_usable(self, request, now):
        """暂停期间确认收到但不播放；恢复只接受全部传感器均在稳定确认之后采集的块。"""
        if self.phase == 'acquiring' and not self.parallel:
            return False
        if self.phase == 'await_fresh':
            oldest = request.get('oldest_source_monotonic_ns')
            if type(oldest) is not int or oldest <= self.resume_after_ns:
                return False
            self._phase('holding', now)
        return True

    def _start(self, previous, previous_can_mm, desired, now):
        self.hold_pose = previous.copy()
        self.target_nm = float(desired[self.effort])
        if self.closing_intent:
            requested=self.v['closing_sign']*(self.target_nm-self.v['baseline_effort_nm'])
            self.target_nm=self.v['baseline_effort_nm']+self.v['closing_sign']*min(requested,self.v['max_effort_delta_nm'])
        self.preload_goal_mm = None
        if self.curve is not None:
            forces,commands=self.curve;load=self.v['closing_sign']*self.target_nm
            if forces[0]-1e-12<=load<=forces[-1]+1e-12:
                self.preload_goal_mm=float(np.interp(np.clip(load,forces[0],forces[-1]),forces,commands))
        elif self.closing_intent:
            self.preload_goal_mm=self.v['min_command_mm']
        self.goal_mm = previous_can_mm
        self.contact_anchor_mm = None
        self.started = self.preclose_started if self.parallel and self.phase=='preclosing' else now
        if self.phase!='preclosing':self.preclose_started=None
        self.samples.clear()
        self.resume_after_ns = None
        self.release_since = None
        self.outside_release_since = None
        self._phase('acquiring', now)

    def step(self, desired, actual, previous, feedback, *, previous_can_mm, now, dt, model_intent=None, sequence=None):
        desired, actual, previous = (np.asarray(x, dtype=float) for x in (desired, actual, previous))
        if (desired.shape != (16,) or actual.shape != (16,) or previous.shape != (16,)
                or not all(np.isfinite(x).all() for x in (desired, actual, previous))
                or not math.isfinite(now) or not math.isfinite(dt) or not 0 < dt <= .04):
            raise GraspFlowRefused('抓取流程需要有限的16维状态和有效控制周期')
        if self.bounds is None:
            raise GraspFlowRefused('抓取流程尚未绑定执行限幅')
        if self.last_now is not None and not 0 < now-self.last_now <= .1:
            raise GraspFlowRefused('抓取流程反馈采样周期中断')
        self.last_now = now
        self.trim_active = False
        fb = feedback[self.arm]
        if fb['status'] is None or fb['status'] & 0x3f or not fb['status'] & 0x40:
            raise GraspFlowRefused('抓取反馈失能或故障')
        opening, torque = fb['position_m']*1000, fb['effort_nm']
        if not all(math.isfinite(x) for x in (opening, torque, previous_can_mm)):
            raise GraspFlowRefused('抓取反馈不是有限值')
        model = desired if model_intent is None else np.asarray(model_intent, dtype=float)
        if model.shape != (16,) or not np.isfinite(model).all():
            raise GraspFlowRefused('原模型抓取意图不是有限的16维动作')
        if np.any(model[14:] < -32.768-1e-5) or np.any(model[14:] > 32.767+1e-5):
            raise GraspFlowRefused('模型力矩目标超出有符号协议范围')
        goal = gripper_command_counts(model[self.pos], self.arm)/1000
        v, cfg = self.v, self.settings
        wanted = v['closing_sign']*(model[self.effort]-v['baseline_effort_nm'])
        measured = v['closing_sign']*(torque-v['baseline_effort_nm'])
        lo, hi = v['min_command_mm'], v['max_command_mm']
        if self.phase=='await_closing':
            self.closing_start_command_mm=previous_can_mm
            self.closing_takeover_ready=previous_can_mm>=lo-.001
            # 起始全闭处的小幅预测波动不能累积为抓取意图；此时接管会要求向外跳到标定终点。
            # 只检查上一条已下发指令的可接管性，不要求实测开口进入接触窗口。
            if self.closing_takeover_ready:
                self.model_peak_mm=goal if self.model_peak_mm is None else max(self.model_peak_mm,goal)
            else:
                self.model_peak_mm=None
                self.closing_since=None
            required=(v['contact_delta_nm'] if self.parallel else
                      max(v['contact_delta_nm'],v['max_effort_delta_nm']-v['deadband_nm']))
            intent=(self.closing_takeover_ready
                    and self.model_peak_mm-goal>=cfg['closing_intent_travel_mm'] and wanted>=required)
            if intent:
                if self.closing_min_chunks>1 and (type(sequence) is not int or sequence<0
                        or (self.closing_sequences and sequence<max(self.closing_sequences))):
                    raise GraspFlowRefused('左爪闭合确认缺少有效递增动作块序号')
                if self.closing_since is None:
                    self.closing_since=now
                    self.closing_sequences.clear()
                self.closing_sequences.add(sequence)
                if (now-self.closing_since>=cfg['closing_intent_confirm_seconds']-1e-9
                        and len(self.closing_sequences)>=self.closing_min_chunks):
                    if wanted>v['max_effort_delta_nm']+v['deadband_nm']+1e-9:
                        raise GraspFlowRefused('模型闭合负载明显超出实测上限，拒绝接管')
                    if self.parallel:
                        self.preclose_started=now;self.preclose_braking=False;self.preclose_samples.clear()
                        self.preclose_model_effort=None
                        self.release_since=None
                        self._phase('preclosing',now)
                    else:
                        self.latched_model_effort_nm=float(model[self.effort])
                        self._start(previous,previous_can_mm,model,now)
            else:
                self.closing_since=None;self.closing_sequences.clear()
        if self.phase=='preclosing':
            if previous_can_mm<lo-.001:
                raise GraspFlowRefused('并行闭合起点已超过核验的最大闭合量；'
                                      f'上一条指令 {previous_can_mm:.3f} mm，闭合终点 {lo:.3f} mm')
            if measured>v['max_effort_delta_nm']+v['deadband_nm']:
                raise GraspFlowRefused('实际闭合负载超过已测范围')
            if (wanted>v['max_effort_delta_nm']+v['deadband_nm']+1e-9
                    and not (self.preclose_model_effort is not None and self.retain_latched_effort)):
                raise GraspFlowRefused('模型闭合负载明显超出实测上限，拒绝接管')
            parameters=cfg['parallel_motion']
            opening_request=goal>previous_can_mm+cfg['stable_opening_span_mm'] and wanted<v['contact_delta_nm']
            if opening_request:
                if self.release_since is None:self.release_since=now
                if now-self.release_since>=cfg['release_confirm_seconds']:
                    self.preclose_started=None;self.preclose_samples.clear();self.closing_since=None;self.closing_sequences.clear()
                    self.preclose_model_effort=None;self.latched_model_effort_nm=None
                    self.release_since=None;self.preclose_braking=False
                    self._phase('await_closing',now)
                    return desired.copy(),self.record(model,desired,measured,opening)
            else:self.release_since=None
            if measured>=v['contact_delta_nm']:
                self.preclose_samples.append((now,opening))
                while len(self.preclose_samples)>1 and self.preclose_samples[1][0]<=now-parameters['contact_confirm_seconds']:
                    self.preclose_samples.popleft()
            else:self.preclose_samples.clear()
            contact=(len(self.preclose_samples)>=2
                and now-self.preclose_samples[0][0]>=parameters['contact_confirm_seconds']-1e-9
                and max(x[1] for x in self.preclose_samples)-min(x[1] for x in self.preclose_samples)
                    <=parameters['contact_opening_span_mm'])
            required=max(v['contact_delta_nm'],v['max_effort_delta_nm']-v['deadband_nm'])
            if contact:self.preclose_braking=True
            if self.preclose_model_effort is None and wanted>=required:
                # 闭合方向已经持续确认；首次完整且在标定范围内的负载目标提前锁存。
                self.preclose_model_effort=float(model[self.effort])
                self.latched_model_effort_nm=self.preclose_model_effort
            if contact and self.preclose_model_effort is not None:
                latched=model.copy();latched[self.effort]=self.preclose_model_effort
                self._start(previous,previous_can_mm,latched,now)
            else:
                if now-self.preclose_started>=cfg['acquire_timeout_seconds']:
                    raise GraspFlowRefused('并行闭合未在期限内建立经确认的接触，不自动松开')
                applied=desired.copy()
                # 新观测的实测开口可能大于已有预紧指令；确认闭合意图后不据此反复张开。
                position=min(previous_can_mm,gripper_command_counts(applied[self.pos],self.arm)/1000)
                if wanted>=required or self.preclose_model_effort is not None:
                    # 模型实测开口标签可能缺少预紧静差；空载时仍以标定速度补足这部分行程。
                    position=min(position,previous_can_mm-self.speed*dt)
                lower=max(lo,self.bounds[0]);upper=self.bounds[1]
                if self.preclose_braking:
                    lower=max(lower,previous_can_mm-self.speed*dt)
                    upper=min(upper,previous_can_mm+self.speed*dt)
                if lower>upper+1e-9:raise GraspFlowRefused('并行闭合位置超出已核验的闭合终点')
                counts_lo,counts_hi=math.ceil(lower*1000-1e-6),math.floor(upper*1000+1e-6)
                if counts_lo>counts_hi:raise GraspFlowRefused('并行闭合范围小于CAN分辨率')
                counts=max(counts_lo,min(counts_hi,round(position*1000)))
                applied[self.pos]=counts*1e-6+RAW_CLOSED[self.arm]
                target_wanted=v['closing_sign']*(applied[self.effort]-v['baseline_effort_nm'])
                if self.preclose_model_effort is not None:
                    applied[self.effort]=self.preclose_model_effort
                    target_wanted=v['closing_sign']*(applied[self.effort]-v['baseline_effort_nm'])
                if target_wanted>v['max_effort_delta_nm']:
                    applied[self.effort]=v['baseline_effort_nm']+v['closing_sign']*v['max_effort_delta_nm']
                return applied,self.record(model,applied,measured,opening)
        if self.phase == 'await_open':
            if opening >= hi+cfg['open_margin_mm'] and goal >= hi+cfg['open_margin_mm']:
                self._phase('approach', now)
        if self.phase == 'approach':
            if goal <= hi and wanted >= v['contact_delta_nm'] and opening <= hi+cfg['approach_mm']:
                self._start(previous, previous_can_mm, model, now)
        if self.phase in ('acquiring', 'await_fresh', 'holding'):
            # 接管后保留已核验的夹持目标；原模型仍用于判定后续开爪意图。
            gate=cfg.get('release_gate','joint_region')
            if gate=='model_intent':
                in_zone=True
                release_delta=cfg['stable_opening_span_mm']
            else:
                zone=cfg['release_joint_bounds_rad'];joints=actual[self.arm*7:self.arm*7+6]
                in_zone=np.all(joints>=zone['lower']) and np.all(joints<=zone['upper'])
                release_delta=cfg['release_opening_delta_mm']
            opening_intent=(goal>self.goal_mm+release_delta if gate=='model_intent' else goal>=self.goal_mm+release_delta)
            release_intent = (self.phase == 'holding'
                              and opening_intent
                              and wanted < v['contact_delta_nm'])
            if release_intent and not in_zone:
                if self.outside_release_since is None:
                    self.outside_release_since = now
                if now-self.outside_release_since >= cfg['release_confirm_seconds']:
                    raise GraspFlowRefused('释放意图持续存在但未进入放置区域，停止推进并保持夹持')
            else:
                self.outside_release_since = None
            releasing = release_intent and in_zone
            if releasing:
                if self.release_since is None:
                    self.release_since = now
                if now-self.release_since >= cfg['release_confirm_seconds']:
                    self.release_started=now
                    self.release_anchor_mm=opening
                    self.release_position_m=float(model[self.pos])
                    self.release_effort_nm=float(model[self.effort])
                    self._phase('releasing' if cfg.get('release_commit_seconds',0.)>0 else 'released',now)
            else:
                self.release_since = None
        if self.phase=='releasing':
            if measured>v['max_effort_delta_nm']+v['deadband_nm']:
                raise GraspFlowRefused('实际闭合负载超过已测范围')
            if self.progress:
                stamp = feedback_time(fb, now)
                # 与原提交窗口并行；不把模型开口、计时结束或重复反馈当成卸载。
                if (opening >= self.release_anchor_mm + 3. and measured < v['contact_delta_nm']
                        and stamp > round(self.release_started*1e9)):
                    if self.unloaded_since_ns is None:
                        self.unloaded_since_ns = stamp
                    self.release_verified = stamp - self.unloaded_since_ns >= 100_000_000
                else:
                    self.unloaded_since_ns = None
                    self.release_verified = False
                if now-self.release_started >= self.progress['unload_timeout_seconds'] and not self.release_verified:
                    raise GraspFlowRefused(f'左爪未实测释放，停止回撤，开口 {opening:.2f} mm，力矩 {torque:.3f} N·m')
            if (now-self.release_started>=cfg['release_commit_seconds']-1e-9
                    and (not self.progress or self.release_verified)):
                self._phase('released',now)
            else:
                # 只保持已确认的夹爪开爪/卸载目标；关节仍使用本周期的模型过渡目标。
                # 调用者继续逐周期检查观测，并对输出施加原执行限幅和驱动力矩限制。
                applied=desired.copy()
                if self.progress:
                    if goal > gripper_command_counts(self.release_position_m,self.arm)/1000 and wanted<v['contact_delta_nm']:
                        self.release_position_m=float(model[self.pos])
                    if now-self.release_started>=cfg['release_commit_seconds']:
                        applied[:6]=previous[:6]
                applied[self.pos]=self.release_position_m
                applied[self.effort]=self.release_effort_nm
                return applied,self.record(model,applied,measured,opening)
        if self.phase not in ('acquiring', 'await_fresh', 'holding'):
            return desired.copy(), self.record(model, desired, measured, opening)
        target = v['closing_sign']*(self.target_nm-v['baseline_effort_nm'])
        target_tolerance=v['deadband_nm'] if self.closing_intent else 0.
        # 后续原始预测不会写入锁存目标；保留策略下仍检查有效目标与真实负载。
        if (not self.retain_latched_effort and wanted>=v['contact_delta_nm']
                and wanted>v['max_effort_delta_nm']+target_tolerance+1e-9):
            raise GraspFlowRefused('模型闭合负载目标超出实测标定范围，拒绝抬升')
        if not v['contact_delta_nm'] <= target <= v['max_effort_delta_nm']+1e-9:
            raise GraspFlowRefused('保持负载目标超出实测标定范围')
        if not self.closing_intent and (opening < lo-.001 or opening > hi+cfg['approach_mm']+.001):
            raise GraspFlowRefused('实际触物开口不在本次接触或接近范围，须重新标定')
        if not self.closing_intent and measured >= v['contact_delta_nm'] and opening > hi+.001:
            raise GraspFlowRefused('在标定窗口之外检测到接触，拒绝继续闭合或抬升')
        if measured > v['max_effort_delta_nm']+v['deadband_nm']:
            raise GraspFlowRefused('实际闭合负载超过已测范围')
        if previous_can_mm < lo-.001:
            raise GraspFlowRefused('上一条指令已超过核验的最大闭合量，拒绝跳变恢复')
        error = target-measured
        inside=self.closing_intent or lo-.001<=opening<=hi+.001
        if inside and self.contact_anchor_mm is None:
            self.contact_anchor_mm = opening
        at_endpoint = previous_can_mm <= max(lo, self.bounds[0]) + .001
        endpoint_load = measured >= max(v['contact_delta_nm'], .5 * v['max_effort_delta_nm'])
        if (at_endpoint and endpoint_load and self.phase == 'acquiring'
                and abs(error) > v['deadband_nm']):
            # 已到标定闭合终点，无法再靠位置提高负载；按当前可维持的闭合负载调整锁存目标，
            # 避免香蕉截面位置变化时一直等待不可达目标直到超时。
            self.target_nm = v['baseline_effort_nm'] + v['closing_sign'] * min(
                measured, v['max_effort_delta_nm'])
            target = v['closing_sign'] * (self.target_nm - v['baseline_effort_nm'])
            error = target - measured
        tolerance = v['deadband_nm'] * (2. if self.phase in ('holding', 'await_fresh') else 1.)
        contact_ok = abs(error) <= tolerance or (at_endpoint and endpoint_load)
        valid_contact = inside and measured >= v['contact_delta_nm'] and contact_ok
        if valid_contact:
            self.samples.append((now, opening))
            while len(self.samples)>1 and self.samples[1][0] <= now-cfg['stable_seconds']:
                self.samples.popleft()
        else:
            self.samples.clear()
            if self.phase in ('holding', 'await_fresh'):
                self._start(previous, previous_can_mm, np.where(np.arange(16)==self.effort, self.target_nm, model), now)
        stable = (len(self.samples)>=2 and now-self.samples[0][0] >= cfg['stable_seconds']-1e-9
                  and max(x[1] for x in self.samples)-min(x[1] for x in self.samples) <= cfg['stable_opening_span_mm'])
        if self.phase in ('holding', 'await_fresh') and self.samples and max(x[1] for x in self.samples)-min(x[1] for x in self.samples) > cfg['stable_opening_span_mm']:
            self._start(previous, previous_can_mm, np.where(np.arange(16)==self.effort, self.target_nm, model), now)
        if self.phase == 'acquiring' and stable:
            self.ever_stable = True
            self.resume_after_ns = round(now*1e9)
            self.resume_started = now
            self._phase('await_fresh', now)
        if self.phase == 'acquiring' and now-self.started >= cfg['acquire_timeout_seconds']:
            endpoint='已到闭合终点；' if previous_can_mm<=max(lo,self.bounds[0])+.001 else ''
            raise GraspFlowRefused(
                '限定时间内未建立稳定夹持，停止推进且不自动松开；'+endpoint+
                f'位置指令 {previous_can_mm:.3f} mm，实测开口 {opening:.3f} mm，'
                f'实测/目标力矩 {torque:.3f}/{self.target_nm:.3f} N·m')
        if self.phase == 'await_fresh' and now-self.resume_started >= cfg['resume_timeout_seconds']:
            raise GraspFlowRefused('稳定后等待新观测和推理超时，不播放暂停前动作')
        # 独立的有界位置环：执行层已禁用本侧旧辅助位置环，避免两个位置积分器叠加。
        control_deadband=v['deadband_nm']*(.5 if self.curve is not None or self.closing_intent else 1.)
        rate = (self.speed if not self.closing_intent and self.goal_mm>hi
                else min(self.speed,max(-self.speed,v['gain_mm_s_per_nm']*error)))
        if self.preload_goal_mm is not None and error>control_deadband:
            # 实测静态逆映射提供缺失的预紧位置，仍逐周期受负载和全部位置/速度限幅约束。
            rate=max(rate,min(self.speed,max(0.,(self.goal_mm-self.preload_goal_mm)/dt)))
        # 只加速初次预紧曲线后的微调；不得在持物、失载、超载或接触未证实时追加。
        if (self.progress and not self.ever_stable and self.phase == 'acquiring'
                and self.preload_goal_mm is not None
                and self.goal_mm <= self.preload_goal_mm + .001
                and 0.001 < self.goal_mm - max(lo, self.bounds[0]) <= .2
                and endpoint_load and error > v['deadband_nm']):
            trim = min(self.speed, v['speed_mm_s'], self.progress['trim_speed_mm_s'])
            self.trim_active = rate < trim
            rate = max(rate, trim)
        if abs(error) <= control_deadband and (self.closing_intent or self.goal_mm<=hi):
            rate = 0.
        self.goal_mm -= rate*dt
        lower = max(lo, self.bounds[0], previous_can_mm-self.speed*dt)
        if not self.closing_intent and self.contact_anchor_mm is not None:
            lower = max(lower, opening-v['max_correction_mm'])
            if self.curve is None:
                lower=max(lower,self.contact_anchor_mm-v['max_correction_mm'])
        upper = min(100., self.bounds[1], previous_can_mm+self.speed*dt)
        if not self.closing_intent and previous_can_mm <= hi+.001:
            upper = min(upper, hi)
        if lower > upper+1e-9:
            raise GraspFlowRefused('接触窗口与本次速度、位移范围无有效交集')
        self.goal_mm = max(lower, min(upper, self.goal_mm))
        counts_lo, counts_hi = math.ceil(lower*1000-1e-6), math.floor(upper*1000+1e-6)
        if counts_lo > counts_hi:
            raise GraspFlowRefused('抓取修正范围小于CAN分辨率')
        counts = max(counts_lo, min(counts_hi, round(self.goal_mm*1000)))
        applied = self.hold_pose.copy() if self.blocks_motion else desired.copy()
        applied[self.pos] = counts*1e-6+RAW_CLOSED[self.arm]
        applied[self.effort] = self.target_nm
        return applied, self.record(model, applied, measured, opening)

    def record(self, model, applied, measured, opening_mm=None):
        command=gripper_command_counts(applied[self.pos],self.arm)/1000
        active=(self.phase in ('acquiring','await_fresh','holding')
                or self.phase=='preclosing' and self.preclose_model_effort is not None)
        elapsed=None if self.started is None else max(0.,self.last_now-self.started)
        remaining=(max(0.,command-self.preload_goal_mm)
                   if self.phase=='acquiring' and self.preload_goal_mm is not None else None)
        endpoint=bool(active and command<=max(self.v['min_command_mm'],self.bounds[0])+.001)
        messages={'await_closing':'等待模型闭合意图','await_open':'等待夹爪张开',
                  'preclosing':'并行闭合：接触前跟随模型，接触后按标定速度减速',
                  'approach':'等待模型接近抓取位置',
                  'acquiring':'正在建立夹持：双臂保持，夹爪位置与负载控制仍在运行',
                  'await_fresh':'已确认夹稳：双臂保持，等待新的观测和动作块',
                  'holding':'夹持保持，跟随模型搬运',
                  'releasing':'释放已确认：夹爪保持开爪目标，其他关节跟随模型',
                  'released':'已交回模型开爪控制'}
        message=messages[self.phase]
        if self.phase=='await_closing' and self.closing_takeover_ready is False:
            message=(f'等待模型张开至可接管范围：上一条指令 {self.closing_start_command_mm:.3f} mm，'
                     f'闭合终点 {self.v["min_command_mm"]:.3f} mm')
        if self.parallel and self.phase in ('acquiring','await_fresh'):
            message=('并行预紧：模型动作继续更新，未夹稳时约束抬升' if self.phase=='acquiring'
                     else '已夹稳：模型动作继续更新，等待稳定后新观测放行抬升')
        if self.phase=='acquiring' and endpoint:
            message='已到闭合终点，负载尚未确认稳定；控制仍在运行'
        if self.progress and self.phase == 'releasing':
            message='正在核对左爪实际开口与卸载'
        return {'closing_intent_chunks':len(self.closing_sequences),
                'closing_intent_min_chunks':self.closing_min_chunks,
                'release_feedback_verified':self.release_verified, 'trim_active':self.trim_active,
                'phase': self.phase, 'blocks_motion': self.blocks_motion,
                'message':message,'command_can_mm':command,'feedback_can_mm':opening_mm,
                'feedback_effort_nm':self.v['baseline_effort_nm']+self.v['closing_sign']*measured,
                'acquire_elapsed_seconds':elapsed,
                'acquire_remaining_seconds':(max(0.,self.settings['acquire_timeout_seconds']-elapsed)
                                             if self.phase=='acquiring' else None),
                'stable_confirmed_seconds':(max(0.,self.last_now-self.samples[0][0]) if self.samples else 0.),
                'stable_required_seconds':self.settings['stable_seconds'],
                'remaining_closure_mm':remaining,
                'minimum_closure_seconds':None if remaining is None else remaining/self.speed,
                'closure_endpoint_reached':endpoint,
                'acquire_gate':self.settings.get('acquire_gate','opening_window'),
                'acquire_motion_mode':self.settings.get('acquire_motion_mode','hold'),
                'preclose_contact_braking':self.preclose_braking if self.phase=='preclosing' else False,
                'preclose_hold_target_nm':self.preclose_model_effort,
                'preclose_elapsed_seconds':(None if self.preclose_started is None else max(0.,self.last_now-self.preclose_started)),
                'absolute_opening_gate_applied':not self.closing_intent,
                'closing_takeover_ready':self.closing_takeover_ready,
                'closing_start_command_mm':self.closing_start_command_mm,
                'closing_min_command_mm':self.v['min_command_mm'],
                'model_peak_can_mm':self.model_peak_mm,
                'latched_model_effort_nm':self.latched_model_effort_nm,
                'retain_latched_effort_on_model_overshoot':self.retain_latched_effort,
                'model_effort_above_calibration':bool(self.v['closing_sign']*(model[self.effort]-self.v['baseline_effort_nm'])>self.v['max_effort_delta_nm']+1e-9),
                'model_effort_overshoot_ignored':bool(active and self.retain_latched_effort
                    and self.v['closing_sign']*(model[self.effort]-self.v['baseline_effort_nm'])>self.v['max_effort_delta_nm']+1e-9),
                'effective_effort_limit_nm':self.v['baseline_effort_nm']+self.v['closing_sign']*self.v['max_effort_delta_nm'],
                'release_gate':self.settings.get('release_gate','joint_region'),
                'release_confirmed':self.release_started is not None,
                'release_confirmation_seconds':(max(0.,self.last_now-self.release_since)
                                                 if self.phase=='holding' and self.release_since is not None else 0.),
                'release_required_seconds':self.settings['release_confirm_seconds'],
                'release_commit_seconds':self.settings.get('release_commit_seconds',0.),
                'release_commit_remaining_seconds':(max(0.,self.settings['release_commit_seconds']-(self.last_now-self.release_started))
                                                    if self.phase=='releasing' else 0.),
                'release_latched_can_mm':(None if self.release_position_m is None
                                          else gripper_command_counts(self.release_position_m,self.arm)/1000),
                'release_latched_effort_nm':self.release_effort_nm,
                'release_outcome_automatically_verified':False,
                'resume_after_monotonic_ns': self.resume_after_ns,
                'model_raw_position_m': float(model[self.pos]), 'model_target_effort_nm': float(model[self.effort]),
                'flow_raw_position_m': float(applied[self.pos]), 'flow_target_effort_nm': float(applied[self.effort]),
                'calibrated_preload_goal_mm':self.preload_goal_mm,
                'measured_closing_delta_nm': measured, 'stable_proxy_only': True}
