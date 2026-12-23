"""推理执行层的原生位置与力矩混合控制；力矩单位 N·m，不是指尖力 N。"""
from dataclasses import dataclass
import math
import time
from pi05_chunk_guard import gripper_command_counts, GRIPPER_COORDINATE_SCHEMA, RAW_CLOSED


DEFAULT_EFFORT_NM = .5
DEFAULT_MEASURED_EFFORT_NM = 1.
MAX_EFFORT_NM = 5.
DIRECTION_TOLERANCE_M = .0003
DIRECTION_PERSISTENCE_S = .30


@dataclass(frozen=True)
class GripperControl:
    """位置来自已限幅的模型动作，力矩限额来自执行参数，两者同帧下发。"""
    effort_nm: tuple = (DEFAULT_EFFORT_NM, DEFAULT_EFFORT_NM)
    measured = False

    def __post_init__(self):
        values = tuple(float(value) for value in self.effort_nm)
        if len(values) != 2 or any(not math.isfinite(value) or not 0 <= value <= MAX_EFFORT_NM
                                   for value in values):
            raise ValueError('左右夹爪力矩须为 0～5 N·m 的有限数值')
        # 保存实际 CAN 分辨率，避免日志值与发出的 uint16 不一致。
        object.__setattr__(self, 'effort_nm', tuple(round(value * 1000) / 1000 for value in values))

    def command(self, raw_position_m, arm_index, *, freeze=False, effort_cap_nm=None, **feedback):
        if arm_index not in (0, 1):
            raise ValueError('夹爪索引须为 0（left）或 1（right）')
        counts = gripper_command_counts(raw_position_m, arm_index)
        cap = self.effort_nm[arm_index]
        if effort_cap_nm is not None:
            if not math.isfinite(effort_cap_nm) or not 0 <= effort_cap_nm <= cap:
                raise ValueError('临时夹爪力矩限额只能收紧本次上限')
            cap = math.floor(effort_cap_nm * 1000 + 1e-9) / 1000
        effort = math.floor(cap * 1000 + 1e-9)
        payload = (counts.to_bytes(4, 'big', signed=True) + effort.to_bytes(2, 'big')
                   + bytes((0x01, 0x00)))
        return payload, {'position_m': counts * 1e-6, 'effort_nm': effort / 1000,
                         'support_hold_frozen': bool(freeze)}

    def metadata(self):
        return {'mode': 'position_effort', 'arm_order': ['left', 'right'],
                'position_coordinate_schema': GRIPPER_COORDINATE_SCHEMA,
                'effort_nm': list(self.effort_nm), 'effort_source': 'execution_parameter',
                '说明': '原生位置目标＋力矩限额；模型不预测力，不做指尖力 N 的闭环调节。'}

    def controller_args(self):
        return ['--gripper-effort-nm', *(str(value) for value in self.effort_nm)]


class MeasuredEffortControl:
    """将有符号实测力矩目标经方向映射与有界增量 PI 转为 0x159 非负设定。"""
    measured = True

    def __init__(self, caps, closing_signs, kp=.3, ki=.5, slew=1., *,
                 contact_profile=None, contact_profile_sha256=None):
        self.fixed = GripperControl(tuple(caps))
        if closing_signs is None or len(closing_signs)!=2 or any(s not in (-1,1) for s in closing_signs):
            raise ValueError('反馈力矩控制须显式提供左右闭合方向符号，各为 -1 或 1；不得自动猜测')
        if any(not math.isfinite(v) or v<=0 for v in (kp,ki,slew)):
            raise ValueError('力矩反馈控制增益和限速须为有限正数')
        self.signs=tuple(closing_signs);self.kp=kp;self.ki=ki;self.slew=slew
        self.outputs=list(self.fixed.effort_nm);self.last=[None,None];self.errors=[0.,0.]
        self.direction_bad_since=[None,None]
        self.last_direction=[None,None]
        self.opening_start=[None,None]
        self.contact=None;self.contact_path=None;self.contact_sha=None
        if contact_profile is not None:
            from pi05_gripper_contact import load_profile, ContactPositionAssist
            from pathlib import Path
            profile,sha=load_profile(contact_profile,contact_profile_sha256)
            for side,values in profile['sides'].items():
                index=('left','right').index(side)
                if values['closing_sign']!=self.signs[index] or values['command_effort_nm']!=self.fixed.effort_nm[index]:
                    raise ValueError('接触标定的闭合符号或驱动参数与本次执行不一致')
            self.contact=ContactPositionAssist(profile)
            self.contact_path=str(Path(contact_profile).resolve());self.contact_sha=sha

    def configure_execution(self, *, speed_limit_mm_s, initial_can_positions, excursion_mm, disabled=()):
        if self.contact is not None:
            self.contact.configure(speed_limit_mm_s=speed_limit_mm_s,
                initial_can_positions=initial_can_positions,excursion_mm=excursion_mm,disabled=disabled)

    def command(self, raw_position_m, arm_index, *, target_effort_nm=None, actual_effort_nm=None,
                actual_position_m=None, status=None, now=None, execution_dt=None, freeze=False, effort_cap_nm=None,
                rebase_on_change=False, start_opening=False, maintain_close_drive=False):
        if arm_index not in (0,1):
            raise ValueError('夹爪索引须为 0（left）或 1（right）')
        now=time.monotonic() if now is None else now
        cap = self.fixed.effort_nm[arm_index]
        if effort_cap_nm is not None:
            if not math.isfinite(effort_cap_nm) or not 0 <= effort_cap_nm <= cap:
                raise ValueError('临时夹爪力矩限额只能收紧本次上限')
            cap = math.floor(effort_cap_nm * 1000 + 1e-9) / 1000
        values=(target_effort_nm,actual_effort_nm,actual_position_m,raw_position_m,now)
        if any(v is None or not math.isfinite(v) for v in values):
            raise ValueError('力矩反馈控制缺少有限的目标、实测值或时间')
        if not -32.768<=target_effort_nm<=32.767 or not -32.768<=actual_effort_nm<=32.767:
            raise ValueError('夹爪实测力矩目标或反馈超出有符号反馈协议范围')
        if status is None or status & 0x3f or not status & 0x40:
            raise ValueError('夹爪反馈未使能或存在故障，拒绝力矩跟踪')
        previous_time=self.last[arm_index]
        dt=.02 if previous_time is None else now-previous_time
        if not 0<dt<=.1:raise ValueError('力矩反馈控制周期无效或已中断')
        position_dt=dt if execution_dt is None else execution_dt
        if not math.isfinite(position_dt) or not 0<position_dt<=.04:
            if self.contact is not None:raise ValueError('接触位置补偿须使用执行器同一限幅周期，且不超过40 ms')
        closing=bool(self.signs[arm_index]*target_effort_nm>=0)
        direction=self.signs[arm_index] if closing else -self.signs[arm_index]
        # 与实际发送的量化、限幅 CAN 开口完全一致，不能拿模型 raw 坐标直接比较。
        command_position_m=gripper_command_counts(raw_position_m,arm_index)*1e-6
        base_position_m=command_position_m;contact_record={}
        corrected_raw_position_m=raw_position_m
        if self.contact is not None and not freeze:
            command_position_m,contact_record=self.contact.step(command_position_m,arm_index,
                actual_position_m,target_effort_nm,actual_effort_nm,position_dt,now)
            corrected_raw_position_m=command_position_m+RAW_CLOSED[arm_index]
        gap=command_position_m-actual_position_m
        target=direction*target_effort_nm
        measured=direction*actual_effort_nm
        error=target-measured
        # 实测力矩符号不是运动方向指令；位置静差、摩擦和接触均可产生方向差异。
        # 方向与力矩误差均不独立停机；故障、协议数值和时效检查仍强制执行。
        direction_conflict=abs(target_effort_nm)>.02 and (
            (closing and gap>DIRECTION_TOLERANCE_M) or (not closing and gap<-DIRECTION_TOLERANCE_M))
        direction_seconds=0.
        if direction_conflict:
            if self.direction_bad_since[arm_index] is None:self.direction_bad_since[arm_index]=now
            direction_seconds=now-self.direction_bad_since[arm_index]
        else:self.direction_bad_since[arm_index]=None
        # 保持后或切换方向时，旧误差的符号基准已经失效。保留真实输出和变化率约束。
        # 首次开爪从实际已发驱动平滑接入，启动期不把闭合端负载误差带入开爪。
        # 不提高限额，不在确认停滞后补偿。启动窗口只允许进入一次。
        if start_opening and self.opening_start[arm_index] is None:
            self.opening_start[arm_index] = now
        starting = start_opening and not freeze and now-self.opening_start[arm_index] < .3
        rebased = starting or rebase_on_change and not freeze and self.last_direction[arm_index] != direction
        self.last_direction[arm_index] = None if freeze or starting else direction
        if rebased:
            self.errors[arm_index] = error
        # 仅在放盒空闭合的反馈领先边界保留已发驱动。负载超过局部上限时允许 PI 降额。
        hold_drive = bool(maintain_close_drive and arm_index == 1 and effort_cap_nm is not None
                          and not freeze and closing and target > 0 and gap < 0 and 0 <= measured <= cap)
        if freeze:
            # 夹持保持期间只推进时间戳，不更新 PI 输出和积分误差；
            # 上层已锁定位置目标，载荷仍按下一条指令的开口编码。
            self.last[arm_index]=now
        else:
            # 误差继续参与有界 PI；按用户要求不设置误差幅度或持续时间停机门槛。
            delta=(cap-self.outputs[arm_index] if starting else
                   self.kp*(error-self.errors[arm_index])+self.ki*error*dt)
            if hold_drive:
                delta = max(0., delta)
            delta=max(-self.slew*dt,min(self.slew*dt,delta))
            # 增量 PI 存储受限输出，饱和时不会积累不可见的积分量。
            output=max(0.,min(cap,self.outputs[arm_index]+delta))
            self.outputs[arm_index]=output;self.errors[arm_index]=error;self.last[arm_index]=now
        self.outputs[arm_index] = min(self.outputs[arm_index], cap)
        encoded=GripperControl(tuple(self.outputs))
        payload,record=encoded.command(corrected_raw_position_m,arm_index,freeze=freeze)
        record.update(pi_rebased=bool(rebased),opening_start_control=bool(starting),empty_close_drive_held=hold_drive,target_measured_effort_nm=target_effort_nm,actual_measured_effort_nm=actual_effort_nm,
                      closing_sign=self.signs[arm_index],tracking_error_nm=error,
                      tracking_error_abs_nm=abs(error),
                      model_raw_position_m=raw_position_m,actual_position_m=actual_position_m,
                      position_gap_m=gap,direction_conflict=bool(direction_conflict),
                      direction_conflict_seconds=direction_seconds,
                      direction_persistent=bool(direction_conflict and direction_seconds>DIRECTION_PERSISTENCE_S),
                      support_hold_frozen=bool(freeze))
        if effort_cap_nm is not None:record['temporary_effort_cap_nm'] = cap
        if self.contact is not None and not freeze:
            record.update(base_position_gap_m=base_position_m-actual_position_m,**contact_record)
        return payload,record

    def metadata(self):
        result={**self.fixed.metadata(),'mode':'measured_effort_tracking',
                'effort_source':'model_follower_next_state_target','command_cap_source':'execution_parameter',
                'closing_signs':list(self.signs),'kp':self.kp,'ki':self.ki,'slew_nm_s':self.slew,
                'tracking_error_handling':'control_and_log_only',
                'direction_tolerance_mm':DIRECTION_TOLERANCE_M*1000,
                'direction_persistence_s':DIRECTION_PERSISTENCE_S,'direction_handling':'diagnostic_only',
                '说明':'模型输出从臂实测力矩目标；方向映射和有界反馈调节生成 0x159 参数，需实机标定验收。'}
        if self.contact is not None:
            result['contact_assist']={'profile':self.contact_path,'sha256':self.contact_sha,
                'calibrated_sides':list(self.contact.profile['sides']),
                '说明':'在标定范围内补偿夹爪位置；不改写模型力矩目标，也不自动判断或暂停机械臂抬升。'}
        return result

    def controller_args(self):
        result=[*self.fixed.controller_args(),'--gripper-feedback-control','--gripper-closing-sign',
                *map(str,self.signs),'--gripper-feedback-kp',str(self.kp),'--gripper-feedback-ki',str(self.ki),
                '--gripper-effort-slew-nm-s',str(self.slew)]
        if self.contact is not None:
            result.extend(['--gripper-contact-profile',self.contact_path,
                           '--gripper-contact-profile-sha256',self.contact_sha])
        return result


def add_gripper_arguments(parser):
    parser.add_argument('--gripper-effort-nm', type=float, nargs='+', default=None,
                        metavar='NM', help='夹爪位置/力矩混合控制的力矩限额，0～5 N·m；'
                        '一个值用于双侧，两个值依次用于 left、right；'
                        '实测力矩反馈模式默认均为 1.0，固定参数模式默认均为 0.5')
    parser.add_argument('--gripper-feedback-control',action='store_true',help='接收16维模型实测力矩目标并启用有界反馈控制')
    parser.add_argument('--gripper-closing-sign',type=int,nargs=2,choices=(-1,1),help='已标定左右夹爪闭合方向的反馈符号')
    parser.add_argument('--gripper-feedback-kp',type=float,default=.3)
    parser.add_argument('--gripper-feedback-ki',type=float,default=.5)
    parser.add_argument('--gripper-effort-slew-nm-s',type=float,default=1.)
    parser.add_argument('--gripper-contact-profile',help='显式启用经接触标定的位置补偿；默认关闭')
    parser.add_argument('--gripper-contact-profile-sha256',help='父子进程绑定接触配置摘要')


def gripper_control_from_args(parser, args):
    values = args.gripper_effort_nm
    if values is None:
        values = [DEFAULT_MEASURED_EFFORT_NM if args.gripper_feedback_control else DEFAULT_EFFORT_NM]
    if len(values) == 1:
        values = values * 2
    try:
        contact_path=getattr(args,'gripper_contact_profile',None)
        contact_sha=getattr(args,'gripper_contact_profile_sha256',None)
        if (contact_path or contact_sha) and not args.gripper_feedback_control:
            raise ValueError('接触位置补偿只适用于显式启用的16维实测力矩反馈控制')
        if contact_sha and not contact_path:raise ValueError('接触配置摘要缺少对应文件')
        if args.gripper_feedback_control:
            return MeasuredEffortControl(values,args.gripper_closing_sign,args.gripper_feedback_kp,
                                         args.gripper_feedback_ki,args.gripper_effort_slew_nm_s,
                                         contact_profile=contact_path,contact_profile_sha256=contact_sha)
        return GripperControl(tuple(values))
    except (ValueError,OSError,KeyError,TypeError) as error:
        parser.error(str(error))


def configure_gripper_execution(control, state, *, speed_limit_mm_s, excursion_mm, execution_mode,
                                disabled_contact_sides=()):
    if isinstance(control,MeasuredEffortControl):
        control.configure_execution(speed_limit_mm_s=speed_limit_mm_s,
            initial_can_positions=[state[6]-RAW_CLOSED[0],state[13]-RAW_CLOSED[1]],
            excursion_mm=excursion_mm,disabled=tuple(sorted(set(disabled_contact_sides) |
                ({1} if execution_mode=='left_hold_right' else set()))))


def gripper_feedback(arms):
    return [{'position_m': arm.gripper, 'effort_nm': arm.gripper_effort_nm,
             'status': arm.gripper_status,
             'source_monotonic_ns': None if not hasattr(arm, 'gripper_seen') else round(arm.gripper_seen * 1e9)}
            for arm in arms]
