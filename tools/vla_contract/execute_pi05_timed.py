#!/usr/bin/env python3
"""持续接收新鲜模型动作块，按指定时长执行限幅闭环测试。"""
import argparse
from datetime import datetime
import gc
import hashlib
import io
import json
from pathlib import Path
import secrets
import sys
import time

import numpy as np

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'src/piper'))
from piper_can_session import Session,GripperSession,Refused,recorder_idle
from piper.piper_can_writer import CanWriterLease
from piper.piper_feedback import CORE_FEEDBACK_CAN_IDS,encode_limit_query
from load_checkpoint17999_policy import runtime_control_spec
from pi05_gripper_control import (add_gripper_arguments,
                                  gripper_control_from_args, gripper_feedback, configure_gripper_execution)
from pi05_gripper_diagnostics import summarize_coordination
from pi05_trajectory_journal import TrajectoryJournal
from pi05_motion_handoff import VelocityContinuousTransition,InactiveArmHold,ReturnedArmHold
from pi05_action_interpolation import ActionInterpolator
from pi05_control_diagnostics import ControlTiming
from pi05_can_journal import CanFrameJournal
from pi05_grasp_flow import add_grasp_flow_arguments,grasp_flow_from_args
from pi05_support_hold import SupportArmHold
from pi05_support_target import GoalSupportArmHold
from pi05_flow_progress import FlowProgress
from pi05_transport_grip import TransportGripHold,ApproachSettleGate
from pi05_arm_sequence import ArmSequence
from pi05_chunk_guard import (Limiter,validate,gripper_command_counts,JOINTS,RAW_CLOSED,
                             EXECUTION_MODES,execution_actions,validate_execution_packet,
                             model_state_from_can_feedback)
from pi05_timed_guard import DEFAULT,load_guard,effective_limits,validate_packet,state_deviation_limit_deg


def json_scalar(value):
    """把 numpy 标量转为原生 JSON 类型，避免单个字段让状态落盘或结果写盘失败。"""
    if isinstance(value,np.generic):
        return value.item()
    raise TypeError(f'Object of type {type(value).__name__} is not JSON serializable')


def atomic(path,value):
    temporary=path.with_suffix('.tmp.json')
    temporary.write_text(json.dumps(value,ensure_ascii=False,indent=2,default=json_scalar)+'\n')
    temporary.replace(path)


class ControlledArm(GripperSession):
    async_can_log=True
    fast_can_receive=True
    skip_high_speed=True
    def __init__(self,port,directory):
        super().__init__(port,directory)
        self.tracking_deviation_deg=3.
        self.end_pose_parts={};self.end_pose_seen={}
    def process(self,frame):
        super().process(frame)
        if frame.arbitration_id in (0x2A2,0x2A3,0x2A4):
            if len(frame.data)!=8:raise Refused('末端位姿反馈长度无效')
            self.end_pose_parts[frame.arbitration_id]=[
                int.from_bytes(frame.data[i:i+4],'big',signed=True)/1000 for i in (0,4)]
            self.end_pose_seen[frame.arbitration_id]=self.last_frame_source_monotonic
    def get_end_pose(self):
        if (len(self.end_pose_parts)!=3 or max(time.monotonic()-t for t in self.end_pose_seen.values())>.08
                or max(self.end_pose_seen.values())-min(self.end_pose_seen.values())>.02):
            raise Refused('并行夹持的末端位姿反馈缺失、过期或不同步')
        return sum((self.end_pose_parts[cid] for cid in (0x2A2,0x2A3,0x2A4)),[])
    def check(self):
        super().check()
        if self.last_target and any(abs(self.angles[j]-self.last_target[j])>self.tracking_deviation_deg for j in self.angles):
            raise Refused(f'实际关节与最后下发目标的误差超过 {self.tracking_deviation_deg:g}°')


class StalePacket(Refused):
    def __init__(self,record):
        super().__init__(record['reason'])
        self.record=record


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir',type=Path,required=True)
    parser.add_argument('--duration-seconds',type=float,default=10)
    parser.add_argument('--guard-profile',type=Path,default=DEFAULT)
    parser.add_argument('--execution-mode',choices=EXECUTION_MODES,default='bimanual')
    parser.add_argument('--profile',type=Path,default=ROOT/'config/pi05_checkpoint17999_runtime.json')
    add_gripper_arguments(parser)
    add_grasp_flow_arguments(parser)
    args=parser.parse_args()
    gripper_control=gripper_control_from_args(parser,args)
    grasp_flow=grasp_flow_from_args(parser,args,gripper_control,args.execution_mode)
    if not np.isfinite(args.duration_seconds) or args.duration_seconds<.1:
        parser.error('连续运动时长须为不小于 0.1 秒的有限数值')
    guard,guard_sha=load_guard(args.guard_profile)
    if (grasp_flow is not None and (grasp_flow.settings.get('hold_inactive_arm_until_released')
            or grasp_flow.return_wait_config is not None
            or grasp_flow.settings.get('support_hold',{}).get('enabled')
            or grasp_flow.settings.get('transport_grip',{}).get('enabled'))
            and guard.get('chunk_transition_seconds',0.)<=0):
        raise ValueError('阶段保持和支撑臂恢复需要启用连续动作块过渡')
    profile_path=args.profile.resolve()
    if not profile_path.is_relative_to(ROOT):raise ValueError('控制配置超出项目目录')
    profile_bytes=profile_path.read_bytes()
    profile=json.loads(profile_bytes)
    dim=runtime_control_spec(profile,gripper_control)['state_action_dim']
    expected=profile['checkpoint']
    profile_sha256=hashlib.sha256(profile_bytes).hexdigest()
    output=args.output_dir.resolve()
    if not output.is_relative_to(ROOT) or 'tjp' in str(output):raise ValueError('控制日志目录超出允许范围')
    output.mkdir(parents=True,exist_ok=False)
    leases=[];arms=[];trajectory=[]
    result={'说明':'最多执行指定秒数，按固定门禁配置进行驱动限位投影和整次测试限幅。不是完整任务验收。',
            'status':'preparing','motion_cycles':0,'execution_mode':args.execution_mode,'guard':guard,'guard_sha256':guard_sha,
            'gripper_control':gripper_control.metadata()}
    current=None;right_hold=None;right_hold_effort=None;actual_samples=[];right_command_counts=set();journal=None
    stage_hold=None;return_hold=None;arm_sequence=None;grasp_approach_gate=None
    progress=FlowProgress(grasp_flow.progress) if grasp_flow is not None and grasp_flow.progress else None
    sequence_enabled=bool(grasp_flow is not None and grasp_flow.sequence_config is not None
                          and grasp_flow.sequence_config['settings']['enabled'])
    if sequence_enabled and (dim!=16 or not gripper_control.measured or args.execution_mode!='bimanual'):
        raise ValueError('示教双臂阶段交接需要16维实测力矩双臂执行')
    accepted_chunks=[];rejected_chunks=[];first_command_ns=None;last_command_ns=None
    held_chunks=[];grasp_record=None;failure_sample=None
    max_control_dt=0.
    timing=ControlTiming(time);timing.mark('preparing')
    result['grasp_flow']=None if grasp_flow is None else grasp_flow.metadata()
    support_hold=None
    if grasp_flow is not None and grasp_flow.settings.get('support_hold',{}).get('enabled'):
        if not gripper_control.measured or dim!=16:
            raise ValueError('支撑臂保持需要16维实测力矩反馈控制')
        support_type=GoalSupportArmHold if grasp_flow.settings['support_hold'].get('model_target') else SupportArmHold
        support_hold=support_type(grasp_flow.settings['support_hold'],dim=dim)
        if support_hold.arm==grasp_flow.arm:
            raise ValueError('支撑臂保持侧不能与抓取侧相同')
    result['support_hold']=None if support_hold is None else support_hold.metadata()
    transport_grip=None
    if grasp_flow is not None and grasp_flow.settings.get('transport_grip',{}).get('enabled'):
        if not gripper_control.measured or dim!=16 or args.execution_mode!='bimanual':
            raise ValueError('搬运夹持需要16维实测力矩双臂执行')
        transport_grip=TransportGripHold(grasp_flow.settings['transport_grip'],closing_sign=gripper_control.signs[1])
    result['transport_grip']=None if transport_grip is None else transport_grip.metadata()
    support_goal_transition=None
    def pump(seconds):
        deadline=time.monotonic()+seconds
        while time.monotonic()<deadline:
            received=False
            for arm in arms:
                # 小批次交替接收，防止一侧长时间占用另一侧的反馈预算。
                for _ in range(8):
                    if not arm.receive(timeout=0):break
                    received=True
            if not received:time.sleep(min(.0005,max(0,deadline-time.monotonic())))
        # 控制周期偶尔超过 20 ms 时，上面的接收窗口会被压到最小 1 ms；
        # 若此时直接进入下一周期，未排空的反馈会逐周期累积，最终触发停流年龄拒绝。
        # 这里补一个很短的排空窗口：只处理已到达的帧，时间上限远小于抓取流程
        # 100 ms 的采样周期，也不按帧数硬跑，避免连续到达时把控制周期拉长。
        drain_deadline=time.monotonic()+.003
        while time.monotonic()<drain_deadline:
            received=False
            for arm in arms:
                for _ in range(8):
                    if not arm.receive(timeout=0):break
                    received=True
            if not received:break
    def actual_state():
        values=[]
        for arm in arms:
            arm.check()
            values.extend([*[float(np.deg2rad(arm.angles[j])) for j in range(1,7)],arm.gripper])
        if gripper_control.measured:values.extend(arm.gripper_effort_nm for arm in arms)
        return model_state_from_can_feedback(values)
    def command(state,control_dt=.02,guarded_arm=None):
        gripper_commands=[]
        if arm_sequence is not None and not np.array_equal(state,arm_sequence.apply(state)):
            raise Refused('非工作臂目标偏离阶段锁定指令')
        if stage_hold is not None and stage_hold.active:
            if not np.array_equal(state[stage_hold.indices],stage_hold.target[stage_hold.indices]):
                raise Refused('空闲臂目标偏离本阶段锁定的保持目标')
        if return_hold is not None and return_hold.active:
            if not np.array_equal(state[return_hold.indices],return_hold.target):
                raise Refused('回撤后等待的关节目标偏离锁定目标')
        if right_hold is not None:
            if (not np.array_equal(state[7:13],right_hold[:6])
                    or gripper_command_counts(state[13],1)!=gripper_command_counts(right_hold[6],1)):
                raise Refused('右臂目标偏离本次锁定的保持目标')
        if right_hold_effort is not None and state[15]!=right_hold_effort:
            raise Refused('右夹爪力矩目标偏离本次锁定的保持目标')
        if support_hold is not None and support_hold.active:
            if (not np.array_equal(state[support_hold.hold_indices],support_hold.target[support_hold.hold_indices])
                    or (support_hold.effort is not None and state[support_hold.effort]!=support_hold.target[support_hold.effort])):
                raise Refused('支撑臂目标偏离本次锁定的保持目标')
        if transport_grip is not None and transport_grip.active:
            if not np.array_equal(state[transport_grip.held_indices],transport_grip.target[transport_grip.held_indices]):
                raise Refused('右臂接触验证或搬运夹持目标偏离已锁存指令')
        plans=[]
        for index,arm in enumerate(arms):
            offset=index*7
            target={j:float(np.rad2deg(state[offset+j-1])) for j in range(1,7)}
            if arm.last_target and max(abs(target[j]-arm.last_target[j]) for j in target)>guard['joint_velocity_deg_s']*.04+.01:
                raise Refused('控制目标增量超过本次速度配置的周期上限')
            for j,value in target.items():
                limit=arm.limits[j]
                if not limit['min_angle_deg']<=value<=limit['max_angle_deg']:raise Refused('目标超出本次读回限位')
            support_frozen=bool(support_hold is not None and support_hold.active and index==support_hold.arm)
            transport_frozen=bool(transport_grip is not None and transport_grip.active and index==transport_grip.arm)
            phase_frozen=bool(arm_sequence is not None and arm_sequence.gripper_frozen(index))
            frozen=support_frozen or transport_frozen or phase_frozen or guarded_arm==index
            temporary_cap = transport_grip.empty_effort_cap_nm if transport_grip is not None and index == 1 else None
            if temporary_cap is not None:temporary_cap = min(temporary_cap, gripper_control.fixed.effort_nm[index])
            payload,gripper_command=gripper_control.command(state[offset+6],index,
                target_effort_nm=state[14+index] if gripper_control.measured else None,
                actual_effort_nm=arm.gripper_effort_nm,actual_position_m=arm.gripper,status=arm.gripper_status,
                execution_dt=control_dt,freeze=frozen,rebase_on_change=progress is not None,
                effort_cap_nm=temporary_cap)
            gripper_command.update(support_hold_frozen=support_frozen,transport_grip_frozen=transport_frozen,
                                   phase_hold_frozen=phase_frozen,
                                   feedback_control_frozen=frozen,progress_hold=guarded_arm==index)
            counts=int.from_bytes(payload[:4],'big',signed=True)
            if stage_hold is not None and stage_hold.active and index==stage_hold.arm:
                if counts!=gripper_command_counts(stage_hold.target[offset+6],index):
                    raise Refused('空闲夹爪载荷偏离本阶段锁定的保持目标')
            plans.append((arm,target,payload,counts))
            gripper_commands.append(gripper_command)
        for index,(arm,target,payload,counts) in enumerate(plans):
            arm.target(target)
            arm.send(0x159,payload)
            if index==1:right_command_counts.add(counts)
        return gripper_commands
    def sample_actual():
        value=actual_state();actual_samples.append(value.copy());return value
    # 控制与接收循环期间关闭自动循环 GC：轨迹和帧诊断对象累积后，世代回收
    # 可能造成数十毫秒的 stop-the-world 停顿并触发 CAN 帧龄拒绝；引用计数仍
    # 会即时释放无环对象，进程生命周期短，退出前恢复。
    gc_was_enabled=gc.isenabled()
    gc.disable()
    try:
        journal=TrajectoryJournal(output/'trajectory.jsonl')
        recorder_idle()
        for side in ('left','right'):
            lease=CanWriterLease('can_'+side);lease.acquire();leases.append(lease)
            directory=output/side;directory.mkdir()
            arms.append(ControlledArm('can_'+side,directory))
            arms[-1].tracking_deviation_deg=guard.get('tracking_deviation_deg',3.)
            arms[-1].limit_tolerance_deg=guard.get('feedback_limit_tolerance_deg',0.)
            per_joint=guard.get('joint_feedback_limit_tolerances_deg')
            if per_joint is not None:
                arms[-1].joint_limit_tolerances_deg={j:float(per_joint[j-1]) for j in range(1,7)}
        pump(1.5)
        for arm in arms:
            arm.check()
            if any(arm.counts[c]<20 for c in CORE_FEEDBACK_CAN_IDS):raise Refused('核心反馈不完整')
            for j in range(1,7):arm.send(0x472,encode_limit_query(j));pump(.035)
            if len(arm.limits)!=6:raise Refused('驱动限位读回不完整')
        lower,upper=effective_limits(
            [np.deg2rad(a.limits[j]['min_angle_deg']) for a in arms for j in range(1,7)],
            [np.deg2rad(a.limits[j]['max_angle_deg']) for a in arms for j in range(1,7)])
        if grasp_flow is not None and grasp_flow.parallel:
            arm=arms[grasp_flow.arm]
            result['pregrasp_kinematics_verification']=grasp_flow.verify_motion_kinematics(
                np.deg2rad([arm.angles[j] for j in range(1,7)]),arm.get_end_pose())
        token=secrets.token_hex(16)
        atomic(output/'ready.json',{'token':token,'status':'ready','execution_mode':args.execution_mode,
                                   'gripper_control':gripper_control.metadata(),
                                   'grasp_flow':None if grasp_flow is None else grasp_flow.metadata(),
                                   'state':actual_state().tolist(),'ready_at_ns':time.time_ns(),
                                   'joint_lower_rad':lower.tolist(),'joint_upper_rad':upper.tolist(),'guard_sha256':guard_sha})
        def source_age_ms(request):
            oldest=request.get('oldest_source_monotonic_ns')
            if oldest is not None:return (time.monotonic_ns()-oldest)/1e6
            return (time.time_ns()-request['oldest_source_timestamp_ns'])/1e6
        def read_packet(last_sequence,request):
            sequence=request['sequence']
            if not isinstance(sequence,int) or sequence!=last_sequence+1:raise Refused('动作块序号不连续或重复')
            if request['token']!=token:raise Refused('动作块不属于本次控制会话')
            if request.get('execution_mode')!=args.execution_mode:raise Refused('动作块执行模式与本控制器不一致')
            actions_path=Path(request['actions_path']).resolve()
            if not actions_path.is_relative_to(output.parent) or 'tjp' in str(actions_path):raise Refused('动作文件路径超出本次会话')
            payload=actions_path.read_bytes()
            if hashlib.sha256(payload).hexdigest()!=request['actions_sha256']:raise Refused('动作文件摘要不匹配')
            if request['checkpoint']!=expected:raise Refused('动作块不是指定 checkpoint 的输出')
            if request.get('profile_sha256',profile_sha256)!=profile_sha256:
                raise Refused('推理与控制器的固定配置摘要不一致')
            if request.get('guard_sha256')!=guard_sha:raise Refused('推理与执行器门禁配置不一致')
            if grasp_flow is not None:
                if request.get('grasp_flow_sha256')!=grasp_flow.sha:
                    raise Refused('推理与执行器抓取流程配置不一致')
                if type(request.get('oldest_source_monotonic_ns')) is not int:
                    raise Refused('抓取流程需要全部传感器的单调时间戳')
            with np.load(io.BytesIO(payload),allow_pickle=False) as data:
                if str(data['execution_mode'].item())!=args.execution_mode:raise Refused('动作文件中的执行模式不一致')
                actions,state,projections=validate_packet(data['raw_actions'],data['actions'],data['observed_state'],
                    lower,upper,guard['projection_margin_deg'],args.execution_mode,
                    gripper_margin_mm=guard.get('gripper_projection_margin_mm'))
            current=actual_state()
            if current.shape!=state.shape:
                raise Refused('模型动作维度与夹爪控制模式不一致；16维实测力矩模型须显式启用反馈控制')
            now=time.time_ns();now_monotonic=time.monotonic_ns()
            oldest_monotonic=request.get('oldest_source_monotonic_ns')
            source_age_ns=now_monotonic-oldest_monotonic if oldest_monotonic is not None else now-request['oldest_source_timestamp_ns']
            finished_monotonic=request.get('inference_finished_monotonic_ns')
            output_age_ns=now_monotonic-finished_monotonic if finished_monotonic is not None else now-request['inference_finished_ns']
            if source_age_ns<0 or output_age_ns<0:raise Refused('模型观测或推理完成时间来自未来')
            if source_age_ns>400_000_000 or output_age_ns>150_000_000:
                raise StalePacket({'sequence':sequence,'recoverable':True,
                    'reason':f'动作块过期：原始观测 {source_age_ns/1e6:.3f} ms（上限 400 ms），'
                             f'推理输出 {output_age_ns/1e6:.3f} ms（上限 150 ms）',
                    'source_age_ms':source_age_ns/1e6,'output_age_ms':output_age_ns/1e6})
            deviation_limit=state_deviation_limit_deg(guard,source_age_ns/1e9)
            if np.max(abs(current[JOINTS]-state[JOINTS]))>np.deg2rad(deviation_limit):raise Refused('推理后实测状态偏差超过本次门禁配置')
            reference_monotonic=request.get('reference_monotonic_ns')
            if reference_monotonic is not None:
                elapsed=(now_monotonic-reference_monotonic)/1e9
            else:
                elapsed=(now-request['reference_timestamp_ns'])/1e9
                reference_monotonic=now_monotonic-round(elapsed*1e9)
            if not 0<=elapsed<1.6:raise Refused('模型动作块已过期')
            request['projection_count']=len(projections)
            return request,actions,state,current,reference_monotonic,elapsed,sequence
        def receive_packet(last_received,incoming):
            try:
                packet=read_packet(last_received,incoming)
                return packet,packet[-1]
            except StalePacket as exc:
                rejected_chunks.append(exc.record)
                atomic(output/'rejected.json',exc.record)
                return None,exc.record['sequence']
        deadline=time.monotonic()+90;last_received_sequence=-1;packet=None
        while packet is None:
            pump(.01);actual_state()
            path=output/'request.json'
            if path.exists():
                incoming=json.loads(path.read_text())
                incoming_sequence=incoming['sequence']
                if incoming_sequence<last_received_sequence:raise Refused('收到回退的动作块序号')
                if incoming_sequence>last_received_sequence:
                    packet,last_received_sequence=receive_packet(last_received_sequence,incoming)
            if time.monotonic()>deadline:raise Refused('等待新鲜模型动作块超时')
        request,actions,state,current,reference,elapsed,sequence=packet
        observed_state=state.copy()
        # 保持目标由执行器在此刻独立锁定，不能由模型指定，也不随后续反馈刷新。
        if args.execution_mode=='left_hold_right':
            right_hold=current[7:14].copy()
            if current.size==16:right_hold_effort=float(current[15])
            actions=execution_actions(actions,current,args.execution_mode)
            state=state.copy();state[7:14]=right_hold
            if right_hold_effort is not None:state[15]=right_hold_effort
            validate(actions,state)
        actual_samples.append(current.copy())
        limiter=Limiter(current,**{k:guard[k] for k in ['joint_velocity_deg_s','joint_excursion_deg','gripper_velocity_mm_s','gripper_excursion_mm']},
                        limit_margin_deg=guard.get('command_limit_margin_deg',0.),
                        joint_limit_margins_deg=guard.get('joint_limit_margins_deg'),
                        driver_lower=lower,driver_upper=upper)
        if isinstance(support_hold,GoalSupportArmHold):
            joints=support_hold.joints;driver=slice(support_hold.arm*6,support_hold.arm*6+6)
            support_hold.configure_goal_limits(
                np.maximum(limiter.command_lower[driver],limiter.initial[joints]-limiter.radius[joints]),
                np.minimum(limiter.command_upper[driver],limiter.initial[joints]+limiter.radius[joints]))
        if sequence_enabled:
            joint_indices=np.r_[np.arange(6),np.arange(7,13)]
            arm_sequence=ArmSequence(grasp_flow.sequence_config,limiter.position,
                np.maximum(limiter.command_lower,limiter.initial[joint_indices]-limiter.radius[joint_indices]),
                np.minimum(limiter.command_upper,limiter.initial[joint_indices]+limiter.radius[joint_indices]))
            grasp_approach_gate=ApproachSettleGate(
                preopen_mm=grasp_flow.progress['preopen_mm'] if progress else None,
                closing_sign=transport_grip.sign,
                travel_mm=transport_grip.settings['closing_travel_mm'],
                min_open_mm=transport_grip.settings['arm_opening_mm'] if transport_grip is not None else 5.)
            result['arm_sequence']=dict(grasp_flow.settings['arm_sequence'])
        if not sequence_enabled and grasp_flow is not None and grasp_flow.settings.get('hold_inactive_arm_until_released'):
            # 锁定经过指令限位投影后的起始目标；后续观测不能改写它。
            stage_hold=InactiveArmHold(limiter.position,active_side=grasp_flow.side)
        if grasp_flow is not None and grasp_flow.return_wait_config is not None:
            return_hold=ReturnedArmHold(grasp_flow.return_wait_config,side=grasp_flow.side,dim=current.size)
        configure_gripper_execution(gripper_control,current,speed_limit_mm_s=guard['gripper_velocity_mm_s'],
            excursion_mm=guard['gripper_excursion_mm'],execution_mode=args.execution_mode,
            disabled_contact_sides=(() if grasp_flow is None else (grasp_flow.arm,))+
                                   (() if stage_hold is None else (stage_hold.arm,)))
        if grasp_flow is not None:
            grasp_flow.configure(initial_can_positions=[current[6]-RAW_CLOSED[0],current[13]-RAW_CLOSED[1]],
                excursion_mm=guard['gripper_excursion_mm'],speed_limit_mm_s=guard['gripper_velocity_mm_s'])
        # 新块继承上一周期实际下发的位置和速度，偏置使用三次 Hermite 过渡。
        transition_seconds=guard.get('chunk_transition_seconds',0.)
        interpolation=guard.get('joint_interpolation','linear')
        action_curve=ActionInterpolator(actions,state,interpolation)
        transition=VelocityContinuousTransition(transition_seconds,interpolation=interpolation) if transition_seconds>0 else None
        resume_transitions={}
        last_command_velocity=np.zeros_like(limiter.position)
        def effective_motion(value):
            value=value if stage_hold is None else stage_hold.apply(value)
            value=value if return_hold is None else return_hold.apply(value)
            value=value if support_hold is None else support_hold.apply(value)
            value=value if arm_sequence is None else arm_sequence.apply(value)
            return value if transport_grip is None else transport_grip.apply(value)
        def begin_transition(anchor_time):
            resume_transitions.clear()
            if transition is None:return 0.
            transition.begin(effective_motion(actions),effective_motion(state),reference/1e9,
                position=limiter.position,velocity=last_command_velocity,anchor_time=anchor_time)
            return float(np.rad2deg(np.max(abs(transition.offset[JOINTS]))))
        def resume_arm(hold,anchor_time,*,key=None,indices=None):
            curve=VelocityContinuousTransition(transition_seconds,interpolation=interpolation)
            curve.begin(effective_motion(actions),effective_motion(state),reference/1e9,position=limiter.position,
                velocity=last_command_velocity,anchor_time=anchor_time)
            resume_transitions[hold.arm if key is None else key]=(hold.indices if indices is None else indices,curve)
            return curve
        initial_offset=limiter.position-effective_motion(action_curve.position(elapsed))
        result.update(status='executing',checkpoint=expected,input_state=observed_state.tolist(),
                      interpolation_state=state.tolist(),initial_actual=current.tolist(),chunk_transition_seconds=transition_seconds,
                      chunk_transition_method='position_velocity_hermite' if transition is not None else 'disabled',
                      joint_interpolation=interpolation,
                      joint_command_lower_rad=limiter.command_lower.tolist(),joint_command_upper_rad=limiter.command_upper.tolist(),
                      initial_seam_offset_deg=0. if transition is None else float(np.rad2deg(np.max(abs(initial_offset[JOINTS])))),
                      effective_first_action=actions[0].tolist(),effective_max_joint_delta_deg=float(np.rad2deg(np.max(abs(actions[:,JOINTS]-state[JOINTS])))),
                      start_elapsed_s=elapsed,expired_action_points_at_start=int(elapsed/.1),source_age_at_start_ms=source_age_ms(request))
        atomic(output/'accepted.json',{'sequence':sequence})
        accepted_chunks=[{'sequence':sequence,'source_age_ms':result['source_age_at_start_ms'],'projection_count':request['projection_count'],'seam_offset_deg':0.0}]
        start_mono=time.monotonic();last_cycle=start_mono-.02
        begin_transition(last_cycle)
        atomic(output/'started.json',{'started_monotonic':start_mono,'deadline_monotonic':start_mono+args.duration_seconds,'duration_seconds':args.duration_seconds})
        first_command_ns=None;last_command_ns=None
        frozen_elapsed=elapsed;frozen_model=None;last_valid_packet=time.monotonic();last_grasp_phase=None
        last_grasp_progress_write=float('-inf')
        while True:
            now_mono=time.monotonic();elapsed=(time.monotonic_ns()-reference)/1e9
            if now_mono-start_mono>=args.duration_seconds:break
            timing.begin_cycle()
            incoming=json.loads((output/'request.json').read_text())
            if incoming['sequence']<last_received_sequence:raise Refused('收到回退的动作块序号')
            if incoming['sequence']>last_received_sequence:
                timing.mark('packet_load_and_ack')
                packet,last_received_sequence=receive_packet(last_received_sequence,incoming)
                if packet is not None:
                    new_request,new_actions,new_state,feedback,new_reference,new_elapsed,new_sequence=packet
                    last_valid_packet=time.monotonic()
                    usable=grasp_flow is None or grasp_flow.packet_is_usable(new_request,time.monotonic())
                    if not usable:
                        held_chunks.append(new_sequence)
                        atomic(output/'accepted.json',{'sequence':new_sequence,'applied':False,'grasp_phase':grasp_flow.phase})
                    else:
                        request,reference,elapsed,sequence=new_request,new_reference,new_elapsed,new_sequence
                        if right_hold is not None:
                            new_state=new_state.copy();new_state[7:14]=right_hold
                            if right_hold_effort is not None:new_state[15]=right_hold_effort
                            new_actions=execution_actions(new_actions,new_state,args.execution_mode)
                        actions,state=new_actions,new_state
                        action_curve=ActionInterpolator(actions,state,interpolation)
                        seam_offset_deg=begin_transition(last_cycle)
                        accepted_chunks.append({'sequence':sequence,'source_age_ms':source_age_ms(request),'projection_count':request['projection_count'],'seam_offset_deg':seam_offset_deg})
                        atomic(output/'accepted.json',{'sequence':sequence})
            timing.mark('feedback_check')
            now_ns=time.monotonic_ns();now_mono=now_ns/1e9
            if now_mono-start_mono>=args.duration_seconds:break
            paused=grasp_flow is not None and grasp_flow.blocks_motion
            elapsed=frozen_elapsed if paused else (now_ns-reference)/1e9
            if not 0<=elapsed<1.6 or (grasp_flow is not None and time.monotonic()-last_valid_packet>=1.6):
                raise Refused('连续测试未及时收到新鲜动作块')
            dt=now_mono-last_cycle
            max_control_dt=max(max_control_dt,dt)
            if dt>.25:raise Refused('执行调度停顿超过 250 ms')
            command_anchor_time=last_cycle
            last_cycle=now_mono
            actual=sample_actual()
            feedback=gripper_feedback(arms)
            timing.mark('trajectory_and_grasp')
            if np.max(abs(actual[JOINTS]-current[JOINTS]))>np.deg2rad(guard['joint_excursion_deg']+1):
                raise Refused('实际关节偏移超过本次测试范围')
            if return_hold is not None:
                event=return_hold.update(grasp_flow.phase,now_mono,sequence,actual,limiter.position,
                    actions,state,elapsed)
                if event=='resumed':resume_arm(return_hold,command_anchor_time)
            model_desired=frozen_model.copy() if paused else action_curve.position(elapsed)
            transition_weight=0.;desired=effective_motion(model_desired)
            if transition is not None and not paused:
                transition_weight=transition.weight(now_mono)
                desired=transition.apply(desired,now_mono)
                for indices,curve in resume_transitions.values():
                    resumed=curve.apply(effective_motion(model_desired),now_mono)
                    desired[indices]=resumed[indices]
                    transition_weight=max(transition_weight,curve.weight(now_mono))
            control_dt=min(.04,max(.001,dt))
            guarded_arm=None
            grasp_phase_changed=False
            if grasp_flow is not None:
                failure_sample={'model_desired':model_desired.tolist(),'actual':actual.tolist(),'feedback':feedback,
                                'previous_can_mm':gripper_control.contact.previous[grasp_flow.arm],
                                'minimum_command_mm':grasp_flow.v['min_command_mm']}
                if progress:
                    progress.check(now_mono,actual,limiter.position,feedback,arm_sequence,grasp_flow,transport_grip)
                desired,grasp_record=grasp_flow.step(desired,actual,limiter.position,feedback,
                    previous_can_mm=gripper_control.contact.previous[grasp_flow.arm],
                    now=now_mono,dt=control_dt,model_intent=model_desired)
                if grasp_flow.blocks_motion and not paused:
                    frozen_elapsed=elapsed;frozen_model=model_desired.copy()
                if grasp_flow.phase!=last_grasp_phase:
                    grasp_record['updated_monotonic_ns']=time.monotonic_ns()
                    atomic(output/'grasp_flow_state.json',grasp_record)
                    last_grasp_phase=grasp_flow.phase
                    grasp_phase_changed=True
                if stage_hold is not None and stage_hold.release(grasp_flow.phase,now_mono):
                    # released 才交回另一臂；从最后保持位置及零速度平滑接入当前模型块。
                    # 抓取侧的过渡继续运行，只为刚恢复的一侧建立新的过渡。
                    curve=resume_arm(stage_hold,command_anchor_time)
                    resumed=curve.apply(effective_motion(model_desired),now_mono)
                    desired=desired.copy();desired[stage_hold.indices]=resumed[stage_hold.indices]
                    transition_weight=max(transition_weight,curve.weight(now_mono))
                    if gripper_control.contact is not None:
                        gripper_control.contact.disabled.discard(stage_hold.arm)
            if (support_hold is not None and grasp_flow is not None and grasp_flow.phase=='released'
                    and (transport_grip is None or transport_grip.confirmed or support_hold.active)):
                other_held=((stage_hold is not None and stage_hold.active and stage_hold.arm==support_hold.other)
                            or (return_hold is not None and return_hold.active and return_hold.arm==support_hold.other))
                support_event=support_hold.update(now=now_mono,actual=actual,command=limiter.position,
                    feedback=feedback,predicted=actions,observed=state,elapsed=elapsed,other_held=other_held,sequence=sequence)
                if support_event=='target_selected':
                    support_goal_transition=VelocityContinuousTransition(support_hold.cfg['transition_seconds'],interpolation=interpolation)
                    support_goal_transition.begin(np.tile(support_hold.target,(16,1)),support_hold.target,now_mono,
                        position=limiter.position,velocity=last_command_velocity,anchor_time=now_mono)
                if support_event=='locked' and transition is not None and transition.offset is not None:
                    # 锁存发生在当前块过渡开始之后；清掉支撑臂过渡偏置，保持期间只执行锁定目标。
                    transition.offset[support_hold.hold_indices]=0.
                    transition.velocity_offset[support_hold.hold_indices]=0.
                if support_event=='released':
                    curve=resume_arm(support_hold,command_anchor_time)
                    resumed=curve.apply(effective_motion(model_desired),now_mono)
                    desired=desired.copy();desired[support_hold.hold_indices]=resumed[support_hold.hold_indices]
                    transition_weight=max(transition_weight,curve.weight(now_mono))
                    if gripper_control.contact is not None:
                        gripper_control.contact.disabled.discard(support_hold.arm)
                if grasp_record is not None:
                    grasp_record['support_hold']=support_hold.record()
            if (transport_grip is not None and grasp_flow.phase=='released'
                    and (arm_sequence is None or transport_grip.active or (
                        arm_sequence.phase in ('right_lift','left_lid','right_place','left_settle','right_final') and not arm_sequence.final_ready))):
                release_allowed=(not isinstance(support_hold,GoalSupportArmHold) or support_hold.allows_gripper_release)
                if arm_sequence is not None:release_allowed=arm_sequence.allows_gripper_release
                was_settling=transport_grip.phase=='settling'
                close_after_release = bool(
                    arm_sequence is not None and arm_sequence.phase == 'right_place'
                    and arm_sequence.release_retreat_enabled and transport_grip.release_completed
                    and (transport_grip.closes_from_model or arm_sequence.allows_empty_close)
                    and arm_sequence.retreat_is_clear(actual, limiter.position))
                model_close_target=model_desired[transport_grip.indices]
                if close_after_release and transport_grip.closes_from_model and transport_grip.phase=='released_hold':
                    # 异步刷新下每个新块近端常重复当前开口，远端才给出闭爪目标；
                    # 取连续预测确认的闭爪意图并在进入空爪闭合时锁存。
                    model_close_target=transport_grip.model_empty_goal(actions)
                transport_event=transport_grip.update(now=now_mono,command=limiter.position,
                    # 释放意图取新块首个预测步；观测到首步的插值每次会从实测
                    # 夹持负载重新起步，不能用它反复清空持续释放的确认计时。
                    feedback=feedback,model=actions[0],sequence=sequence,allow_release=release_allowed,
                    allow_acquisition_hold=arm_sequence is None or arm_sequence.phase=='right_lift',
                    hold_after_release=arm_sequence is not None and arm_sequence.phase in ('right_place','left_settle'),
                    close_after_release=close_after_release,
                    allow_contact=not progress or arm_sequence.phase!='right_lift' or grasp_approach_gate.released,
                    model_close_target=model_close_target)
                if transport_event=='locked' and (was_settling or (progress and grasp_approach_gate.hold_at is not None)):
                    joints=np.arange(7,13)
                    curve=resume_arm(transport_grip,command_anchor_time,key=('transport_joints',1),indices=joints)
                    resumed=curve.apply(effective_motion(model_desired),now_mono)
                    desired=desired.copy();desired[joints]=resumed[joints]
                if transport_event=='locked' and isinstance(support_hold,GoalSupportArmHold):
                    support_hold.reset_for_transport(now_mono)
                if transport_event in ('locked','released_held','empty_close_started','empty_closed') and transition is not None and transition.offset is not None:
                    transition.offset[transport_grip.indices]=0.
                    transition.velocity_offset[transport_grip.indices]=0.
                if transport_event=='release_committed' and support_hold is not None:
                    if support_hold.release_for_transport(now_mono)=='released':
                        curve=resume_arm(support_hold,command_anchor_time)
                        resumed=curve.apply(effective_motion(model_desired),now_mono)
                        desired=desired.copy();desired[support_hold.hold_indices]=resumed[support_hold.hold_indices]
                        transition_weight=max(transition_weight,curve.weight(now_mono))
                        if gripper_control.contact is not None:
                            gripper_control.contact.disabled.discard(support_hold.arm)
                if transport_event in ('released','release_hold_resumed'):
                    curve=resume_arm(transport_grip,command_anchor_time,key=('transport_grip',transport_grip.arm))
                    resumed=curve.apply(effective_motion(model_desired),now_mono)
                    desired=desired.copy();desired[transport_grip.indices]=resumed[transport_grip.indices]
                    transition_weight=max(transition_weight,curve.weight(now_mono))
                if grasp_record is not None:
                    grasp_record['transport_grip']=transport_grip.record()
                    if support_hold is not None:grasp_record['support_hold']=support_hold.record()
            if arm_sequence is not None:
                event=arm_sequence.update(now=now_mono,actual=actual,command=limiter.position,
                    model=actions[-1],sequence=sequence,banana_phase=grasp_flow.phase,
                    transport_active=transport_grip.blocks_handoff,handoff_model=actions[5],
                    transport_confirmed=transport_grip.confirmed,transport_released=transport_grip.release_completed,
                    transport_empty_closed=transport_grip.empty_closed,
                    right_end_pose=arms[1].get_end_pose() if arm_sequence.release_retreat_enabled and arm_sequence.phase == 'right_place' else None)
                if event=='handoff':
                    # 交接时从上一条实际下发指令、零保持速度重新接入，避免模型噪声跳变。
                    begin_transition(command_anchor_time)
                    desired=effective_motion(model_desired)
                    if transition is not None:desired=transition.apply(desired,now_mono)
                desired=arm_sequence.guide(desired,limiter.position,control_dt)
                grasp_record['arm_sequence']=arm_sequence.record()
            desired=effective_motion(desired)
            if isinstance(support_hold,GoalSupportArmHold) and support_hold.phase=='reaching':
                guided=support_goal_transition.apply(support_hold.target,now_mono)
                desired=desired.copy();desired[support_hold.joints]=guided[support_hold.joints]
            if arm_sequence is not None:
                desired=arm_sequence.guard_retreat(desired,limiter.position)
            if progress:
                desired,guarded_arm=progress.guard_start(desired,limiter.position,actual,
                    arm_sequence.phase,grasp_flow.phase,transport_grip.phase)
                grasp_record['progress']=progress.record
            if grasp_approach_gate is not None:
                gate_active=(arm_sequence.phase=='right_lift' and transport_grip is not None
                             and transport_grip.phase in ('await_open','await_contact'))
                was_approach_hold=grasp_approach_gate.hold_at is not None
                if not grasp_approach_gate.update(now=now_mono,actual=actual,command=limiter.position,
                        desired=desired,active=gate_active,model=actions[0] if elapsed<.1 else model_desired,
                        actions=actions,elapsed=elapsed,sequence=sequence):
                    desired=desired.copy()
                    desired[transport_grip.pos]=limiter.position[transport_grip.pos]
                    if progress:
                        desired[transport_grip.effort]=limiter.position[transport_grip.effort]
                        guarded_arm=transport_grip.arm
                else:
                    desired=grasp_approach_gate.limit_opening(desired)
                if grasp_approach_gate.hold_at is not None:
                    desired=desired.copy()
                    desired[7:13]=limiter.position[7:13]
                elif gate_active and was_approach_hold and transition is not None:
                    # 模型撤回夹取意图时，从最后保持位置平滑恢复关节，夹爪仍遵从本周期门禁。
                    joints=np.arange(7,13)
                    curve=resume_arm(transport_grip,command_anchor_time,key=('transport_joints',1),indices=joints)
                    desired=desired.copy()
                    desired[joints]=curve.apply(effective_motion(model_desired),now_mono)[joints]
                if grasp_record is not None:
                    grasp_record['right_approach_gate']=grasp_approach_gate.record()
            if stage_hold is not None and grasp_record is not None:
                grasp_record.update(idle_arm_side=stage_hold.side,idle_arm_held=stage_hold.active)
            if return_hold is not None and grasp_record is not None:
                grasp_record.update(return_hold_phase=return_hold.phase,return_hold_side=return_hold.side)
                if return_hold.active:
                    grasp_record.update(idle_arm_side=return_hold.side,idle_arm_held=True)
            previous_command=limiter.position.copy()
            applied=limiter.step(desired,min(.04,max(.001,dt)))
            if grasp_flow is not None and grasp_flow.parallel:
                offset=grasp_flow.arm*7
                index=grasp_flow.arm*6
                applied,motion_record=grasp_flow.guard_command(applied,previous_command,control_dt,
                    joint_lower=np.maximum(limiter.command_lower[index:index+6],limiter.initial[offset:offset+6]-limiter.radius[offset:offset+6]),
                    joint_upper=np.minimum(limiter.command_upper[index:index+6],limiter.initial[offset:offset+6]+limiter.radius[offset:offset+6]))
                limiter.position[:]=applied
                grasp_record.update(motion_record)
            # 回撤后的保持只锁定已下发的六关节位置，不覆盖夹爪动作或力矩。
            if return_hold is not None and return_hold.active:
                applied=return_hold.apply(applied);limiter.position[:]=applied
            if arm_sequence is not None:
                # 固定的是上一条已经通过同一限幅器的指令；模型、插值和抓取逻辑均不能改写。
                applied=arm_sequence.apply(applied);limiter.position[:]=applied
            if transport_grip is not None and transport_grip.active:
                # 复写已经下发的锁存目标；接触验证期包含右臂关节，夹稳后只保持夹爪。
                applied=transport_grip.apply(applied);limiter.position[:]=applied
            if (arm_sequence is not None and arm_sequence.phase == 'right_place'
                    and transport_grip.closes_from_model
                    and transport_grip.phase in ('empty_closing', 'empty_closed')
                    and not arm_sequence.retreat_is_clear(actual, applied)):
                if not progress or not arm_sequence.retreat_is_clear(actual,previous_command):
                    raise Refused('放盒后本周期右臂指令退出距离不足，停止空爪闭合与交接')
                # 分轴限速后的候选可落回边界内。仅在实际和上一条指令仍达标时保留原关节位置。
                applied[7:13]=previous_command[7:13]
                limiter.position[:]=applied
                grasp_record['progress']['retreat_command_held']=True
            last_command_velocity=(applied-previous_command)/max(.001,dt)
            timing.mark('can_send')
            gripper_commands=command(applied,min(.04,max(.001,dt)),guarded_arm)
            timing.mark('progress_publish')
            if grasp_flow is not None:
                grasp_record['command_can_mm']=gripper_commands[grasp_flow.arm]['position_m']*1000
                grasp_record['updated_monotonic_ns']=time.monotonic_ns()
                if grasp_phase_changed or now_mono-last_grasp_progress_write>=.2:
                    atomic(output/'grasp_flow_state.json',grasp_record)
                    last_grasp_progress_write=now_mono
            command_ns=time.time_ns()
            if first_command_ns is None:first_command_ns=command_ns
            last_command_ns=command_ns
            result['motion_cycles']+=1
            timing.mark('trajectory_enqueue')
            trajectory.append({'motion_elapsed_s':now_mono-start_mono,'chunk_sequence':sequence,'elapsed_s':elapsed,
                               'chunk_desired':model_desired.tolist(),'transition_weight':transition_weight,
                               'desired':desired.tolist(),'applied':applied.tolist(),'actual':actual.tolist(),
                               'command_velocity':last_command_velocity.tolist(),
                               'control_timing_ms':timing.cycle_snapshot(),
                               'gripper_command':gripper_commands,'gripper_feedback':feedback})
            if stage_hold is not None:trajectory[-1]['arm_stage_hold']=stage_hold.record()
            if return_hold is not None:trajectory[-1]['post_release_arm_hold']=return_hold.record()
            if grasp_flow is not None:
                trajectory[-1]['grasp_flow']=grasp_record
            journal.append(trajectory[-1])
            if arm_sequence is not None and arm_sequence.phase=='returned':
                result['stop_reason']='双臂实测进入示教末段回位区域并稳定；任务结果仍需现场确认'
                break
            timing.mark('feedback_pump')
            pump(max(.001,.02-(time.monotonic()-now_mono)))
        timing.end_cycle();timing.mark('final_feedback')
        if grasp_flow is not None and (grasp_flow.blocks_motion or grasp_flow.phase in ('preclosing','acquiring','await_fresh')):
            raise Refused('本次时长结束时仍在等待稳定夹持或新推理，未完成抓取放行')
        if grasp_flow is not None and grasp_flow.phase=='releasing':
            raise Refused('本次时长结束时夹爪释放执行窗口尚未结束，不继续发送动作')
        if transport_grip is not None and transport_grip.phase=='releasing':
            raise Refused('本次时长结束时右夹爪释放窗口尚未完成，不继续发送动作')
        if transport_grip is not None and transport_grip.phase == 'empty_closing':
            raise Refused('本次时长结束时右爪空爪闭合尚未实测确认，尚未放行交接')
        if transport_grip is not None and (transport_grip.phase=='release_finishing'
                or transport_grip.phase=='released_hold' and not transport_grip.release_completed):
            raise Refused('本次时长结束时右爪仍在实测释放确认中，尚未放行交接')
        if transport_grip is not None and transport_grip.phase=='settling':
            raise Refused('本次时长结束时右爪尚在接触验证中，未确认夹稳')
        if arm_sequence is not None and arm_sequence.pending_handoff_at is not None:
            if arm_sequence.phase=='left_settle':
                raise Refused('本次时长结束时回落交接仍在保持确认中，尚未放行右臂')
            if arm_sequence.phase=='right_final':
                raise Refused('本次时长结束时末段停留仍在保持确认中，尚未确认收尾')
            if arm_sequence.phase=='right_place':
                raise Refused('本次时长结束时放盒交接仍在保持确认中，尚未放行左臂')
            raise Refused('本次时长结束时托盖交接仍在保持确认中，尚未放行右臂')
        if (isinstance(support_hold,GoalSupportArmHold) and transport_grip.active
                and support_hold.phase in ('idle','reaching')):
            raise Refused('本次时长结束时右臂尚未到位并进入静止保持')
        # 计时结束后只读取反馈，不再发送新的运动目标。
        pump(.2);sample_actual()
        result.update(status='timed_limited_execution_completed',passed=True,duration_seconds=args.duration_seconds,
                      final_gripper_feedback=gripper_feedback(arms),
                      first_command_ns=first_command_ns,last_command_ns=last_command_ns,
                      command_span_seconds=0 if first_command_ns is None else (last_command_ns-first_command_ns)/1e9,
                      max_control_dt_ms=max_control_dt*1000,
                      chunk_transition_seconds=transition_seconds,
                      max_chunk_seam_offset_deg=max((row['seam_offset_deg'] for row in accepted_chunks),default=0.),
                      blended_chunk_count=sum(1 for row in accepted_chunks if row['seam_offset_deg']>0),
                      blended_cycles=sum(1 for row in trajectory if row['transition_weight']>0),
                      accepted_chunks=accepted_chunks,accepted_chunk_count=len(accepted_chunks),final_actual=actual_state().tolist(),
                      final_command=limiter.position.tolist(),velocity_limited_cycles=limiter.velocity_limited,
                      excursion_limited_cycles=limiter.excursion_limited,gripper_closed_clipped_cycles=limiter.gripper_closed_clipped,
                      final_actual_joint_delta_deg=np.rad2deg(actual_state()[JOINTS]-current[JOINTS]).tolist())
    except (Exception,KeyboardInterrupt) as exc:
        result.update(status='stopped',passed=False,error=f'{type(exc).__name__}: {exc}')
        result['control_timing']=timing.snapshot()
        if grasp_flow is not None:result['grasp_flow_failure_sample']=failure_sample
        print(json.dumps({'controller_error':result['error']},ensure_ascii=False),flush=True)
    finally:
        if 'control_timing' not in result:result['control_timing']=timing.snapshot()
        result['max_control_dt_ms']=max_control_dt*1000
        result['can_diagnostics']={side:arm.diagnostics() for side,arm in zip(('left','right'),arms)}
        if journal is not None:
            result['trajectory_journal']=journal.close()
            if result['trajectory_journal']['error']:
                result.update(status='stopped',passed=False)
                result['trajectory_log_error']='增量轨迹持久化失败：'+result['trajectory_journal']['error']
                if not result.get('error'):result['error']=result['trajectory_log_error']
        if current is not None and actual_samples:
            samples=np.asarray(actual_samples)
            result['actual_motion']={side:{
                'max_abs_joint_delta_deg':np.rad2deg(np.max(abs(samples[:,offset:offset+6]-current[offset:offset+6]),axis=0)).tolist(),
                'final_joint_delta_deg':np.rad2deg(samples[-1,offset:offset+6]-current[offset:offset+6]).tolist(),
                'max_abs_gripper_delta_mm':float(np.max(abs(samples[:,offset+6]-current[offset+6]))*1000)}
                for side,offset in [('left',0),('right',7)]}
        if right_hold is not None:
            result['right_hold']={'target_state':right_hold.tolist(),
                'joint_unit':'rad','gripper_unit':'m','gripper_command_counts':sorted(right_command_counts),
                'max_commanded_joint_delta_deg':float(np.rad2deg(max(
                    (np.max(abs(np.asarray(row['applied'])[7:13]-right_hold[:6])) for row in trajectory),default=0)))}
        if stage_hold is not None:result['arm_stage_hold']=stage_hold.record()
        if return_hold is not None:result['post_release_arm_hold']=return_hold.record()
        if transport_grip is not None:
            result['transport_grip_final']=transport_grip.record()
        if arm_sequence is not None:
            result['arm_sequence_final']=arm_sequence.record()
            result['sequence_completed']=arm_sequence.phase=='returned'
            if progress:result['progress_final']=progress.record
        if support_hold is not None:
            result['support_hold_final']=support_hold.record()
            if trajectory:
                result['support_hold']['max_commanded_joint_delta_deg']=float(np.rad2deg(max(
                    (np.max(abs(np.asarray(row['applied'])[support_hold.joints]-support_hold.target[support_hold.joints]))
                     for row in trajectory
                     if ((row.get('grasp_flow') or {}).get('support_hold') or {}).get('active')),default=0)))
        result['accepted_chunks']=accepted_chunks
        if grasp_flow is not None:
            result['grasp_flow_final_phase']=grasp_flow.phase
            result['grasp_flow_transitions']=grasp_flow.transitions
            result['held_chunk_sequences']=held_chunks
        result['accepted_chunk_count']=len(accepted_chunks)
        result['rejected_chunks']=rejected_chunks
        result['rejected_chunk_count']=len(rejected_chunks)
        result['command_span_seconds']=0 if first_command_ns is None else (last_command_ns-first_command_ns)/1e9
        result['finished_at_ns']=time.time_ns()
        result['can_error_frames']=sum(arm.errors for arm in arms)
        result['tx_count']={side:dict(arm.tx_count) for side,arm in zip(('left','right'),arms)}
        result['can_frame_journals']={}
        for side,arm in zip(('left','right'),arms):
            try:arm.bus.shutdown()
            except Exception as exc:
                message=f'CAN 关闭失败：{type(exc).__name__}: {exc}'
                result.setdefault('can_shutdown_errors',{})[side]=message
                result.update(status='stopped',passed=False)
                if not result.get('error'):result['error']=message
            if isinstance(arm.log,CanFrameJournal):
                log_result=arm.log.close()
                result['can_frame_journals'][side]=log_result
                if (log_result['error'] or not log_result['writer_finished']
                        or log_result['durable_events']!=log_result['submitted_events']):
                    result['can_log_error']=log_result['error'] or 'CAN 日志尚未完整持久化'
                    if not result.get('error'):
                        result.update(status='stopped',passed=False,error=result['can_log_error'])
                    else:result.update(status='stopped',passed=False)
            else:arm.log.close()
        for lease in leases:lease.release()
        try:
            result['gripper_coordination']=summarize_coordination(trajectory,gripper_control.metadata())
        except Exception as exc:
            result['gripper_coordination']={'error':f'{type(exc).__name__}: {exc}'}
        # 先落结论，再写大体积轨迹；即使轨迹写入被中断也能保留停止原因。
        atomic(output/'result.json',result)
        (output/'trajectory.json').write_text(json.dumps(trajectory,ensure_ascii=False,indent=2)+'\n')
        print(json.dumps({'result_path':str(output/'result.json'),**result},ensure_ascii=False,default=json_scalar),flush=True)
        if gc_was_enabled:gc.enable()
    return 0 if result.get('passed') else 1


if __name__=='__main__':raise SystemExit(main())
