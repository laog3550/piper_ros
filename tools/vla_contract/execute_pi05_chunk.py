#!/usr/bin/env python3
"""预备双从臂 CAN 接口，接收一次新鲜模型动作块，限幅执行后退出。"""
import argparse
from datetime import datetime
import hashlib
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
from pi05_chunk_guard import (Limiter,validate,desired_at,gripper_command_counts,JOINTS,
                             EXECUTION_MODES,execution_actions,validate_execution_packet,
                             model_state_from_can_feedback)


def atomic(path,value):
    temporary=path.with_suffix('.tmp.json')
    temporary.write_text(json.dumps(value,ensure_ascii=False,indent=2)+'\n')
    temporary.replace(path)


class ControlledArm(GripperSession):
    def check(self):
        super().check()
        if self.last_target and any(abs(self.angles[j]-self.last_target[j])>3 for j in self.angles):
            raise Refused('实际关节与最后下发目标的误差超过 3°')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir',type=Path,required=True)
    parser.add_argument('--execution-mode',choices=EXECUTION_MODES,default='bimanual')
    parser.add_argument('--profile',type=Path,default=ROOT/'config/pi05_checkpoint17999_runtime.json')
    add_gripper_arguments(parser)
    args=parser.parse_args()
    gripper_control=gripper_control_from_args(parser,args)
    profile_path=args.profile.resolve()
    if not profile_path.is_relative_to(ROOT):raise ValueError('控制配置超出项目目录')
    profile_bytes=profile_path.read_bytes()
    profile=json.loads(profile_bytes)
    runtime_control_spec(profile,gripper_control)
    expected=profile['checkpoint']
    profile_sha256=hashlib.sha256(profile_bytes).hexdigest()
    output=args.output_dir.resolve()
    if not output.is_relative_to(ROOT) or 'tjp' in str(output):raise ValueError('控制日志目录超出允许范围')
    output.mkdir(parents=True,exist_ok=False)
    leases=[];arms=[];trajectory=[]
    result={'说明':'只执行一个模型动作块；关节目标速度限 3°/s、偏移限 5°，夹爪目标速度限 2 mm/s、偏移限 2 mm。不是完整任务验收。',
            'status':'preparing','motion_cycles':0,'execution_mode':args.execution_mode,
            'gripper_control':gripper_control.metadata()}
    current=None;right_hold=None;right_hold_effort=None;actual_samples=[];right_command_counts=set()
    def pump(seconds):
        deadline=time.monotonic()+seconds
        while time.monotonic()<deadline:
            received=False
            for arm in arms:
                for _ in range(64):
                    frame=arm.bus.recv(timeout=0)
                    if frame is None:break
                    received=True;arm.process(frame)
            if not received:time.sleep(min(.0005,max(0,deadline-time.monotonic())))
    def actual_state():
        values=[]
        for arm in arms:
            arm.check()
            values.extend([*[float(np.deg2rad(arm.angles[j])) for j in range(1,7)],arm.gripper])
        if gripper_control.measured:values.extend(arm.gripper_effort_nm for arm in arms)
        return model_state_from_can_feedback(values)
    def command(state,control_dt=.02):
        gripper_commands=[]
        if right_hold is not None:
            if (not np.array_equal(state[7:13],right_hold[:6])
                    or gripper_command_counts(state[13],1)!=gripper_command_counts(right_hold[6],1)):
                raise Refused('右臂目标偏离本次锁定的保持目标')
        if right_hold_effort is not None and state[15]!=right_hold_effort:
            raise Refused('右夹爪力矩目标偏离本次锁定的保持目标')
        plans=[]
        for index,arm in enumerate(arms):
            offset=index*7
            target={j:float(np.rad2deg(state[offset+j-1])) for j in range(1,7)}
            if arm.last_target and max(abs(target[j]-arm.last_target[j]) for j in target)>.13:
                raise Refused('控制目标增量超过 0.13°')
            for j,value in target.items():
                limit=arm.limits[j]
                if not limit['min_angle_deg']<=value<=limit['max_angle_deg']:raise Refused('目标超出本次读回限位')
            payload,gripper_command=gripper_control.command(state[offset+6],index,
                target_effort_nm=state[14+index] if gripper_control.measured else None,
                actual_effort_nm=arm.gripper_effort_nm,actual_position_m=arm.gripper,status=arm.gripper_status,
                execution_dt=control_dt)
            counts=int.from_bytes(payload[:4],'big',signed=True)
            plans.append((arm,target,payload,counts))
            gripper_commands.append(gripper_command)
        for index,(arm,target,payload,counts) in enumerate(plans):
            arm.target(target)
            arm.send(0x159,payload)
            if index==1:right_command_counts.add(counts)
        return gripper_commands
    def sample_actual():
        value=actual_state();actual_samples.append(value.copy());return value
    try:
        recorder_idle()
        for side in ('left','right'):
            lease=CanWriterLease('can_'+side);lease.acquire();leases.append(lease)
            directory=output/side;directory.mkdir()
            arms.append(ControlledArm('can_'+side,directory))
        pump(1.5)
        for arm in arms:
            arm.check()
            if any(arm.counts[c]<20 for c in CORE_FEEDBACK_CAN_IDS):raise Refused('核心反馈不完整')
            for j in range(1,7):arm.send(0x472,encode_limit_query(j));pump(.035)
            if len(arm.limits)!=6:raise Refused('驱动限位读回不完整')
        token=secrets.token_hex(16)
        atomic(output/'ready.json',{'token':token,'status':'ready','execution_mode':args.execution_mode,
                                   'gripper_control':gripper_control.metadata(),
                                   'state':actual_state().tolist(),'ready_at_ns':time.time_ns()})
        deadline=time.monotonic()+90
        while not (output/'request.json').exists():
            pump(.01);actual_state()
            if time.monotonic()>deadline:raise Refused('等待新鲜模型动作块超时')
        request=json.loads((output/'request.json').read_text())
        if request['token']!=token:raise Refused('动作块不属于本次控制会话')
        if request.get('execution_mode')!=args.execution_mode:raise Refused('动作块执行模式与本控制器不一致')
        actions_path=Path(request['actions_path']).resolve()
        if not actions_path.is_relative_to(output.parent) or 'tjp' in str(actions_path):raise Refused('动作文件路径超出本次会话')
        if hashlib.sha256(actions_path.read_bytes()).hexdigest()!=request['actions_sha256']:raise Refused('动作文件摘要不匹配')
        if request['checkpoint']!=expected:raise Refused('动作块不是指定 checkpoint 的输出')
        if request.get('profile_sha256',profile_sha256)!=profile_sha256:
            raise Refused('推理与控制器的固定配置摘要不一致')
        with np.load(actions_path,allow_pickle=False) as data:
            if str(data['execution_mode'].item())!=args.execution_mode:raise Refused('动作文件中的执行模式不一致')
            actions,state=validate_execution_packet(data['raw_actions'],data['actions'],data['observed_state'],args.execution_mode)
        current=actual_state()
        if current.shape!=state.shape:
            raise Refused('模型动作维度与夹爪控制模式不一致；16维实测力矩模型须显式启用反馈控制')
        if np.max(abs(current[JOINTS]-state[JOINTS]))>np.deg2rad(1):raise Refused('推理后实测状态已偏离观测超过 1°')
        now=time.time_ns()
        if not 0<=now-request['oldest_source_timestamp_ns']<=400_000_000:raise Refused('模型动作交接时原始观测超过 400 ms')
        if not 0<=now-request['inference_finished_ns']<=150_000_000:raise Refused('模型输出交接超过 150 ms')
        reference=request['reference_timestamp_ns'];elapsed=(now-reference)/1e9
        if not 0<=elapsed<1.6:raise Refused('模型动作块已过期')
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
        limiter=Limiter(current)
        configure_gripper_execution(gripper_control,current,speed_limit_mm_s=2.,excursion_mm=2.,
            execution_mode=args.execution_mode)
        result.update(status='executing',checkpoint=expected,input_state=observed_state.tolist(),
                      interpolation_state=state.tolist(),initial_actual=current.tolist(),
                      effective_first_action=actions[0].tolist(),effective_max_joint_delta_deg=float(np.rad2deg(np.max(abs(actions[:,JOINTS]-state[JOINTS])))),
                      start_elapsed_s=elapsed,expired_action_points_at_start=int(elapsed/.1),source_age_at_start_ms=(now-request['oldest_source_timestamp_ns'])/1e6)
        start_mono=time.monotonic();clock_offset=time.time()-start_mono;last_cycle=start_mono-.02
        while True:
            now_mono=time.monotonic();now_ns=time.time_ns();elapsed=(now_ns-reference)/1e9
            if elapsed>=1.6:break
            if abs(time.time()-now_mono-clock_offset)>.02:raise Refused('执行期间系统时钟跳变')
            dt=now_mono-last_cycle
            if dt>.08:raise Refused('执行调度停顿超过 80 ms')
            last_cycle=now_mono
            actual=sample_actual()
            feedback=gripper_feedback(arms)
            desired=desired_at(actions,state,elapsed)
            applied=limiter.step(desired,min(.04,max(.001,dt)))
            gripper_commands=command(applied,min(.04,max(.001,dt)))
            result['motion_cycles']+=1
            trajectory.append({'elapsed_s':elapsed,'desired':desired.tolist(),'applied':applied.tolist(),'actual':actual.tolist(),
                               'gripper_command':gripper_commands,'gripper_feedback':feedback})
            pump(max(.001,.02-(time.monotonic()-now_mono)))
        # 只保持最后一个已经执行的限幅目标，不继续执行过期预测。
        until=time.monotonic()+.5
        while time.monotonic()<until:
            command(limiter.position);pump(.02);sample_actual()
        result.update(status='single_limited_chunk_executed',passed=True,final_actual=actual_state().tolist(),
                      final_gripper_feedback=gripper_feedback(arms),
                      final_command=limiter.position.tolist(),velocity_limited_cycles=limiter.velocity_limited,
                      excursion_limited_cycles=limiter.excursion_limited,gripper_closed_clipped_cycles=limiter.gripper_closed_clipped,
                      final_actual_joint_delta_deg=np.rad2deg(actual_state()[JOINTS]-current[JOINTS]).tolist())
    except (Exception,KeyboardInterrupt) as exc:
        result.update(status='stopped',passed=False,error=f'{type(exc).__name__}: {exc}')
    finally:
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
        result['finished_at_ns']=time.time_ns()
        result['can_error_frames']=sum(arm.errors for arm in arms)
        result['tx_count']={side:dict(arm.tx_count) for side,arm in zip(('left','right'),arms)}
        for arm in arms:arm.bus.shutdown();arm.log.close()
        for lease in leases:lease.release()
        (output/'trajectory.json').write_text(json.dumps(trajectory,ensure_ascii=False,indent=2)+'\n')
        atomic(output/'result.json',result)
        print(json.dumps({'result_path':str(output/'result.json'),**result},ensure_ascii=False),flush=True)
    return 0 if result.get('passed') else 1


if __name__=='__main__':raise SystemExit(main())
