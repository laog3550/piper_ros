#!/usr/bin/env python3
"""持续接收新鲜模型动作块，按指定时长执行限幅闭环测试。"""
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
from piper_can_session import Session,Refused,recorder_idle
from piper.piper_can_writer import CanWriterLease
from piper.piper_feedback import CORE_FEEDBACK_CAN_IDS,encode_limit_query,decode_gripper
from pi05_chunk_guard import (Limiter,validate,desired_at,transition_target,gripper_command_counts,JOINTS,
                             EXECUTION_MODES,execution_actions,validate_execution_packet)
from pi05_timed_guard import DEFAULT,load_guard,effective_limits,validate_packet,state_deviation_limit_deg


def atomic(path,value):
    temporary=path.with_suffix('.tmp.json')
    temporary.write_text(json.dumps(value,ensure_ascii=False,indent=2)+'\n')
    temporary.replace(path)


class ControlledArm(Session):
    def __init__(self,port,directory):
        super().__init__(port,directory)
        self.gripper=None
        self.gripper_seen=0
        self.tracking_deviation_deg=3.
    def process(self,frame):
        super().process(frame)
        grip=decode_gripper(frame.arbitration_id,frame.data)
        if grip is not None:
            self.gripper=grip;self.gripper_seen=time.monotonic()-max(0.0,time.time()-frame.timestamp)
    def check(self):
        super().check()
        if self.gripper is None or time.monotonic()-self.gripper_seen>.08:
            raise Refused('夹爪反馈过期或缺失')
        if self.last_target and any(abs(self.angles[j]-self.last_target[j])>self.tracking_deviation_deg for j in self.angles):
            raise Refused(f'实际关节与最后下发目标的误差超过 {self.tracking_deviation_deg:g}°')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir',type=Path,required=True)
    parser.add_argument('--duration-seconds',type=float,default=10)
    parser.add_argument('--guard-profile',type=Path,default=DEFAULT)
    parser.add_argument('--execution-mode',choices=EXECUTION_MODES,default='bimanual')
    parser.add_argument('--profile',type=Path,default=ROOT/'config/pi05_checkpoint17999_runtime.json')
    args=parser.parse_args()
    if not np.isfinite(args.duration_seconds) or args.duration_seconds<.1:
        parser.error('连续运动时长须为不小于 0.1 秒的有限数值')
    guard,guard_sha=load_guard(args.guard_profile)
    profile_path=args.profile.resolve()
    if not profile_path.is_relative_to(ROOT):raise ValueError('控制配置超出项目目录')
    profile_bytes=profile_path.read_bytes()
    expected=json.loads(profile_bytes)['checkpoint']
    profile_sha256=hashlib.sha256(profile_bytes).hexdigest()
    output=args.output_dir.resolve()
    if not output.is_relative_to(ROOT) or 'tjp' in str(output):raise ValueError('控制日志目录超出允许范围')
    output.mkdir(parents=True,exist_ok=False)
    leases=[];arms=[];trajectory=[]
    result={'说明':'最多执行指定秒数，按固定门禁配置进行驱动限位投影和整次测试限幅。不是完整任务验收。',
            'status':'preparing','motion_cycles':0,'execution_mode':args.execution_mode,'guard':guard,'guard_sha256':guard_sha}
    current=None;right_hold=None;actual_samples=[];right_command_counts=set()
    accepted_chunks=[];first_command_ns=None;last_command_ns=None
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
        return np.asarray(values,dtype=float)
    def command(state):
        if right_hold is not None:
            if (not np.array_equal(state[7:13],right_hold[:6])
                    or gripper_command_counts(state[13],1)!=gripper_command_counts(right_hold[6],1)):
                raise Refused('右臂目标偏离本次锁定的保持目标')
        for index,arm in enumerate(arms):
            offset=index*7
            target={j:float(np.rad2deg(state[offset+j-1])) for j in range(1,7)}
            if arm.last_target and max(abs(target[j]-arm.last_target[j]) for j in target)>guard['joint_velocity_deg_s']*.04+.01:
                raise Refused('控制目标增量超过本次速度配置的周期上限')
            for j,value in target.items():
                limit=arm.limits[j]
                if not limit['min_angle_deg']<=value<=limit['max_angle_deg']:raise Refused('目标超出本次读回限位')
            arm.target(target)
            counts=gripper_command_counts(state[offset+6],index)
            arm.send(0x159,counts.to_bytes(4,'big',signed=True)+(500).to_bytes(2,'big')+bytes((1,0)))
            if index==1:right_command_counts.add(counts)
    def sample_actual():
        value=actual_state();actual_samples.append(value.copy());return value
    try:
        recorder_idle()
        for side in ('left','right'):
            lease=CanWriterLease('can_'+side);lease.acquire();leases.append(lease)
            directory=output/side;directory.mkdir()
            arms.append(ControlledArm('can_'+side,directory))
            arms[-1].tracking_deviation_deg=guard.get('tracking_deviation_deg',3.)
            arms[-1].limit_tolerance_deg=guard.get('feedback_limit_tolerance_deg',0.)
        pump(1.5)
        for arm in arms:
            arm.check()
            if any(arm.counts[c]<20 for c in CORE_FEEDBACK_CAN_IDS):raise Refused('核心反馈不完整')
            for j in range(1,7):arm.send(0x472,encode_limit_query(j));pump(.035)
            if len(arm.limits)!=6:raise Refused('驱动限位读回不完整')
        lower,upper=effective_limits(
            [np.deg2rad(a.limits[j]['min_angle_deg']) for a in arms for j in range(1,7)],
            [np.deg2rad(a.limits[j]['max_angle_deg']) for a in arms for j in range(1,7)])
        token=secrets.token_hex(16)
        atomic(output/'ready.json',{'token':token,'status':'ready','execution_mode':args.execution_mode,
                                   'state':actual_state().tolist(),'ready_at_ns':time.time_ns(),
                                   'joint_lower_rad':lower.tolist(),'joint_upper_rad':upper.tolist(),'guard_sha256':guard_sha})
        deadline=time.monotonic()+90
        while not (output/'request.json').exists():
            pump(.01);actual_state()
            if time.monotonic()>deadline:raise Refused('等待新鲜模型动作块超时')
        def source_age_ms(request):
            oldest=request.get('oldest_source_monotonic_ns')
            if oldest is not None:return (time.monotonic_ns()-oldest)/1e6
            return (time.time_ns()-request['oldest_source_timestamp_ns'])/1e6
        def read_packet(last_sequence):
            request=json.loads((output/'request.json').read_text())
            sequence=request['sequence']
            if not isinstance(sequence,int) or sequence!=last_sequence+1:raise Refused('动作块序号不连续或重复')
            if request['token']!=token:raise Refused('动作块不属于本次控制会话')
            if request.get('execution_mode')!=args.execution_mode:raise Refused('动作块执行模式与本控制器不一致')
            actions_path=Path(request['actions_path']).resolve()
            if not actions_path.is_relative_to(output.parent) or 'tjp' in str(actions_path):raise Refused('动作文件路径超出本次会话')
            if hashlib.sha256(actions_path.read_bytes()).hexdigest()!=request['actions_sha256']:raise Refused('动作文件摘要不匹配')
            if request['checkpoint']!=expected:raise Refused('动作块不是指定 checkpoint 的输出')
            if request.get('profile_sha256',profile_sha256)!=profile_sha256:
                raise Refused('推理与控制器的固定配置摘要不一致')
            if request.get('guard_sha256')!=guard_sha:raise Refused('推理与执行器门禁配置不一致')
            with np.load(actions_path,allow_pickle=False) as data:
                if str(data['execution_mode'].item())!=args.execution_mode:raise Refused('动作文件中的执行模式不一致')
                actions,state,projections=validate_packet(data['raw_actions'],data['actions'],data['observed_state'],
                    lower,upper,guard['projection_margin_deg'],args.execution_mode,
                    gripper_margin_mm=guard.get('gripper_projection_margin_mm'))
            current=actual_state()
            now=time.time_ns();now_monotonic=time.monotonic_ns()
            oldest_monotonic=request.get('oldest_source_monotonic_ns')
            source_age_ns=now_monotonic-oldest_monotonic if oldest_monotonic is not None else now-request['oldest_source_timestamp_ns']
            if not 0<=source_age_ns<=400_000_000:raise Refused('模型动作交接时原始观测超过 400 ms')
            deviation_limit=state_deviation_limit_deg(guard,source_age_ns/1e9)
            if np.max(abs(current[JOINTS]-state[JOINTS]))>np.deg2rad(deviation_limit):raise Refused('推理后实测状态偏差超过本次门禁配置')
            finished_monotonic=request.get('inference_finished_monotonic_ns')
            output_age_ns=now_monotonic-finished_monotonic if finished_monotonic is not None else now-request['inference_finished_ns']
            if not 0<=output_age_ns<=150_000_000:raise Refused('模型输出交接超过 150 ms')
            reference_monotonic=request.get('reference_monotonic_ns')
            if reference_monotonic is not None:
                elapsed=(now_monotonic-reference_monotonic)/1e9
            else:
                elapsed=(now-request['reference_timestamp_ns'])/1e9
                reference_monotonic=now_monotonic-round(elapsed*1e9)
            if not 0<=elapsed<1.6:raise Refused('模型动作块已过期')
            request['projection_count']=len(projections)
            return request,actions,state,current,reference_monotonic,elapsed,sequence
        request,actions,state,current,reference,elapsed,sequence=read_packet(-1)
        observed_state=state.copy()
        # 保持目标由执行器在此刻独立锁定，不能由模型指定，也不随后续反馈刷新。
        if args.execution_mode=='left_hold_right':
            right_hold=current[7:14].copy()
            actions=execution_actions(actions,current,args.execution_mode)
            state=state.copy();state[7:14]=right_hold
            validate(actions,state)
        actual_samples.append(current.copy())
        limiter=Limiter(current,**{k:guard[k] for k in ['joint_velocity_deg_s','joint_excursion_deg','gripper_velocity_mm_s','gripper_excursion_mm']},
                        limit_margin_deg=guard.get('command_limit_margin_deg',0.))
        # 跨动作块过渡只在配置提供时启用；offset 从当前下发位置指向新块当前时刻目标。
        transition_seconds=guard.get('chunk_transition_seconds',0.)
        blend_offset=None;blend_started=None
        if transition_seconds>0:
            blend_offset=limiter.position-desired_at(actions,state,elapsed)
            blend_started=time.monotonic()
        result.update(status='executing',checkpoint=expected,input_state=observed_state.tolist(),
                      interpolation_state=state.tolist(),initial_actual=current.tolist(),chunk_transition_seconds=transition_seconds,
                      initial_seam_offset_deg=0. if blend_offset is None else float(np.rad2deg(np.max(abs(blend_offset[JOINTS])))),
                      effective_first_action=actions[0].tolist(),effective_max_joint_delta_deg=float(np.rad2deg(np.max(abs(actions[:,JOINTS]-state[JOINTS])))),
                      start_elapsed_s=elapsed,expired_action_points_at_start=int(elapsed/.1),source_age_at_start_ms=source_age_ms(request))
        atomic(output/'accepted.json',{'sequence':sequence})
        accepted_chunks=[{'sequence':sequence,'source_age_ms':result['source_age_at_start_ms'],'projection_count':request['projection_count'],'seam_offset_deg':0.0}]
        start_mono=time.monotonic();last_cycle=start_mono-.02
        atomic(output/'started.json',{'started_monotonic':start_mono,'deadline_monotonic':start_mono+args.duration_seconds,'duration_seconds':args.duration_seconds})
        first_command_ns=None;last_command_ns=None;max_control_dt=0.
        while True:
            now_mono=time.monotonic();elapsed=(time.monotonic_ns()-reference)/1e9
            if now_mono-start_mono>=args.duration_seconds:break
            incoming=json.loads((output/'request.json').read_text())
            if incoming['sequence']<sequence:raise Refused('收到回退的动作块序号')
            if incoming['sequence']>sequence:
                request,new_actions,new_state,feedback,reference,elapsed,sequence=read_packet(sequence)
                if right_hold is not None:
                    new_actions=execution_actions(new_actions,np.r_[new_state[:7],right_hold],args.execution_mode)
                    new_state=new_state.copy();new_state[7:14]=right_hold
                actions,state=new_actions,new_state
                seam_offset_deg=0.
                if transition_seconds>0:
                    blend_offset=limiter.position-desired_at(actions,state,elapsed)
                    blend_started=time.monotonic()
                    seam_offset_deg=float(np.rad2deg(np.max(abs(blend_offset[JOINTS]))))
                accepted_chunks.append({'sequence':sequence,'source_age_ms':source_age_ms(request),'projection_count':request['projection_count'],'seam_offset_deg':seam_offset_deg})
                atomic(output/'accepted.json',{'sequence':sequence})
            elapsed=(time.monotonic_ns()-reference)/1e9
            if not 0<=elapsed<1.6:raise Refused('连续测试未及时收到新鲜动作块')
            dt=now_mono-last_cycle
            max_control_dt=max(max_control_dt,dt)
            if dt>.25:raise Refused('执行调度停顿超过 250 ms')
            last_cycle=now_mono
            actual=sample_actual()
            if np.max(abs(actual[JOINTS]-current[JOINTS]))>np.deg2rad(guard['joint_excursion_deg']+1):
                raise Refused('实际关节偏移超过本次测试范围')
            model_desired=desired_at(actions,state,elapsed)
            transition_weight=0.;desired=model_desired
            if blend_offset is not None:
                progress=min(1.,max(0.,(now_mono-blend_started)/transition_seconds))
                if progress>=1:
                    blend_offset=None
                else:
                    transition_weight=float((1-progress)**2)
                    desired=transition_target(model_desired,blend_offset,progress)
            applied=limiter.step(desired,min(.04,max(.001,dt)))
            command(applied)
            command_ns=time.time_ns()
            if first_command_ns is None:first_command_ns=command_ns
            last_command_ns=command_ns
            result['motion_cycles']+=1
            trajectory.append({'motion_elapsed_s':now_mono-start_mono,'chunk_sequence':sequence,'elapsed_s':elapsed,
                               'chunk_desired':model_desired.tolist(),'transition_weight':transition_weight,
                               'desired':desired.tolist(),'applied':applied.tolist(),'actual':actual.tolist()})
            pump(max(.001,.02-(time.monotonic()-now_mono)))
        # 计时结束后只读取反馈，不再发送新的运动目标。
        pump(.2);sample_actual()
        result.update(status='timed_limited_execution_completed',passed=True,duration_seconds=args.duration_seconds,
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
        print(json.dumps({'controller_error':result['error']},ensure_ascii=False),flush=True)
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
        result['accepted_chunks']=accepted_chunks
        result['accepted_chunk_count']=len(accepted_chunks)
        result['command_span_seconds']=0 if first_command_ns is None else (last_command_ns-first_command_ns)/1e9
        result['finished_at_ns']=time.time_ns()
        result['can_error_frames']=sum(arm.errors for arm in arms)
        result['tx_count']={side:dict(arm.tx_count) for side,arm in zip(('left','right'),arms)}
        for arm in arms:arm.bus.shutdown();arm.log.close()
        for lease in leases:lease.release()
        # 先落结论，再写大体积轨迹；即使轨迹写入被中断也能保留停止原因。
        atomic(output/'result.json',result)
        (output/'trajectory.json').write_text(json.dumps(trajectory,ensure_ascii=False,indent=2)+'\n')
        print(json.dumps({'result_path':str(output/'result.json'),**result},ensure_ascii=False),flush=True)
    return 0 if result.get('passed') else 1


if __name__=='__main__':raise SystemExit(main())
