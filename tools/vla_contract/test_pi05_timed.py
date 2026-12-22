"""不连接硬件，验证连续动作时长、跨块限幅和观测中断拒绝。"""
from collections import Counter
import hashlib,io,json
from pathlib import Path
import sys,tempfile,unittest
from unittest.mock import patch
import numpy as np
import execute_pi05_timed as controller
from pi05_chunk_guard import JOINTS,GRIPPERS,LOWER,UPPER,RAW_CLOSED,model_state_from_can_feedback,gripper_command_counts
from pi05_timed_guard import project,load_guard
from pi05_pregrasp_motion import flange_transform,heights

class TimedTests(unittest.TestCase):
    def run_case(self,refresh=True,stale_first=False,negative_gripper=False,alternate=False,duration=10.,monotonic_request=False,gripper_effort=None,measured=False,initial_openings=(0.,0.),model_effort_targets=None,joint5_at_limit=False,joint5_driver_upper=(70.,70.),stale_refresh=None,contact=False,grasp=False,grasp_no_force=False,grasp_stale_resume=False,execution_mode='bimanual',grasp_release=False,grasp_closing_intent=False,grasp_retain_latched=False,grasp_holding_request=None,grasp_release_commit=0.,grasp_release_confirm=None,grasp_release_rebound=False,refresh_seconds=.3,grasp_parallel=False,bad_kinematics=False,stage_hold=False,return_hold_config=None,return_hold_resume=False,interpolation_override=None,can_failure_after_cycles=None,async_can_log=False,support_hold=False,support_release_after=None,transport_grip=False,transport_release_after=None,support_goal=False,support_goal_resume_after=None,arm_sequence_config=None,transport_acquisition=False,late_left_handoff=False,post_final_jitter=False,lid_offset_late_handoff=False,post_release_boundary_noise=False,natural_placement=False,empty_close_fault=None,transport_contraction=None,near_term_open=False,progress_case=None):
        arms=[];sequence=-1;next_refresh=None;output=None;token=None;guard_sha=None;flow_sha=None
        grasp_progress=[]
        guard,_=load_guard()
        original_atomic=controller.atomic
        return_locked_since=None;return_resume_started=False;return_pose=None
        box_started_at=None;box_locked_since=None;box_releasing=False;wide_since=None
        if return_hold_config is not None:
            from pi05_motion_handoff import load_return_wait_config
            region=load_return_wait_config({'side':'left','site_id':'test_return_hold',
                                           'post_release_return_hold':return_hold_config})
            return_pose=(region['lower']+region['upper'])/2
        class Clock:
            elapsed=0.
            def monotonic(self):return self.elapsed
            def time(self):return 1_800_000_000+self.elapsed
            def time_ns(self):return 1_800_000_000_000_000_000+round(self.elapsed*1e9)
            def monotonic_ns(self):return round(self.elapsed*1e9)
            def sleep(self,seconds):
                nonlocal next_refresh
                self.elapsed+=max(seconds,.00001)
                if refresh and next_refresh is not None and self.elapsed>=next_refresh:
                    packet();next_refresh=self.elapsed+refresh_seconds
        clock=Clock()
        class Bus:
            def recv(self,timeout=0):return None
            def shutdown(self):pass
        class Arm:
            def __init__(self,port,directory):
                self.index=0 if port=='can_left' else 1;self.bus=Bus();self.log=io.StringIO()
                if async_can_log:
                    self.log.close();self.log=controller.CanFrameJournal(directory/'frames.jsonl')
                self.angles={j:0. for j in range(1,7)};self.gripper=initial_openings[self.index]
                self.gripper_effort_nm=-.25;self.gripper_status=0x40
                if transport_acquisition:self.gripper_seen=clock.elapsed
                self.last_target=None;self.frames=[];self.errors=0;self.limits={};self.tx_count=Counter();self.last_rejected_frame=None
                self.counts=Counter({cid:100 for cid in controller.CORE_FEEDBACK_CAN_IDS});arms.append(self)
            def check(self):
                if progress_case:self.gripper_seen=clock.elapsed-.001
            def get_end_pose(self):
                pose=np.r_[flange_transform(np.deg2rad([self.angles[j] for j in range(1,7)]))[:3,3],0.,0.,0.]
                if bad_kinematics or empty_close_fault=='kinematics' and self.index==1:pose[0]+=5.
                return pose
            def process(self,frame):raise AssertionError('测试不读取真实 CAN')
            def receive(self,timeout=0):
                if (self.index==0 and can_failure_after_cycles is not None
                        and self.tx_count['0x151']>=can_failure_after_cycles):
                    clock.elapsed+=.083
                    self.last_rejected_frame={'id':0x2A5,'source_age_ms':83.,'poll_gap_ms':83.,'data':'00'*8}
                    raise controller.Refused('原始 CAN 帧时间无效或过期：0.083s（can_left，CAN ID=0x2A5）')
                return False
            def diagnostics(self):return {'port':('can_left','can_right')[self.index],
                'received_frames':0,'last_rejected_frame':self.last_rejected_frame}
            def send(self,cid,payload):
                if async_can_log:self.log.append({'direction':'tx','id':cid,'data':bytes(payload).hex()})
                self.frames.append((cid,bytes(payload)));self.tx_count[f'0x{cid:03X}']+=1
                if cid==0x472:
                    j=payload[0];self.limits[j]={'min_angle_deg':float(np.rad2deg(LOWER[j-1])),
                        'max_angle_deg':joint5_driver_upper[self.index] if j==5 else float(np.rad2deg(UPPER[j-1]))}
                if cid==0x159:
                    goal=int.from_bytes(payload[:4],'big',signed=True)*1e-6
                    self.gripper=max(.0441,goal) if grasp and self.index==0 else goal
                    if grasp and self.index==0:
                        self.gripper_effort_nm=0. if grasp_no_force else -max(0.,(.0441-goal)*1000*.8)
                    if progress_case=='left_stuck' and self.index==0 and goal>.055:
                        self.gripper=.0441;self.gripper_effort_nm=-.35
                    if transport_acquisition:self.gripper_seen=clock.elapsed
                    if transport_grip and self.index==1:
                        self.gripper=max(.010,goal)
                        if progress_case=='right_stuck':self.gripper=.0047
                        self.gripper_effort_nm=-.4 if goal<=.010 else .1
                        if transport_acquisition and not transport_contraction and goal<=.010:
                            status_path=output/'grasp_flow_state.json'
                            status=json.loads(status_path.read_text()) if status_path.exists() else {}
                            if status.get('transport_grip',{}).get('phase') not in ('settling','holding'):
                                self.gripper=.010 if self.tx_count['0x159']%2 else .0106
                        if arm_sequence_config is not None:
                            status_path=output/'grasp_flow_state.json'
                            status=json.loads(status_path.read_text()) if status_path.exists() else {}
                            released=any(e['from'] in ('releasing','release_finishing') and e['to'] in ('await_open','release_finishing','released_hold')
                                for e in status.get('transport_grip',{}).get('transitions',[]))
                            if status.get('arm_sequence',{}).get('phase') in ('right_place','left_settle') and released:
                                self.gripper=goal;self.gripper_effort_nm=.1 if goal>.010 else -.05
                                if natural_placement and status.get('transport_grip',{}).get('phase')=='empty_closing':
                                    if empty_close_fault=='contact':self.gripper=.01;self.gripper_effort_nm=-.3
                                    elif empty_close_fault=='stall':self.gripper=.006;self.gripper_effort_nm=-.05
                                if late_left_handoff and goal<.002:
                                    self.gripper_effort_nm=-.3 if self.tx_count['0x159']%2 else .3
                                if post_release_boundary_noise and goal<.002:
                                    self.gripper=.002;self.gripper_effort_nm=-.25
                                elif post_release_boundary_noise and goal>.010:
                                    self.gripper_effort_nm=.305
                            grip=status.get('transport_grip',{})
                            if (transport_contraction and grip.get('phase')=='holding'
                                    and clock.elapsed-grip.get('locked_at_monotonic',clock.elapsed)>=.3):
                                self.gripper=.007
                                self.gripper_effort_nm=0. if transport_contraction=='loss' else -.4
            def target(self,values):
                controller.Session.target(self,values);self.angles.update(values)
                if progress_case=='unstable' and self.index==1:
                    status=output/'grasp_flow_state.json'
                    if status.exists() and json.loads(status.read_text()).get('arm_sequence',{}).get('phase')=='right_lift':
                        self.angles[1]=values[1]+(1.4 if self.tx_count['0x159']%2 else -1.4)
                if post_release_boundary_noise and self.index==1:
                    path=output/'grasp_flow_state.json'
                    status=json.loads(path.read_text()) if path.exists() else {}
                    stage=status.get('arm_sequence',{})
                    if stage.get('phase')=='right_place' and not stage.get('handoff_pending'):
                        self.angles[6]=values[6]-2.5
                if empty_close_fault=='clearance' and self.index==1:
                    path=output/'grasp_flow_state.json'
                    status=json.loads(path.read_text()) if path.exists() else {}
                    if (status.get('transport_grip',{}).get('phase')=='empty_closing'
                            and status.get('arm_sequence',{}).get('phase')=='right_place'):
                        self.angles[1]=values[1]-15.
        class Lease:
            def __init__(self,port):pass
            def acquire(self):pass
            def release(self):pass
        def packet():
            nonlocal sequence,return_locked_since,return_resume_started,box_started_at,box_locked_since,box_releasing
            nonlocal wide_since,refresh_seconds
            sequence+=1
            state=np.concatenate([np.r_[np.deg2rad(list(a.angles.values())),a.gripper] for a in arms])
            if measured:state=np.r_[state,[-.25,-.25]]
            if grasp:state[14:]=[a.gripper_effort_nm for a in arms]
            state=model_state_from_can_feedback(state)
            actions=np.tile(state,(16,1));actions[:,[1,8]]=.5
            if model_effort_targets is not None:actions[:,14:]=model_effort_targets
            if grasp:
                actions[:,6]=(.048 if sequence==0 else .0441)+RAW_CLOSED[0]
                if grasp_closing_intent:actions[:,6]=(.052 if sequence==0 else .047)+RAW_CLOSED[0]
                flow_status=output/'grasp_flow_state.json'
                if flow_status.exists() and json.loads(flow_status.read_text())['phase'] in ('acquiring','await_fresh'):
                    actions[:,0]=.8
                if grasp_parallel and flow_status.exists() and json.loads(flow_status.read_text())['phase'] in ('preclosing','acquiring','await_fresh'):
                    actions[:,0]=.8;actions[:,4]=-.4
                if (grasp_holding_request is not None and flow_status.exists()
                        and json.loads(flow_status.read_text())['phase']=='holding'):
                    actions[:,14]=grasp_holding_request
                if grasp_release and flow_status.exists() and json.loads(flow_status.read_text())['phase'] in ('holding','releasing','released'):
                    actions[:,6]=.060+RAW_CLOSED[0];actions[:,14]=0.
                    if grasp_release_rebound and json.loads(flow_status.read_text())['phase'] in ('releasing','released'):
                        actions[:,6]=.0442+RAW_CLOSED[0];actions[:,14]=-.3
                        actions[:,1]=.7;actions[:,8]=.6
            if joint5_at_limit:actions[:,[4,11]]=np.deg2rad(70.)
            if not measured:actions[:,GRIPPERS]=.08
            if alternate:actions[:,[0,7]]=.4 if sequence%2==0 else -.4
            if stage_hold:
                actions[:,7]=.1 if sequence%2 else -.1
                actions[:,8]=.4;actions[:,13]=.03+RAW_CLOSED[1];actions[:,15]=-.35
            if support_hold:
                # 左臂持续给出大位移意图，右夹爪保持稳定接触；右臂目标保持不变。
                actions[:,0]=.5 if sequence%2 else -.5
                actions[:,7:13]=state[7:13]
                actions[:,13]=state[13]
                actions[:,15]=-.25
                if support_release_after is not None and clock.elapsed>=support_release_after:
                    actions[:,7]=state[7]+.3
            if transport_grip:
                progress=json.loads(flow_status.read_text()) if flow_status.exists() else {}
                if progress_case=='near_close':
                    refresh_seconds=.14 if progress.get('arm_sequence',{}).get('phase')=='right_lift' else .3
                if progress.get('phase')=='released' and box_started_at is None:box_started_at=clock.elapsed
                ready_to_close=box_started_at is not None and clock.elapsed-box_started_at>=.5
                carrying=progress.get('transport_grip',{}).get('active',False)
                if carrying and box_locked_since is None:box_locked_since=clock.elapsed
                if (transport_release_after is not None and box_locked_since is not None
                        and clock.elapsed-box_locked_since>=transport_release_after):box_releasing=True
                opening=(.030 if box_releasing else (.018 if sequence%2 else .004) if carrying
                         else .009 if ready_to_close else .040)
                if progress_case and progress.get('arm_sequence',{}).get('phase')=='right_lift' and not carrying:
                    if progress_case=='wide_adjust':
                        if wide_since is None:wide_since=clock.elapsed
                        if clock.elapsed-wide_since<.65:
                            opening=.099;ready_to_close=False
                        elif clock.elapsed-wide_since<3.3:
                            opening=.072;ready_to_close=True
                    elif not progress.get('right_approach_gate',{}).get('preopened'):
                        opening=.070;ready_to_close=False
                if transport_contraction and ready_to_close and not carrying and not box_releasing:opening=.004
                actions[:,13]=opening+RAW_CLOSED[1]
                actions[:,15]=.1 if box_releasing or not ready_to_close or (carrying and sequence%2) else -.4
                if (progress_case=='near_close' and not carrying
                        and progress.get('arm_sequence',{}).get('phase')=='right_lift'
                        and progress.get('right_approach_gate',{}).get('preopened')
                        and not progress['right_approach_gate']['released']):
                    # 模拟模型在开口被保持时反复从中间开口起步，后两点明确预测闭合。
                    actions[:2,13]=.038+RAW_CLOSED[1]
                    actions[2:,13]=.009+RAW_CLOSED[1]
                    actions[:,15]=-.4
                if not support_hold:actions[:,7]=state[7]+.015
            if support_goal:
                # 近端预测不断被噪声刷新，远端预测则是稳定停留平台。
                actions[:,7]=.28 if sequence%2 else .32
                actions[4:,7]=.5  # 第5个动作点位于0.5秒，之后均为停留平台。
                if (support_goal_resume_after is not None and box_locked_since is not None
                        and clock.elapsed-box_locked_since>=support_goal_resume_after):actions[:,7]=.9
            if return_pose is not None and flow_status.exists():
                progress=json.loads(flow_status.read_text())
                if progress['phase']=='released':
                    actions[:,:6]=return_pose+(.005 if sequence%2 else -.005)
                    if progress.get('return_hold_phase')=='holding':
                        if return_locked_since is None:return_locked_since=clock.elapsed
                        actions[:,6]=.065+RAW_CLOSED[0]  # 等待时夹爪仍能按模型动作。
                        if return_hold_resume and clock.elapsed-return_locked_since>.6:return_resume_started=True
                    if return_resume_started:actions[:,0]=return_pose[0]+.3
            if arm_sequence_config is not None and flow_status.exists():
                progress=json.loads(flow_status.read_text())
                stage=progress.get('arm_sequence',{}).get('phase','left_banana')
                if stage!='left_banana':
                    actions[:,:6]=.2 if sequence%2 else -.2
                    actions[:,7:13]=.2 if sequence%2 else -.2
                    actions[:,6]=(.015 if sequence%2 else .075)+RAW_CLOSED[0]
                    active={'left_retract':(0,.2),'right_lift':(1,.4),
                            'left_lid':(0,.7),'right_place':(1,.9),'left_settle':(0,1.),'right_final':(1,1.1)}.get(stage)
                    if active:
                        arm,goal=active
                        actions[:,arm*7:arm*7+6]=0.
                        noise=.035 if stage in ('left_retract','right_lift') else .01
                        if progress_case and stage=='right_lift' and progress_case!='unstable':noise=.001
                        actions[:,arm*7]=goal+(noise if sequence%2 else -noise)
                        if post_final_jitter and stage in ('left_settle','right_final'):
                            offset=np.deg2rad(7.8 if sequence%2 else 8.2)
                            actions[:,arm*7]=goal+(offset if stage=='left_settle' else -offset)
                        next_goal={'left_lid':.9,'right_place':1.,'left_settle':1.1}.get(stage)
                        if next_goal is not None:
                            actions[:,(1-arm)*7:(1-arm)*7+6]=0.
                            actions[:,(1-arm)*7]=next_goal
                        if stage=='left_lid' and lid_offset_late_handoff:
                            actions[:,0]=goal+np.deg2rad(7.8 if sequence%2 else 8.2)
                            actions[:6,7:13]=state[7:13]
                            actions[:6,7]=state[7]+np.deg2rad(4.)
                        if stage=='right_place' and late_left_handoff:
                            actions[:6,:6]=state[:6]
                            actions[:6,0]=state[0]+np.deg2rad(4.)
                            if progress.get('transport_grip',{}).get('release_opening_observed'):
                                actions[:,13]=.0008+RAW_CLOSED[1];actions[:,15]=-.3
                        if stage=='right_place' and post_release_boundary_noise:
                            actions[:,12]=np.deg2rad(1. if sequence%2 else -1.)
                            if progress.get('transport_grip',{}).get('release_opening_observed'):
                                actions[:,13]=.0007+RAW_CLOSED[1];actions[:,15]=-.3
                        if stage=='right_place' and natural_placement:
                            # 与历史right_place关节实例明显不同；释放后按模型退出，再自然停留。
                            actions[:,8]=1.8;actions[:,9]=-1.3;actions[:,11]=.8
                            grip=progress.get('transport_grip',{})
                            opened=grip.get('release_completed',False)
                            actions[:,7]=(1.4 if opened else .9)+(.005 if sequence%2 else -.005)
                            if opened and progress_case!='keep_open':
                                actions[:,13]=.0014+RAW_CLOSED[1];actions[:,15]=-.12
                                if near_term_open:
                                    # 复现真机动作块刷新：近端重复当前张开，远端才给出闭爪。
                                    actions[:4,13]=.060+RAW_CLOSED[1];actions[:4,15]=-.05
                                    actions[4,13]=.030+RAW_CLOSED[1];actions[4,15]=-.10
                            if not grip.get('empty_closed',False):
                                actions[:,:6]=state[:6]
                    if stage=='both_return' or progress.get('arm_sequence',{}).get('final_work_reference_reached'):
                        actions[:,:6]=0.;actions[:,7:13]=0.
            if negative_gripper:actions[:,6]=-.005710126
            stale_refresh_now=(sequence==1 and stale_refresh in ('once','output_once','future_once')) or (sequence>=1 and stale_refresh=='always')
            if stale_refresh_now:actions[:,0]=.7
            path=output.parent/f'actions_{sequence}.npz'
            driver_lower=[np.deg2rad(a.limits[j]['min_angle_deg']) for a in arms for j in range(1,7)]
            driver_upper=[np.deg2rad(a.limits[j]['max_angle_deg']) for a in arms for j in range(1,7)]
            effective,_,_=project(actions,state,driver_lower,driver_upper,guard['projection_margin_deg'],
                                 mode=execution_mode,
                                 gripper_margin_mm=guard.get('gripper_projection_margin_mm'))
            np.savez(path,raw_actions=actions,actions=effective,observed_state=state,execution_mode=np.asarray(execution_mode))
            request={'sequence':sequence,'token':token,'guard_sha256':guard_sha,'execution_mode':execution_mode,'actions_path':str(path),
                'actions_sha256':hashlib.sha256(path.read_bytes()).hexdigest(),
                'checkpoint':json.loads((controller.ROOT/'config/pi05_checkpoint17999_runtime.json').read_text())['checkpoint'],
                'reference_timestamp_ns':clock.time_ns(),'oldest_source_timestamp_ns':clock.time_ns()-(500_000_000 if stale_first else 10_000_000),
                'inference_finished_ns':clock.time_ns()}
            if stale_refresh_now:
                if stale_refresh=='output_once':
                    request.update(oldest_source_timestamp_ns=clock.time_ns()-310_000_000,
                        reference_timestamp_ns=clock.time_ns()-300_000_000,inference_finished_ns=clock.time_ns()-200_000_000)
                elif stale_refresh=='future_once':request['oldest_source_timestamp_ns']=clock.time_ns()+1_000_000_000
                else:request['oldest_source_timestamp_ns']=clock.time_ns()-500_000_000
            if monotonic_request:
                request.update(reference_monotonic_ns=clock.monotonic_ns(),
                    oldest_source_monotonic_ns=clock.monotonic_ns()-10_000_000,
                    inference_finished_monotonic_ns=clock.monotonic_ns())
            if grasp:
                request['grasp_flow_sha256']=flow_sha
                if grasp_stale_resume:
                    flow_status=output/'grasp_flow_state.json'
                    if flow_status.exists():
                        barrier=json.loads(flow_status.read_text()).get('resume_after_monotonic_ns')
                        if barrier is not None:request['oldest_source_monotonic_ns']=barrier
            original_atomic(output/'request.json',request)
        def atomic(path,value):
            nonlocal token,next_refresh,guard_sha
            original_atomic(path,value)
            if path.name=='grasp_flow_state.json':grasp_progress.append(dict(value))
            if path.name=='ready.json':token=value['token'];guard_sha=value['guard_sha256'];packet()
            if path.name=='started.json':next_refresh=clock.elapsed+refresh_seconds
        with tempfile.TemporaryDirectory(dir=controller.ROOT/'.offline',prefix='timed_controller_') as directory:
            output=Path(directory)/'controller'
            argv=['execute_pi05_timed.py','--output-dir',str(output),'--duration-seconds',str(duration),'--execution-mode',execution_mode]
            if interpolation_override is not None:
                selected_guard=dict(guard)
                if interpolation_override=='legacy':selected_guard.pop('joint_interpolation',None)
                else:selected_guard['joint_interpolation']=interpolation_override
                guard_path=Path(directory)/'guard.json';guard_path.write_text(json.dumps(selected_guard))
                argv+=['--guard-profile',str(guard_path)]
            if measured:
                profile=json.loads((controller.ROOT/'config/pi05_checkpoint17999_runtime.json').read_text())
                profile.update(control_mode='position_effort',effort_action_source='follower_next_state')
                profile_path=Path(directory)/'profile.json';profile_path.write_text(json.dumps(profile))
                argv+=['--profile',str(profile_path),'--gripper-feedback-control','--gripper-closing-sign','-1','-1']
            if gripper_effort is not None:argv+=['--gripper-effort-nm',*map(str,gripper_effort)]
            if contact:
                from test_pi05_gripper_contact import calibration_record
                from pi05_gripper_contact import make_profile
                source=Path(directory)/'contact_result.json';source.write_text(json.dumps(calibration_record()))
                contact_path=Path(directory)/'contact_profile.json';contact_path.write_text(json.dumps(make_profile(source)))
                argv+=['--gripper-contact-profile',str(contact_path)]
            if grasp:
                from test_pi05_grasp_flow import settings
                cfg=settings();cfg['contact_profile_sha256']=hashlib.sha256(contact_path.read_bytes()).hexdigest()
                cfg['hold_inactive_arm_until_released']=stage_hold
                if support_hold:
                    from test_pi05_support_hold import settings as support_settings
                    cfg['support_hold']=support_settings() if support_hold is True else support_hold
                if transport_grip:
                    from test_pi05_transport_grip import settings as transport_settings
                    cfg['transport_grip']=transport_settings() if transport_grip is True else transport_grip
                if arm_sequence_config is not None:
                    cfg['arm_sequence']=arm_sequence_config
                if support_goal:
                    from test_pi05_support_target import settings as goal_settings
                    cfg['support_hold']['model_target']=goal_settings()['model_target']
                if return_hold_config is not None:
                    cfg.update(site_id='test_return_hold',post_release_return_hold=return_hold_config)
                if grasp_closing_intent:
                    cfg.update(acquire_gate='closing_intent',closing_intent_travel_mm=5.,closing_intent_confirm_seconds=.1)
                    cfg['retain_latched_effort_on_model_overshoot']=grasp_retain_latched
                    cfg.pop('approach_mm');cfg.pop('open_margin_mm')
                if grasp_release:
                    cfg['release_gate']='model_intent';cfg.pop('release_joint_bounds_rad');cfg.pop('release_opening_delta_mm')
                    cfg['release_commit_seconds']=grasp_release_commit
                    if grasp_release_confirm is not None:cfg['release_confirm_seconds']=grasp_release_confirm
                if grasp_parallel:
                    from test_pi05_pregrasp_motion import parameters
                    cfg.update(acquire_motion_mode='parallel_guarded',parallel_motion=parameters())
                if progress_case:
                    cfg['progress_control']=json.loads((controller.ROOT/'config/pi05_grasp_flow_banana_box.gripper.v1.json').read_text())['progress_control']
                cfg['resume_timeout_seconds']=.5
                flow_path=Path(directory)/'grasp_flow.json';flow_path.write_text(json.dumps(cfg))
                flow_sha=hashlib.sha256(flow_path.read_bytes()).hexdigest()
                argv+=['--grasp-flow-profile',str(flow_path)]
            with patch.object(controller,'ControlledArm',Arm),patch.object(controller,'CanWriterLease',Lease),\
                 patch.object(controller,'recorder_idle'),patch.object(controller,'atomic',atomic),\
                 patch.object(controller,'time',clock),patch('pi05_gripper_control.time',clock),patch.object(sys,'argv',argv),\
                 patch('pi05_grasp_flow.checked_evidence'),\
                 patch('sys.stdout',new_callable=io.StringIO):
                code=controller.main()
            result=json.loads((output/'result.json').read_text());trajectory=json.loads((output/'trajectory.json').read_text())
            result['test_grasp_progress']=grasp_progress
            if result['motion_cycles'] and result.get('trajectory_journal',{}).get('writer_finished'):
                from pi05_trajectory_journal import read_journal
                recovered,tail=read_journal(output/'trajectory.jsonl')
                self.assertFalse(tail);self.assertEqual(recovered,trajectory)
        return code,result,trajectory,arms

    def test_both_can_journals_are_complete_on_normal_controller_exit(self):
        code,result,_,arms=self.run_case(duration=.16,async_can_log=True)
        self.assertEqual(code,0,result.get('error'))
        for side,arm in zip(('left','right'),arms):
            record=result['can_frame_journals'][side]
            self.assertTrue(record['writer_finished'])
            self.assertIsNone(record['error'])
            self.assertEqual(record['durable_events'],len(arm.frames))
            self.assertEqual(record['submitted_events'],len(arm.frames))

    def test_incomplete_can_journal_makes_controller_result_unsuccessful(self):
        original=controller.CanFrameJournal.close
        def close(journal,*args,**kwargs):return {**original(journal,*args,**kwargs),'writer_finished':False}
        with patch.object(controller.CanFrameJournal,'close',close):
            code,result,_,_=self.run_case(duration=.16,async_can_log=True)
        self.assertEqual(code,1)
        self.assertFalse(result['passed'])
        self.assertIn('CAN 日志尚未完整持久化',result['error'])
        self.assertIn('left',result['can_frame_journals'])
        self.assertIn('right',result['can_frame_journals'])

    def test_can_receive_failure_preserves_incomplete_cycle_and_frame_evidence(self):
        code,result,rows,_=self.run_case(duration=1.,can_failure_after_cycles=2)
        self.assertEqual(code,1)
        self.assertIn('0.083s',result['error'])
        self.assertEqual(result['motion_cycles'],2)
        self.assertEqual(result['control_timing']['active_phase'],'feedback_pump')
        self.assertGreaterEqual(result['control_timing']['active_phase_elapsed_ms'],82.99)
        self.assertGreaterEqual(result['control_timing']['cycle_elapsed_ms'],82.99)
        self.assertIn('max_control_dt_ms',result)
        frame=result['can_diagnostics']['left']['last_rejected_frame']
        self.assertEqual(frame['id'],0x2A5)
        self.assertEqual(frame['source_age_ms'],83.)
        self.assertTrue(result['trajectory_journal']['writer_finished'])
        self.assertEqual(result['trajectory_journal']['durable_cycles'],2)
        for row in rows:
            self.assertIn('can_send',row['control_timing_ms'])
            self.assertIn('feedback_check',row['control_timing_ms'])

    def test_log_cleanup_failure_does_not_overwrite_original_can_stop_reason(self):
        original=controller.TrajectoryJournal.close
        def close(journal):return {**original(journal),'error':'模拟收尾持久化失败'}
        with patch.object(controller.TrajectoryJournal,'close',close):
            code,result,_,_=self.run_case(duration=1.,can_failure_after_cycles=2)
        self.assertEqual(code,1)
        self.assertIn('原始 CAN 帧时间无效或过期',result['error'])
        self.assertIn('模拟收尾持久化失败',result['trajectory_log_error'])

    def test_controller_samples_cubic_curve_and_keeps_legacy_linear_fallback(self):
        from pi05_action_interpolation import ActionInterpolator
        for override,method in ((None,'monotone_cubic'),('linear','linear'),('legacy','linear')):
            with self.subTest(method=method,override=override):
                code,result,rows,_=self.run_case(duration=.16,refresh=False,interpolation_override=override)
                self.assertEqual(code,0,result.get('error'))
                self.assertEqual(result['joint_interpolation'],method)
                state=np.asarray(result['interpolation_state'])
                actions=np.tile(state,(16,1));actions[:,[1,8]]=.5;actions[:,GRIPPERS]=.08
                curve=ActionInterpolator(actions,state,method)
                self.assertTrue(any(0<row['elapsed_s']<.1 for row in rows))
                for row in rows:
                    np.testing.assert_allclose(row['chunk_desired'],curve.position(row['elapsed_s']),atol=1e-14)

    def test_stage_holds_right_targets_and_actual_can_until_release_then_resumes(self):
        code,result,rows,arms=self.run_case(duration=26.,measured=True,contact=True,grasp=True,
            grasp_release=True,grasp_release_commit=.3,grasp_release_confirm=.1,grasp_closing_intent=True,
            grasp_parallel=True,monotonic_request=True,initial_openings=(.048,.02),
            model_effort_targets=(-.4,-.25),stage_hold=True)
        self.assertEqual(code,0,result.get('error'))
        self.assertEqual(result['chunk_transition_method'],'position_velocity_hermite')
        held=[r for r in rows if r['arm_stage_hold']['active']]
        released=[r for r in rows if not r['arm_stage_hold']['active']]
        self.assertTrue(held);self.assertTrue(released)
        self.assertTrue(any(r['grasp_flow']['phase']=='releasing' for r in held))
        self.assertTrue(all(r['grasp_flow']['phase']=='released' for r in released))
        initial=np.asarray(result['initial_actual'])
        for row in held:
            np.testing.assert_array_equal(np.asarray(row['applied'])[7:14],initial[7:14])
            self.assertEqual(row['applied'][15],initial[15])
            self.assertEqual(row['gripper_command'][1]['position_m'],.02)
            self.assertEqual(row['gripper_command'][1]['contact_phase'],'disabled')
        self.assertGreater(np.ptp([r['applied'][0] for r in held]),.01)
        self.assertGreater(max(r['applied'][8] for r in released),.2)
        self.assertFalse(result['arm_stage_hold']['active'])
        # 实际 CAN 关节载荷与记录一致，保持期间也不能夹杂模型的小动作。
        for cid,pair in ((0x155,(7,8)),(0x156,(9,10)),(0x157,(11,12))):
            frames=[p for c,p in arms[1].frames if c==cid]
            self.assertEqual(len(frames),len(rows))
            for payload,row in zip(frames,rows):
                wire=np.array([int.from_bytes(payload[i:i+4],'big',signed=True)/1000 for i in (0,4)])
                np.testing.assert_allclose(wire,np.rad2deg(np.asarray(row['applied'])[list(pair)]),atol=.000500001)
        boundary=rows.index(released[0])
        first_speed=np.max(abs(np.asarray(released[0]['command_velocity'])[7:13]))
        self.assertLess(first_speed,np.deg2rad(result['guard']['joint_velocity_deg_s']))
        self.assertGreater(boundary,0)

    def transport_case(self, **changes):
        args=dict(duration=26.,measured=True,contact=True,grasp=True,
            grasp_release=True,grasp_release_commit=.3,grasp_release_confirm=.1,
            grasp_closing_intent=True,grasp_parallel=True,monotonic_request=True,
            initial_openings=(.048,.040),model_effort_targets=(-.4,-.4),
            transport_grip=True,refresh_seconds=.3)
        args.update(changes)
        return self.run_case(**args)

    def test_transport_holds_payload_while_right_arm_keeps_moving(self):
        code,result,rows,arms=self.transport_case()
        self.assertEqual(code,0,result.get('error'))
        active=[r for r in rows if r['grasp_flow'].get('transport_grip',{}).get('active')]
        self.assertGreater(len(active),30)
        self.assertEqual(len({(r['gripper_command'][1]['position_m'],r['gripper_command'][1]['effort_nm'])
                              for r in active}),1)
        self.assertTrue(all(r['gripper_command'][1]['transport_grip_frozen'] for r in active))
        self.assertGreater(np.ptp([r['applied'][7] for r in active]),.05)
        self.assertTrue(result['transport_grip_final']['active'])

    def test_contact_candidate_pauses_arm_and_payload_until_confirmed_then_resumes(self):
        code,result,rows,_=self.transport_case(duration=30.,transport_acquisition=True)
        self.assertEqual(code,0,result.get('error'))
        settling=[r for r in rows if r['grasp_flow'].get('transport_grip',{}).get('phase')=='settling']
        self.assertGreater(len(settling),10)
        for row in settling:
            record=row['grasp_flow']['transport_grip']
            self.assertFalse(record['contact_confirmed'])
            self.assertTrue(record['joints_held'])
            np.testing.assert_array_equal(row['applied'][7:14],settling[0]['applied'][7:14])
            self.assertTrue(row['gripper_command'][1]['transport_grip_frozen'])
        self.assertEqual(len({(r['gripper_command'][1]['position_m'],r['gripper_command'][1]['effort_nm']) for r in settling}),1)
        held=[r for r in rows if r['grasp_flow'].get('transport_grip',{}).get('contact_confirmed')]
        self.assertTrue(held)
        self.assertGreater(np.ptp([r['applied'][7] for r in held]),.03)
        self.assertTrue(all(not r['grasp_flow']['transport_grip']['joints_held'] for r in held))

    def test_transport_release_restores_model_gripper_with_limits_and_handoff(self):
        code,result,rows,_=self.transport_case(transport_release_after=2.)
        self.assertEqual(code,0,result.get('error'))
        transitions=result['transport_grip_final']['transitions']
        self.assertTrue(any(t['to']=='holding' for t in transitions))
        self.assertTrue(any(t['to']=='releasing' for t in transitions))
        self.assertFalse(result['transport_grip_final']['active'])
        opened=[r for r in rows if r['grasp_flow'].get('transport_grip',{}).get('phase')=='releasing']
        self.assertTrue(opened)
        self.assertTrue(all(not r['gripper_command'][1]['transport_grip_frozen'] for r in opened))
        self.assertGreater(rows[-1]['gripper_command'][1]['position_m'],.025)
        for previous,current in zip(rows,rows[1:]):
            dt=current['motion_elapsed_s']-previous['motion_elapsed_s']
            self.assertLessEqual(abs(current['applied'][13]-previous['applied'][13]),
                result['guard']['gripper_velocity_mm_s']/1000*min(.04,max(.001,dt))+1e-9)

    def test_transport_release_also_releases_legacy_support_hold(self):
        from test_pi05_support_hold import settings as support_settings
        code,result,rows,_=self.transport_case(transport_release_after=3.,
            support_hold=support_settings(max_hold_seconds=60.))
        self.assertEqual(code,0,result.get('error'))
        transitions=result['support_hold_final']['transitions']
        self.assertTrue(any(t.get('reason')=='transport_gripper_release' for t in transitions))
        self.assertFalse(result['support_hold_final']['active'])
        self.assertGreater(rows[-1]['gripper_command'][1]['position_m'],.025)

    def test_transport_keeps_grip_frozen_after_support_arm_resumes_motion(self):
        from test_pi05_support_hold import settings as support_settings
        code,result,rows,_=self.transport_case(support_hold=support_settings(max_hold_seconds=60.),
            support_release_after=24.)
        self.assertEqual(code,0,result.get('error'))
        moving=[r for r in rows if r['grasp_flow'].get('transport_grip',{}).get('active')
                and r['grasp_flow'].get('support_hold',{}).get('phase')=='released']
        self.assertGreater(len(moving),10)
        self.assertTrue(all(r['gripper_command'][1]['transport_grip_frozen'] for r in moving))
        self.assertEqual(len({(r['gripper_command'][1]['position_m'],r['gripper_command'][1]['effort_nm'])
                              for r in moving}),1)
        self.assertGreater(np.ptp([r['applied'][7] for r in moving]),.01)

    def goal_case(self, **changes):
        from test_pi05_support_hold import settings as support_settings
        args=dict(duration=32.,stage_hold=True,support_hold=support_settings(max_hold_seconds=60.),support_goal=True)
        args.update(changes)
        return self.transport_case(**args)

    def test_demonstration_sequence_freezes_inactive_arm_through_noisy_predictions(self):
        from test_pi05_arm_sequence import synthetic_config
        cfg=synthetic_config()
        with patch('pi05_arm_sequence.load_settings',return_value=cfg):
            code,result,rows,_=self.transport_case(duration=55.,arm_sequence_config=cfg['settings'],
                transport_release_after=2.,transport_acquisition=True)
        self.assertEqual(code,0,result.get('error'))
        phases={r['grasp_flow']['arm_sequence']['phase'] for r in rows}
        self.assertEqual(phases,{'left_banana','left_retract','right_lift','left_lid','right_place','left_settle','right_final','both_return','returned'})
        for phase in phases-{'both_return'}:
            selected=[r for r in rows if r['grasp_flow']['arm_sequence']['phase']==phase]
            for side in selected[0]['grasp_flow']['arm_sequence']['held_arms']:
                arm=('left','right').index(side)
                indices=np.r_[np.arange(arm*7,arm*7+7),14+arm]
                for r in selected:
                    np.testing.assert_array_equal(np.asarray(r['applied'])[indices],np.asarray(selected[0]['applied'])[indices])
                    self.assertTrue(r['gripper_command'][arm]['phase_hold_frozen'])
                self.assertEqual(len({(r['gripper_command'][arm]['position_m'],r['gripper_command'][arm]['effort_nm'])
                                      for r in selected}),1)
        lid=[r for r in rows if r['grasp_flow']['arm_sequence']['phase']=='left_lid']
        self.assertGreater(len(lid),20)
        pending=[r for r in lid if r['grasp_flow']['arm_sequence']['handoff_pending']]
        self.assertGreater(len(pending),10)
        left_indices=[0,1,2,3,4,5,6,14]
        for r in pending:
            self.assertEqual(r['grasp_flow']['arm_sequence']['held_arms'],['left','right'])
            self.assertTrue(r['gripper_command'][0]['phase_hold_frozen'])
            np.testing.assert_array_equal(np.asarray(r['applied'])[left_indices],np.asarray(pending[0]['applied'])[left_indices])
        self.assertEqual(len({(r['gripper_command'][0]['position_m'],r['gripper_command'][0]['effort_nm']) for r in pending}),1)
        placed=[r for r in rows if r['grasp_flow']['arm_sequence']['phase']=='right_place']
        np.testing.assert_array_equal(np.asarray(placed[0]['applied'])[left_indices],np.asarray(pending[0]['applied'])[left_indices])
        self.assertGreater(np.ptp([r['applied'][7] for r in placed]),.1)
        self.assertTrue(all(r['grasp_flow']['transport_grip']['active'] for r in lid))
        # 交接到左臂的这一周期右爪已经禁止释放，之后的开爪预测也不能卸载。
        self.assertTrue(all(not r['grasp_flow']['transport_grip']['release_allowed'] for r in lid[1:]))
        opened=[r for r in rows if r['grasp_flow'].get('transport_grip',{}).get('phase')=='releasing']
        self.assertTrue(opened)
        self.assertTrue(all(r['grasp_flow']['arm_sequence']['phase']=='right_place' for r in opened))
        self.assertEqual(result['arm_sequence_final']['phase'],'returned')
        pending_place=[r for r in placed if r['grasp_flow']['arm_sequence']['handoff_pending']]
        self.assertGreater(len(pending_place),10)
        right_indices=[7,8,9,10,11,12,13,15]
        for r in pending_place:
            self.assertTrue(r['gripper_command'][1]['phase_hold_frozen'])
            np.testing.assert_array_equal(np.asarray(r['applied'])[right_indices],np.asarray(pending_place[0]['applied'])[right_indices])
            self.assertTrue(r['grasp_flow']['arm_sequence']['placement_release_confirmed'])
        self.assertEqual(len({(r['gripper_command'][1]['position_m'],r['gripper_command'][1]['effort_nm']) for r in pending_place}),1)
        with patch('pi05_arm_sequence.load_settings',return_value=cfg):
            code,short,_,_=self.transport_case(duration=pending[0]['motion_elapsed_s']+.25,
                arm_sequence_config=cfg['settings'],transport_release_after=2.,transport_acquisition=True)
        self.assertEqual(code,1)
        self.assertIn('托盖交接仍在保持确认中',short['error'])
        self.assertTrue(short['arm_sequence_final']['handoff_pending'])
        with patch('pi05_arm_sequence.load_settings',return_value=cfg):
            code,short,_,_=self.transport_case(duration=pending_place[0]['motion_elapsed_s']+.25,
                arm_sequence_config=cfg['settings'],transport_release_after=2.,transport_acquisition=True)
        self.assertEqual(code,1)
        self.assertIn('放盒交接仍在保持确认中',short['error'])

    def natural_placement_case(self, **changes):
        from test_pi05_arm_sequence import synthetic_config, production_settings
        cfg=synthetic_config()
        cfg['settings']['place_handoff_settle']=production_settings()['arm_sequence']['place_handoff_settle']
        options=dict(duration=55.,arm_sequence_config=cfg['settings'],transport_release_after=2.,
                     transport_acquisition=True,natural_placement=True,refresh_seconds=.3)
        options.update(changes)
        with patch('pi05_arm_sequence.load_settings',return_value=cfg):
            return self.transport_case(**options)

    def test_progress_entire_sequence_and_release_verified(self):
        code,result,rows,_=self.natural_placement_case(progress_case='normal',near_term_open=True)
        self.assertEqual(code,0,result.get('error'))
        self.assertTrue(result['sequence_completed'])
        self.assertTrue(all(r['grasp_flow']['release_feedback_verified'] for r in rows
            if r['grasp_flow']['arm_sequence']['phase']!='left_banana'))
        first=next(r for r in rows if r['grasp_flow']['right_approach_gate']['released'])
        self.assertTrue(first['grasp_flow']['right_approach_gate']['preopened'])
        self.assertGreaterEqual(first['gripper_feedback'][1]['position_m'],.05)

    def test_progress_wide_adjust_before_real_grasp(self):
        code,result,rows,_=self.natural_placement_case(progress_case='wide_adjust')
        self.assertEqual(code,0,result.get('error'))
        self.assertTrue(result['sequence_completed'])
        wide=[r for r in rows if r['grasp_flow']['arm_sequence']['phase']=='right_lift'
              and r['grasp_flow']['right_approach_gate']['model_opening_mm']==72.]
        self.assertGreater(wide[-1]['motion_elapsed_s']-wide[0]['motion_elapsed_s'],2.)
        self.assertTrue(all(r['grasp_flow']['right_approach_gate']['blocked_seconds']==0
                            and not r['grasp_flow']['right_approach_gate']['released'] for r in wide))
        self.assertGreater(wide[0]['gripper_feedback'][1]['position_m'],.09)
        self.assertAlmostEqual(wide[-1]['gripper_command'][1]['position_m'],.072,places=3)

    def test_progress_near_close_uses_current_command_then_finishes(self):
        code,result,rows,_=self.natural_placement_case(progress_case='near_close')
        self.assertEqual(code,0,result.get('error'))
        first=next(r for r in rows if r['grasp_flow']['right_approach_gate']['released'])
        gate=first['grasp_flow']['right_approach_gate']
        self.assertEqual(gate['near_close_chunks'],2)
        self.assertGreater(gate['model_opening_mm'],25.)
        self.assertGreater(first['gripper_command'][1]['position_m'],.025)
        self.assertTrue(result['sequence_completed'])

    def test_progress_refuses_stuck_grippers_and_unsteady_grasp(self):
        for case,reason in [('left_stuck','左爪未实测释放'),('right_stuck','右爪张开停滞'),
                            ('unstable','右臂接近未稳定')]:
            with self.subTest(case=case):
                code,result,rows,_=self.natural_placement_case(progress_case=case)
                self.assertEqual(code,1,case)
                self.assertIn(reason,result['error'])
                self.assertFalse(result['sequence_completed'])
                self.assertNotIn('left_lid',[r['grasp_flow']['arm_sequence']['phase'] for r in rows])

    def test_progress_open_predictions_do_not_create_fixed_close(self):
        code,result,rows,_=self.natural_placement_case(progress_case='keep_open')
        self.assertEqual(code,1)
        self.assertIn('无实测进展',result['error'])
        self.assertEqual(result['transport_grip_final']['phase'],'released_hold')
        self.assertFalse(any(r['grasp_flow'].get('transport_grip',{}).get('phase')=='empty_closing'
                             for r in rows))

    def test_release_retreat_closes_from_model_before_left_intent_then_resumes_only_left(self):
        code,result,rows,arms=self.natural_placement_case()
        self.assertEqual(code,0,result.get('error'))
        self.assertEqual(result['arm_sequence_final']['phase'],'returned')
        closing=[r for r in rows if r['grasp_flow'].get('transport_grip',{}).get('phase')=='empty_closing']
        closed=[r for r in rows if r['grasp_flow'].get('transport_grip',{}).get('phase')=='empty_closed']
        self.assertGreater(len(closing),10);self.assertTrue(closed)
        first_close=closing[0]
        self.assertFalse(first_close['grasp_flow']['arm_sequence']['handoff_pending'])
        self.assertLess(first_close['grasp_flow']['arm_sequence']['handoff_metrics']['next_arm_intent_deg'],8.)
        self.assertGreaterEqual(first_close['grasp_flow']['arm_sequence']['release_retreat_mm'],100.)
        latched={row['grasp_flow']['transport_grip']['empty_close_target_effort_nm'] for row in closing}
        self.assertEqual(len(latched),1)
        for row in closing:
            self.assertAlmostEqual(row['desired'][15],row['grasp_flow']['transport_grip']['empty_close_target_effort_nm'])
            self.assertAlmostEqual(row['gripper_command'][1]['target_measured_effort_nm'],row['applied'][15])
        before_clear=[r for r in rows if r['grasp_flow']['arm_sequence']['waiting_for']=='right_release_retreat']
        self.assertTrue(before_clear)
        self.assertTrue(all(r['gripper_command'][1]['feedback_control_frozen'] for r in before_clear))
        pending=next(r for r in rows if r['grasp_flow']['arm_sequence']['phase']=='right_place'
                     and r['grasp_flow']['arm_sequence']['handoff_pending'])
        self.assertGreaterEqual(pending['grasp_flow']['arm_sequence']['release_retreat_mm'],100.)
        self.assertLess(closed[0]['motion_elapsed_s'],pending['motion_elapsed_s'])
        first_lower=next(r for r in rows if r['grasp_flow']['arm_sequence']['phase']=='left_settle')
        self.assertTrue(first_lower['grasp_flow']['transport_grip']['empty_closed'])
        self.assertAlmostEqual(first_lower['gripper_command'][1]['position_m'],.0014)
        selected=[r for r in rows if pending['motion_elapsed_s']<=r['motion_elapsed_s']<first_lower['motion_elapsed_s']]
        for r in selected:
            np.testing.assert_array_equal(r['applied'][7:13],pending['applied'][7:13])
            np.testing.assert_array_equal(r['applied'][:6],pending['applied'][:6])
        for r in closing:
            self.assertFalse(r['gripper_command'][1]['feedback_control_frozen'])
            self.assertLessEqual(r['gripper_command'][1]['effort_nm'],.2)
        lower=[r for r in rows if r['grasp_flow']['arm_sequence']['phase']=='left_settle']
        for r in lower:
            np.testing.assert_array_equal(r['applied'][7:14],lower[0]['applied'][7:14])
            self.assertTrue(r['gripper_command'][1]['feedback_control_frozen'])
        self.assertGreater(np.ptp([r['applied'][0] for r in lower]),.05)
        # 检查假CAN真实编码，不能只检查JSON状态。
        payloads=[payload for cid,payload in arms[1].frames if cid==0x159]
        for index,r in enumerate(rows):
            if r['grasp_flow'].get('transport_grip',{}).get('phase') in ('empty_closing','empty_closed'):
                self.assertLessEqual(int.from_bytes(payloads[index][4:6],'big'),200)
        with patch('sys.stdout',new_callable=io.StringIO):
            code,short,_,_=self.natural_placement_case(duration=closing[0]['motion_elapsed_s']+.005)
        self.assertEqual(code,1);self.assertIn('空爪闭合尚未实测确认',short['error'])

    def test_release_retreat_empty_close_latches_model_horizon_when_near_term_refreshes_open(self):
        code,result,rows,_=self.natural_placement_case(near_term_open=True)
        self.assertEqual(code,0,result.get('error'))
        closing=[r for r in rows if r['grasp_flow'].get('transport_grip',{}).get('phase')=='empty_closing']
        closed=[r for r in rows if r['grasp_flow'].get('transport_grip',{}).get('phase')=='empty_closed']
        self.assertGreater(len(closing),10);self.assertTrue(closed)
        self.assertTrue(any(r['grasp_flow']['transport_grip']['model_command_can_mm']>10.
            for r in rows if r['grasp_flow'].get('transport_grip',{}).get('phase')=='empty_closing'))
        targets={r['grasp_flow']['transport_grip']['empty_close_target_opening_mm'] for r in closing}
        self.assertEqual(len(targets),1);self.assertLessEqual(next(iter(targets)),2.)
        positions=[gripper_command_counts(r['applied'][13],1)/1000 for r in closing]
        self.assertTrue(all(b<=a+1e-9 for a,b in zip(positions,positions[1:])))
        clear=[r['grasp_flow']['arm_sequence']['release_retreat_mm'] for r in rows
               if r['grasp_flow']['arm_sequence'].get('natural_place_goal')]
        self.assertGreaterEqual(min(clear),100.)

    def test_release_retreat_cannot_resume_left_on_contact_stall_or_bad_right_pose(self):
        for fault,reason in [('contact','空爪闭合带载停滞'),('stall','空爪闭合未实测完成'),
                             ('clearance','退出或关节保持条件消失'),
                             ('kinematics','正解与新鲜右臂末端反馈')]:
            with self.subTest(fault=fault):
                code,result,rows,_=self.natural_placement_case(empty_close_fault=fault)
                self.assertEqual(code,1);self.assertIn(reason,result['error'])
                self.assertNotIn('left_settle',{r['grasp_flow']['arm_sequence']['phase'] for r in rows})

    def test_loaded_contraction_continues_without_review_and_full_task_still_hands_off(self):
        code,result,rows,arms=self.natural_placement_case(transport_contraction='loaded')
        self.assertEqual(code,0,result.get('error'))
        self.assertEqual(result['arm_sequence_final']['phase'],'returned')
        accepted=[r for r in rows if r['grasp_flow'].get('transport_grip',{}).get('contraction_accepted')]
        self.assertGreater(len(accepted),10)
        for row in accepted:
            grip=row['grasp_flow']['transport_grip']
            self.assertEqual(grip['phase'],'holding');self.assertTrue(grip['contact_confirmed'])
            self.assertFalse(grip['joints_held'])
            self.assertTrue(row['gripper_command'][1]['feedback_control_frozen'])
        lifting=[r for r in accepted if r['grasp_flow']['arm_sequence']['phase']=='right_lift']
        self.assertGreater(len(lifting),3)
        self.assertGreater(np.max(np.ptp([r['applied'][7:13] for r in lifting],axis=0)),.005)
        payloads=[payload for cid,payload in arms[1].frames if cid==0x159]
        selected=[payloads[i] for i,r in enumerate(rows) if r['grasp_flow'].get('transport_grip',{}).get('contraction_accepted')]
        self.assertEqual(len(set(selected)),1)
        self.assertNotIn('resettling',{r['grasp_flow'].get('transport_grip',{}).get('phase') for r in rows})

    def test_load_supported_contraction_still_stops_actual_contact_loss(self):
        code,result,rows,_=self.natural_placement_case(transport_contraction='loss')
        self.assertEqual(code,1);self.assertIn('接触持续失稳',result['error'])
        self.assertNotIn('left_lid',{r['grasp_flow']['arm_sequence']['phase'] for r in rows})

    def test_placement_handoff_handles_late_left_intent_and_empty_closed_motor_load(self):
        from test_pi05_arm_sequence import synthetic_config
        import copy
        cfg=synthetic_config()
        legacy=copy.deepcopy(cfg);legacy['settings']['place_handoff_settle']['next_arm_intent_source']='short_horizon'
        with patch('pi05_arm_sequence.load_settings',return_value=legacy):
            _,old,_,_=self.transport_case(duration=55.,arm_sequence_config=legacy['settings'],
                transport_release_after=2.,transport_acquisition=True,late_left_handoff=True)
        self.assertEqual(old['arm_sequence_final']['phase'],'right_place')
        with patch('pi05_arm_sequence.load_settings',return_value=cfg):
            code,result,rows,_=self.transport_case(duration=55.,arm_sequence_config=cfg['settings'],
                transport_release_after=2.,transport_acquisition=True,late_left_handoff=True)
        self.assertEqual(code,0,result.get('error'))
        self.assertEqual(result['arm_sequence_final']['phase'],'returned')
        pending=[r for r in rows if r['grasp_flow']['arm_sequence']['phase']=='right_place'
            and r['grasp_flow']['arm_sequence']['handoff_pending']]
        self.assertGreater(len(pending),10)
        self.assertTrue(all(r['grasp_flow']['transport_grip']['phase']=='released_hold' for r in pending))
        for r in pending:
            self.assertTrue(r['grasp_flow']['transport_grip']['release_completed'])
            self.assertGreater(r['gripper_command'][1]['position_m'],.010)
            self.assertEqual(r['grasp_flow']['arm_sequence']['handoff_metrics']['next_arm_intent_source'],'chunk_end')
            np.testing.assert_array_equal(np.asarray(r['applied'])[7:14],np.asarray(pending[0]['applied'])[7:14])
        self.assertEqual(len({(r['gripper_command'][1]['position_m'],r['gripper_command'][1]['effort_nm']) for r in pending}),1)

    def test_post_and_final_stops_freeze_jitter_and_do_not_report_pending_as_done(self):
        from test_pi05_arm_sequence import synthetic_config
        import copy
        cfg=synthetic_config()
        legacy=copy.deepcopy(cfg)
        legacy['settings'].pop('post_handoff_settle');legacy['settings'].pop('final_handoff_settle')
        with patch('pi05_arm_sequence.load_settings',return_value=legacy):
            _,old,_,_=self.transport_case(duration=55.,arm_sequence_config=legacy['settings'],
                transport_release_after=2.,transport_acquisition=True,post_final_jitter=True)
        self.assertEqual(old['arm_sequence_final']['phase'],'left_settle')
        with patch('pi05_arm_sequence.load_settings',return_value=cfg):
            code,result,rows,_=self.transport_case(duration=55.,arm_sequence_config=cfg['settings'],
                transport_release_after=2.,transport_acquisition=True,post_final_jitter=True)
        self.assertEqual(code,0,result.get('error'))
        self.assertEqual(result['arm_sequence_final']['phase'],'returned')
        for phase,arm,message in [('left_settle',0,'回落交接仍在保持确认中'),
                                  ('right_final',1,'末段停留仍在保持确认中')]:
            pending=[r for r in rows if r['grasp_flow']['arm_sequence']['phase']==phase
                and r['grasp_flow']['arm_sequence']['handoff_pending']]
            self.assertGreater(len(pending),10)
            indices=np.r_[np.arange(arm*7,arm*7+7),14+arm]
            for r in pending:
                self.assertEqual(r['grasp_flow']['arm_sequence']['held_arms'],['left','right'])
                np.testing.assert_array_equal(np.asarray(r['applied'])[indices],np.asarray(pending[0]['applied'])[indices])
                self.assertTrue(r['gripper_command'][arm]['phase_hold_frozen'])
            self.assertEqual(len({(r['gripper_command'][arm]['position_m'],r['gripper_command'][arm]['effort_nm']) for r in pending}),1)
            with patch('pi05_arm_sequence.load_settings',return_value=cfg):
                code,short,_,_=self.transport_case(duration=pending[0]['motion_elapsed_s']+.25,
                    arm_sequence_config=cfg['settings'],transport_release_after=2.,
                    transport_acquisition=True,post_final_jitter=True)
            self.assertEqual(code,1)
            self.assertIn(message,short['error'])

    def test_lid_variant_holds_left_then_places_box_before_lowering_left(self):
        from test_pi05_arm_sequence import synthetic_config
        import copy
        cfg=synthetic_config();legacy=copy.deepcopy(cfg)
        legacy['settings']['lid_handoff_settle'].pop('entry_region_deg')
        legacy['settings']['lid_handoff_settle'].pop('next_arm_intent_source')
        with patch('pi05_arm_sequence.load_settings',return_value=legacy):
            _,old,_,_=self.transport_case(duration=55.,arm_sequence_config=legacy['settings'],
                transport_release_after=2.,transport_acquisition=True,lid_offset_late_handoff=True)
        self.assertEqual(old['arm_sequence_final']['phase'],'left_lid')
        with patch('pi05_arm_sequence.load_settings',return_value=cfg):
            code,result,rows,_=self.transport_case(duration=55.,arm_sequence_config=cfg['settings'],
                transport_release_after=2.,transport_acquisition=True,lid_offset_late_handoff=True)
        self.assertEqual(code,0,result.get('error'))
        self.assertEqual(result['arm_sequence_final']['phase'],'returned')
        pending=[r for r in rows if r['grasp_flow']['arm_sequence']['phase']=='left_lid'
            and r['grasp_flow']['arm_sequence']['handoff_pending']]
        self.assertGreater(len(pending),10)
        left=np.r_[np.arange(7),14]
        for r in pending:
            self.assertFalse(r['grasp_flow']['transport_grip']['release_allowed'])
            self.assertTrue(r['gripper_command'][0]['phase_hold_frozen'])
            np.testing.assert_array_equal(np.asarray(r['applied'])[left],np.asarray(pending[0]['applied'])[left])
        placed=[r for r in rows if r['grasp_flow']['arm_sequence']['phase']=='right_place']
        for r in placed:np.testing.assert_array_equal(np.asarray(r['applied'])[left],np.asarray(pending[0]['applied'])[left])
        self.assertTrue(any(r['grasp_flow']['transport_grip']['release_completed'] for r in placed))
        first_lower=next(r for r in rows if r['grasp_flow']['arm_sequence']['phase']=='left_settle')
        self.assertTrue(first_lower['grasp_flow']['transport_grip']['release_completed'])
        self.assertGreater(first_lower['motion_elapsed_s'],placed[0]['motion_elapsed_s'])

    def test_placed_release_hold_prevents_false_regrasp_and_tracking_pause_can_settle(self):
        from test_pi05_arm_sequence import synthetic_config
        from test_pi05_transport_grip import settings as transport_settings
        import copy
        cfg=synthetic_config();legacy=copy.deepcopy(cfg)
        legacy['settings']['place_handoff_settle']['verify_tracking_after_hold']=False
        old_transport=transport_settings();old_transport['post_release_hold']['enabled']=False
        old_transport['post_release_hold'].pop('empty_close',None)
        with patch('pi05_arm_sequence.load_settings',return_value=legacy):
            _,old,_,_=self.transport_case(duration=55.,arm_sequence_config=legacy['settings'],
                transport_grip=old_transport,transport_release_after=2.,transport_acquisition=True,
                post_release_boundary_noise=True)
        self.assertEqual(old['arm_sequence_final']['phase'],'right_place')
        self.assertTrue(old['transport_grip_final']['contact_confirmed'])
        with patch('pi05_arm_sequence.load_settings',return_value=cfg):
            code,result,rows,_=self.transport_case(duration=55.,arm_sequence_config=cfg['settings'],
                transport_release_after=2.,transport_acquisition=True,post_release_boundary_noise=True)
        self.assertEqual(code,0,result.get('error'))
        self.assertEqual(result['arm_sequence_final']['phase'],'returned')
        opened=[r for r in rows if r['grasp_flow'].get('transport_grip',{}).get('phase')=='released_hold']
        self.assertGreater(len(opened),20)
        self.assertTrue(any(r['grasp_flow']['transport_grip']['model_command_can_mm']<2. for r in opened))
        for r in opened:
            self.assertFalse(r['grasp_flow']['transport_grip']['blocks_handoff'])
            self.assertTrue(r['gripper_command'][1]['transport_grip_frozen'])
            self.assertGreater(r['gripper_command'][1]['position_m'],.010)
        self.assertEqual(len({(r['gripper_command'][1]['position_m'],r['gripper_command'][1]['effort_nm']) for r in opened}),1)
        pending=[r for r in opened if r['grasp_flow']['arm_sequence']['handoff_pending']]
        self.assertGreater(len(pending),10)
        right=np.r_[np.arange(7,14),15]
        for r in pending:
            np.testing.assert_array_equal(np.asarray(r['applied'])[right],np.asarray(pending[0]['applied'])[right])
        final=[r for r in rows if r['grasp_flow']['arm_sequence']['phase']=='right_final']
        self.assertTrue(any(r['grasp_flow']['transport_grip']['phase']!='released_hold' for r in final))
        finishing=[r for r in rows if r['grasp_flow'].get('transport_grip',{}).get('phase')=='release_finishing']
        self.assertTrue(finishing)
        for r in finishing:
            self.assertFalse(r['gripper_command'][1]['feedback_control_frozen'])
            self.assertTrue(r['grasp_flow']['transport_grip']['blocks_handoff'])
            self.assertFalse(r['grasp_flow']['transport_grip']['release_completed'])
        self.assertGreaterEqual(opened[0]['gripper_command'][1]['target_measured_effort_nm'],0.)
        with patch('pi05_arm_sequence.load_settings',return_value=cfg):
            code,short,_,_=self.transport_case(duration=finishing[0]['motion_elapsed_s']+.005,
                arm_sequence_config=cfg['settings'],transport_release_after=2.,transport_acquisition=True,
                post_release_boundary_noise=True)
        self.assertEqual(code,1)
        self.assertIn('右爪仍在实测释放确认中',short['error'])

    def test_model_goal_arrives_before_stationary_hold_and_keeps_grip_stable(self):
        code,result,rows,_=self.goal_case()
        self.assertEqual(code,0,result.get('error'))
        reaching=[r for r in rows if r['grasp_flow'].get('support_hold',{}).get('phase')=='reaching']
        held=[r for r in rows if r['grasp_flow'].get('support_hold',{}).get('active')]
        self.assertTrue(reaching);self.assertGreater(len(held),30)
        self.assertTrue(any(abs(r['actual'][7]-.5)>.02 for r in reaching))
        self.assertGreater(held[0]['motion_elapsed_s'],reaching[-1]['motion_elapsed_s'])
        self.assertLessEqual(held[0]['grasp_flow']['support_hold']['arrival_error_deg'],1.5)
        for r in held:
            np.testing.assert_array_equal(r['applied'][7:13],held[0]['applied'][7:13])
            self.assertTrue(r['gripper_command'][1]['transport_grip_frozen'])
        self.assertAlmostEqual(held[0]['applied'][7],.5)
        self.assertGreater(np.ptp([r['actual'][0] for r in held]),.1)
        self.assertEqual(len({(r['gripper_command'][1]['position_m'],r['gripper_command'][1]['effort_nm']) for r in held}),1)

    def test_model_goal_hold_blocks_premature_opening(self):
        code,result,rows,_=self.goal_case(transport_release_after=2.)
        self.assertEqual(code,0,result.get('error'))
        self.assertTrue(result['support_hold_final']['active'])
        self.assertTrue(result['transport_grip_final']['active'])
        self.assertFalse(result['transport_grip_final']['release_allowed'])
        self.assertLess(rows[-1]['gripper_command'][1]['position_m'],.015)

    def test_model_goal_hands_back_to_placement_and_then_opens_normally(self):
        code,result,rows,_=self.goal_case(transport_release_after=2.,support_goal_resume_after=4.)
        self.assertEqual(code,0,result.get('error'))
        transitions=result['support_hold_final']['transitions']
        self.assertTrue(any(t.get('event')=='locked' for t in transitions))
        self.assertTrue(any(t.get('event')=='released' and t.get('reason')=='model_intent' for t in transitions))
        self.assertTrue(result['support_hold_final']['allows_gripper_release'])
        self.assertFalse(result['transport_grip_final']['active'])
        self.assertGreater(rows[-1]['gripper_command'][1]['position_m'],.025)

    def test_support_hold_latches_right_arm_and_freezes_gripper_payload(self):
        from test_pi05_support_hold import settings as support_settings
        code,result,rows,arms=self.run_case(duration=26.,measured=True,contact=True,grasp=True,
            grasp_release=True,grasp_release_commit=.3,grasp_release_confirm=.1,
            grasp_closing_intent=True,grasp_parallel=True,monotonic_request=True,
            initial_openings=(.048,.06),model_effort_targets=(-.4,-.25),
            support_hold=support_settings(max_hold_seconds=60.))
        self.assertEqual(code,0,result.get('error'))
        active=[row for row in rows
                if ((row.get('grasp_flow') or {}).get('support_hold') or {}).get('active')]
        self.assertTrue(active)
        target=np.asarray(active[0]['grasp_flow']['support_hold']['target'])
        for row in active:
            record=row['grasp_flow']['support_hold']
            np.testing.assert_array_equal(np.asarray(row['applied'])[record['held_indices']],
                                          target[record['held_indices']])
            self.assertTrue(row['gripper_command'][1]['support_hold_frozen'])
        payloads=[payload for cid,payload in arms[1].frames if cid==0x159]
        self.assertEqual(len(payloads),len(rows))
        active_indexes=[index for index,row in enumerate(rows)
                        if ((row.get('grasp_flow') or {}).get('support_hold') or {}).get('active')]
        self.assertEqual(len({payloads[index] for index in active_indexes}),1)
        self.assertTrue(result['support_hold_final']['active'])
        self.assertEqual(result['support_hold_final']['side'],'right')
        self.assertEqual(result['support_hold']['max_commanded_joint_delta_deg'],0.)

    def test_support_hold_releases_on_model_intent_and_resumes_pi(self):
        from test_pi05_support_hold import settings as support_settings
        code,result,rows,arms=self.run_case(duration=26.,measured=True,contact=True,grasp=True,
            grasp_release=True,grasp_release_commit=.3,grasp_release_confirm=.1,
            grasp_closing_intent=True,grasp_parallel=True,monotonic_request=True,
            initial_openings=(.048,.06),model_effort_targets=(-.4,-.25),
            support_hold=support_settings(max_hold_seconds=60.),support_release_after=24.)
        self.assertEqual(code,0,result.get('error'))
        transitions=result['support_hold_final']['transitions']
        self.assertTrue(any(t['event']=='released' and t.get('reason')=='model_intent'
                            for t in transitions))
        released=[row for row in rows
                  if ((row.get('grasp_flow') or {}).get('support_hold') or {}).get('phase')=='released']
        self.assertTrue(released)
        # 释放后夹爪 PI 必须恢复，不能因冻结期间未更新而中断。
        self.assertTrue(any(not row['gripper_command'][1]['support_hold_frozen'] for row in released))
        self.assertTrue(any(row['applied'][7]!=released[0]['applied'][7] for row in rows[rows.index(released[0]):]))

    def test_stage_hold_remains_locked_when_release_never_completes(self):
        code,result,rows,arms=self.run_case(duration=26.,measured=True,contact=True,grasp=True,
            grasp_closing_intent=True,grasp_parallel=True,monotonic_request=True,
            initial_openings=(.048,.02),model_effort_targets=(-.4,-.25),stage_hold=True)
        self.assertEqual(code,0,result.get('error'))
        self.assertTrue(result['arm_stage_hold']['active'])
        self.assertTrue(all(r['arm_stage_hold']['active'] for r in rows))
        self.assertTrue(all(r['gripper_command'][1]['position_m']==.02 for r in rows))

    def test_stage_hold_uses_closed_command_without_rewriting_subzero_feedback(self):
        code,result,rows,arms=self.run_case(duration=.16,measured=True,contact=True,grasp=True,
            grasp_closing_intent=True,grasp_no_force=True,monotonic_request=True,
            initial_openings=(-.0003,-.0003),stage_hold=True)
        self.assertEqual(code,0,result.get('error'))
        self.assertGreater(result['motion_cycles'],0)
        self.assertAlmostEqual(result['initial_actual'][13],RAW_CLOSED[1]-.0003)
        target=np.asarray(result['arm_stage_hold']['target'])
        self.assertEqual(target[6],RAW_CLOSED[1])
        for row in rows:
            self.assertTrue(row['arm_stage_hold']['active'])
            np.testing.assert_array_equal(np.asarray(row['applied'])[[7,8,9,10,11,12,13,15]],target)
            self.assertEqual(row['gripper_command'][1]['position_m'],0.)
        payloads=[p for cid,p in arms[1].frames if cid==0x159]
        self.assertEqual(len(payloads),len(rows))
        self.assertTrue(all(int.from_bytes(p[:4],'big',signed=True)==0 for p in payloads))

    def test_stage_hold_rejects_real_deviation_after_limiting_before_any_motion(self):
        original=controller.Limiter
        for index,delta in ((9,.001),(13,.0001),(15,.01)):
            class BrokenLimiter(original):
                def step(self,desired,dt):
                    applied=super().step(desired,dt);applied[index]+=delta;return applied
            with self.subTest(index=index),patch.object(controller,'Limiter',BrokenLimiter):
                code,result,rows,arms=self.run_case(duration=.16,measured=True,contact=True,grasp=True,
                    grasp_closing_intent=True,grasp_no_force=True,monotonic_request=True,
                    initial_openings=(-.0003,-.0003),stage_hold=True)
                self.assertEqual(code,1)
                self.assertIn('空闲臂目标偏离',result['error'])
                self.assertEqual(result['motion_cycles'],0)
                self.assertFalse(rows)
                self.assertTrue(all(cid==0x472 for arm in arms for cid,_ in arm.frames))

    def test_left_return_wait_is_held_then_sustained_model_intent_resumes_actual_can(self):
        from test_pi05_return_hold import parameters,profile,write_region
        cfg=parameters()
        with tempfile.TemporaryDirectory(dir=controller.ROOT/'config',prefix='return_wait_controller_') as directory:
            binding=write_region(directory,cfg['lower'],cfg['upper'])
            code,result,rows,arms=self.run_case(duration=26.,measured=True,contact=True,grasp=True,
                grasp_release=True,grasp_release_commit=.3,grasp_release_confirm=.1,grasp_closing_intent=True,
                grasp_parallel=True,monotonic_request=True,initial_openings=(.048,.02),
                model_effort_targets=(-.4,-.25),stage_hold=True,return_hold_config=profile(binding),
                return_hold_resume=True)
        self.assertEqual(code,0,result.get('error'))
        held=[r for r in rows if r['post_release_arm_hold']['active']]
        resumed=[r for r in rows if r['post_release_arm_hold']['phase']=='completed']
        self.assertTrue(held);self.assertTrue(resumed)
        first_hold=rows.index(held[0]);self.assertGreater(first_hold,0)
        self.assertTrue(any(r['grasp_flow']['phase']=='released' for r in rows[:first_hold]))
        target=np.asarray(held[0]['post_release_arm_hold']['target_joint_rad'])
        np.testing.assert_array_equal(target,rows[first_hold-1]['applied'][:6])
        for r in held:
            self.assertEqual(r['grasp_flow']['phase'],'released')
            np.testing.assert_array_equal(r['applied'][:6],target)
            self.assertEqual(r['grasp_flow']['idle_arm_side'],'left')
            self.assertTrue(r['grasp_flow']['idle_arm_held'])
        self.assertGreater(np.ptp([r['applied'][7] for r in held]),.01)
        self.assertGreater(np.ptp([r['gripper_command'][0]['position_m'] for r in held]),.001)
        self.assertGreater(max(r['applied'][0] for r in resumed),target[0]+.1)
        self.assertEqual(result['post_release_arm_hold']['phase'],'completed')
        # 左臂实际0x155..0x157载荷逐周期吻合；等待期间六轴不能夹杂预测微动。
        for cid,pair in ((0x155,(0,1)),(0x156,(2,3)),(0x157,(4,5))):
            frames=[p for c,p in arms[0].frames if c==cid]
            self.assertEqual(len(frames),len(rows))
            for payload,row in zip(frames,rows):
                wire=np.array([int.from_bytes(payload[i:i+4],'big',signed=True)/1000 for i in (0,4)])
                np.testing.assert_allclose(wire,np.rad2deg(np.asarray(row['applied'])[list(pair)]),atol=.000500001)

    def test_parallel_grasp_accepts_fresh_chunks_and_bounds_unconfirmed_lift_without_freezing_both_arms(self):
        code,result,rows,arms=self.run_case(duration=26.,measured=True,contact=True,grasp=True,
            grasp_release=True,grasp_release_commit=.3,grasp_release_confirm=.1,grasp_closing_intent=True,
            grasp_parallel=True,monotonic_request=True,initial_openings=(.048,.02),model_effort_targets=(-.4,-.25))
        self.assertEqual(code,0,result.get('error'))
        phases=[r['grasp_flow']['phase'] for r in rows]
        for phase in ['preclosing','acquiring','holding','releasing','released']:self.assertIn(phase,phases)
        guarded=[r for r in rows if r['grasp_flow']['pregrasp_motion_guard_active']]
        self.assertTrue(guarded);self.assertTrue(all(not r['grasp_flow']['blocks_motion'] for r in rows))
        self.assertGreater(len({r['chunk_sequence'] for r in guarded}),3)
        self.assertGreater(np.ptp([r['applied'][0] for r in guarded]),.01)
        for row in guarded:
            ceiling=np.asarray(row['grasp_flow']['pregrasp_height_ceiling_mm'])
            self.assertTrue(np.all(heights(np.asarray(row['applied'])[:6])<=ceiling+1e-6))
        self.assertTrue(any(r['grasp_flow']['pregrasp_motion_scale']<1 for r in guarded))
        previous=np.asarray(result['initial_actual'])
        for row in rows:
            self.assertLessEqual(np.max(abs(np.asarray(row['applied'])[JOINTS]-previous[JOINTS])),
                                 np.deg2rad(result['guard']['joint_velocity_deg_s'])*.021+1e-9)
            self.assertLessEqual(row['gripper_command'][0]['effort_nm'],1.)
            previous=np.asarray(row['applied'])
        self.assertLess(result['pregrasp_kinematics_verification']['max_xyz_error_mm'],1e-9)

    def test_parallel_bad_kinematics_refuses_before_any_motion(self):
        code,result,rows,arms=self.run_case(duration=26.,measured=True,contact=True,grasp=True,
            grasp_closing_intent=True,grasp_parallel=True,bad_kinematics=True,monotonic_request=True,
            initial_openings=(.048,.02),model_effort_targets=(-.4,-.25))
        self.assertEqual(code,1);self.assertIn('正解与驱动',result['error'])
        self.assertEqual(result['motion_cycles'],0);self.assertFalse(rows)
        self.assertTrue(all(not any(cid in (0x151,0x155,0x156,0x157,0x159) for cid,_ in arm.frames) for arm in arms))

    def test_gripper_only_flow_holds_then_follows_model_release_without_joint_region(self):
        code,result,rows,arms=self.run_case(duration=26.,measured=True,contact=True,grasp=True,
            grasp_release=True,monotonic_request=True,initial_openings=(.048,.02),model_effort_targets=(-.3,-.25))
        self.assertEqual(code,0,result.get('error'))
        phases=[r['grasp_flow']['phase'] for r in rows]
        self.assertIn('acquiring',phases);self.assertIn('holding',phases);self.assertIn('released',phases)
        released=[r for r in rows if r['grasp_flow']['phase']=='released']
        self.assertTrue(all(r['grasp_flow']['release_gate']=='model_intent' for r in released))
        self.assertTrue(all(not r['grasp_flow']['release_outcome_automatically_verified'] for r in released))
        self.assertGreater(arms[0].gripper,.055)

    def test_gripper_release_commit_survives_refresh_reclosure_with_original_execution_limits(self):
        for commit in (0.,.3):
            code,result,rows,arms=self.run_case(duration=26.,measured=True,contact=True,grasp=True,
                grasp_release=True,grasp_release_commit=commit,grasp_release_confirm=.1,
                grasp_release_rebound=True,refresh_seconds=.2,monotonic_request=True,
                grasp_closing_intent=True,initial_openings=(.048,.02),model_effort_targets=(-.4,-.25))
            self.assertEqual(code,0,result.get('error'))
            committed=[r for r in rows if r['grasp_flow']['phase']=='releasing']
            if commit==0.:
                self.assertFalse(committed)
                continue
            self.assertGreater(len(committed),10)
            rebound=[r for r in committed if r['chunk_desired'][14]<-.1]
            self.assertTrue(rebound)
            self.assertTrue(all(abs(r['desired'][6]-(.060+RAW_CLOSED[0]))<1e-9 for r in rebound))
            self.assertTrue(all(r['desired'][14]==0. for r in rebound))
            self.assertTrue(all(not r['grasp_flow']['blocks_motion'] for r in committed))
            self.assertTrue(all(not r['grasp_flow']['release_outcome_automatically_verified'] for r in committed))
            self.assertGreater(max(r['gripper_command'][0]['position_m'] for r in committed),.055)
            self.assertGreater(committed[-1]['applied'][1]-committed[0]['applied'][1],.01)
            self.assertGreater(committed[-1]['applied'][8]-committed[0]['applied'][8],.01)
            self.assertGreater(len({r['chunk_sequence'] for r in committed}),1)
            self.assertTrue(all(r['gripper_command'][0]['effort_nm']<=1. for r in rows))
            previous=np.asarray(result['initial_actual']);last_time=None
            for row in rows:
                dt=min(.04,max(.001,row['motion_elapsed_s']-last_time)) if last_time is not None else .02
                applied=np.asarray(row['applied'])
                self.assertLessEqual(np.max(abs(applied[JOINTS]-previous[JOINTS])),
                                     np.deg2rad(result['guard']['joint_velocity_deg_s'])*dt+1e-9)
                self.assertLessEqual(abs(applied[6]-previous[6]),result['guard']['gripper_velocity_mm_s']/1000*dt+1e-9)
                self.assertLessEqual(abs(applied[14]-previous[14]),dt+1e-9)
                previous=applied;last_time=row['motion_elapsed_s']
        code,result,rows,_=self.run_case(duration=committed[0]['motion_elapsed_s']+.1,
            measured=True,contact=True,grasp=True,grasp_release=True,grasp_release_commit=.3,
            grasp_release_confirm=.1,grasp_release_rebound=True,refresh_seconds=.2,monotonic_request=True,
            grasp_closing_intent=True,initial_openings=(.048,.02),model_effort_targets=(-.4,-.25))
        self.assertEqual(code,1)
        self.assertIn('释放执行窗口尚未结束',result['error'])
        self.assertEqual(result['grasp_flow_final_phase'],'releasing')
        self.assertEqual(rows[-1]['grasp_flow']['phase'],'releasing')

    def test_closing_position_flow_acquires_when_model_never_enters_calibration_window(self):
        code,result,rows,arms=self.run_case(duration=26.,measured=True,contact=True,grasp=True,
            grasp_release=True,grasp_closing_intent=True,monotonic_request=True,
            initial_openings=(.048,.02),model_effort_targets=(-.4,-.25))
        self.assertEqual(code,0,result.get('error'))
        phases=[r['grasp_flow']['phase'] for r in rows]
        for phase in ('await_closing','acquiring','holding','released'):self.assertIn(phase,phases)
        self.assertTrue(all(not r['grasp_flow']['absolute_opening_gate_applied'] for r in rows))
        held=[r for r in rows if r['grasp_flow']['blocks_motion']]
        self.assertTrue(held)
        self.assertLess(np.max(np.ptp(np.asarray([r['applied'] for r in held])[:,JOINTS],axis=0)),1e-12)
        self.assertGreater(arms[0].gripper,.055)
        progress=[p for p in result['test_grasp_progress'] if p['phase']=='acquiring']
        self.assertGreater(len(progress),3)
        self.assertGreater(np.ptp([p['command_can_mm'] for p in progress]),1.)
        self.assertLessEqual(np.max(np.diff([p['updated_monotonic_ns'] for p in progress]))/1e9,.24)

    def test_latched_target_survives_later_raw_prediction_overshoot_in_real_executor(self):
        options=dict(duration=26.,measured=True,contact=True,grasp=True,grasp_closing_intent=True,
                     monotonic_request=True,initial_openings=(.048,.02),
                     model_effort_targets=(-.4,-.25),grasp_holding_request=-.5)
        old_code,old_result,_,_=self.run_case(**options)
        self.assertEqual(old_code,1)
        self.assertIn('模型闭合负载目标超出',old_result['error'])
        code,result,rows,arms=self.run_case(**options,grasp_retain_latched=True)
        self.assertEqual(code,0,result.get('error'))
        limited=[r for r in rows if r['grasp_flow']['model_effort_overshoot_ignored']]
        self.assertTrue(limited)
        self.assertTrue(all(abs(r['applied'][14]+.4)<1e-9 for r in limited))
        self.assertTrue(all(r['gripper_command'][0]['effort_nm']<=1. for r in rows))
        self.assertEqual(result['grasp_flow_final_phase'],'holding')

    def test_grasp_freezes_policy_time_then_resumes_only_on_new_observation(self):
        code,result,rows,arms=self.run_case(duration=26.,measured=True,contact=True,grasp=True,
            monotonic_request=True,initial_openings=(.048,.02),model_effort_targets=(-.3,-.25))
        self.assertEqual(code,0,result.get('error'))
        held=[r for r in rows if r['grasp_flow']['blocks_motion']]
        self.assertGreater(len(held),15)
        self.assertLess(np.ptp([r['elapsed_s'] for r in held[1:]]),1e-9)
        held_joints=np.array([r['applied'] for r in held])[:,JOINTS]
        self.assertLess(np.max(np.ptp(held_joints,axis=0)),1e-12)
        holding=[r for r in rows if r['grasp_flow']['phase']=='holding']
        self.assertTrue(holding)
        self.assertGreater(holding[0]['motion_elapsed_s'],held[-1]['motion_elapsed_s'])
        self.assertTrue(result['held_chunk_sequences'])
        self.assertTrue(any(r['applied'][0]>.5 for r in holding))
        self.assertTrue(all(r['gripper_command'][0]['contact_phase']=='disabled' for r in rows))
        previous=np.asarray(result['initial_actual'])
        for row in rows:
            now=np.asarray(row['applied'])
            self.assertLessEqual(np.max(abs(now[JOINTS]-previous[JOINTS])),
                                 np.deg2rad(result['guard']['joint_velocity_deg_s'])*.021+1e-12)
            previous=now

    def test_grasp_can_never_resume_on_observation_at_confirmation_barrier(self):
        code,result,rows,arms=self.run_case(duration=26.,measured=True,contact=True,grasp=True,
            monotonic_request=True,grasp_stale_resume=True,initial_openings=(.048,.02),model_effort_targets=(-.3,-.25))
        self.assertEqual(code,1)
        self.assertIn('等待新观测和推理超时',result['error'])
        self.assertFalse(any(r['grasp_flow']['phase']=='holding' for r in rows))

    def test_grasp_target_outside_calibration_stops_instead_of_lifting(self):
        code,result,rows,arms=self.run_case(duration=4.,measured=True,contact=True,grasp=True,
            monotonic_request=True,initial_openings=(.048,.02),model_effort_targets=(-1.04,-.25))
        self.assertEqual(code,1)
        self.assertIn('目标超出实测标定范围',result['error'])
        self.assertFalse(any(r['grasp_flow']['phase']=='holding' for r in rows))

    def test_grasp_no_contact_cannot_be_reported_as_timed_success(self):
        code,result,rows,arms=self.run_case(duration=28.,measured=True,contact=True,grasp=True,
            monotonic_request=True,grasp_no_force=True,initial_openings=(.048,.02),model_effort_targets=(-.3,-.25))
        self.assertEqual(code,1)
        self.assertIn('未建立稳定夹持',result['error'])
        self.assertFalse(any(r['grasp_flow']['phase']=='holding' for r in rows))

    def test_grasp_preserves_locked_right_arm_and_gripper(self):
        code,result,rows,arms=self.run_case(duration=26.,measured=True,contact=True,grasp=True,
            monotonic_request=True,execution_mode='left_hold_right',initial_openings=(.048,.02),model_effort_targets=(-.3,-.25))
        self.assertEqual(code,0,result.get('error'))
        self.assertTrue(any(r['grasp_flow']['phase']=='holding' for r in rows))
        self.assertTrue(all(np.max(abs(np.asarray(r['applied'])[7:13]))<1e-12 for r in rows))
        self.assertTrue(all(r['gripper_command'][1]['position_m']==.02 for r in rows))

    def test_contact_assist_is_applied_after_limiter_and_preserves_model_torque_and_right_arm(self):
        code,result,rows,arms=self.run_case(duration=3.,measured=True,contact=True,
            initial_openings=(.0441,.02),model_effort_targets=(-.4,-.25))
        self.assertEqual(code,0,result.get('error'))
        self.assertEqual(result['trajectory_journal']['durable_cycles'],len(rows))
        self.assertIn('contact_assist',result['gripper_control'])
        self.assertTrue(any(r['gripper_command'][0]['position_correction_mm']>0 for r in rows))
        for row in rows:
            left,right=row['gripper_command']
            self.assertEqual(left['target_measured_effort_nm'],row['applied'][14])
            self.assertGreaterEqual(left['position_m'],.0436)
            self.assertEqual(right['position_m'],.02)
            self.assertEqual(right['contact_phase'],'disabled')
        wire=[data for cid,data in arms[0].frames if cid==0x159]
        self.assertEqual([int.from_bytes(p[:4],'big',signed=True) for p in wire],
                         [round(r['gripper_command'][0]['position_m']*1e6) for r in rows])

    def test_ten_seconds_refresh_does_not_reset_excursion_or_velocity_limits(self):
        code,result,rows,arms=self.run_case()
        self.assertEqual(code,0);self.assertTrue(result['passed'])
        self.assertGreater(result['accepted_chunk_count'],20)
        self.assertGreater(result['command_span_seconds'],9.9)
        self.assertLessEqual(result['command_span_seconds'],10)
        initial=np.array(result['initial_actual']);previous=initial.copy();last=None
        for row in rows:
            p=np.array(row['applied']);dt=.02 if last is None else row['elapsed_s']-last
            # elapsed_s 是当前动作块时刻，跨块会重置；控制器全局速度限幅仍不可重置。
            self.assertLessEqual(np.max(abs(p[JOINTS]-initial[JOINTS])),np.deg2rad(result['guard']['joint_excursion_deg'])+1e-12)
            self.assertLessEqual(np.max(abs(p[GRIPPERS]-initial[GRIPPERS])),result['guard']['gripper_excursion_mm']/1000+1e-12)
            self.assertLessEqual(np.max(abs(p[JOINTS]-previous[JOINTS])),np.deg2rad(result['guard']['joint_velocity_deg_s'])*.021+1e-12)
            self.assertLessEqual(np.max(abs(p[GRIPPERS]-previous[GRIPPERS])),result['guard']['gripper_velocity_mm_s']/1000*.021+1e-12)
            previous=p;last=row['elapsed_s']

    def test_alternating_chunks_are_blended_without_resetting_velocity_limit(self):
        code,result,rows,arms=self.run_case(alternate=True)
        self.assertEqual(code,0);self.assertTrue(result['passed'])
        self.assertEqual(result['chunk_transition_seconds'],.3)
        self.assertGreater(result['accepted_chunk_count'],20)
        self.assertGreater(result['max_chunk_seam_offset_deg'],5)
        self.assertGreater(result['blended_chunk_count'],0)
        self.assertGreater(result['blended_cycles'],0)
        previous=np.array(result['initial_actual'])
        for row in rows:
            applied=np.asarray(row['applied'])
            self.assertLessEqual(row['transition_weight'],1.)
            self.assertGreaterEqual(row['transition_weight'],0.)
            self.assertLessEqual(np.max(abs(applied[JOINTS]-previous[JOINTS])),
                                 np.deg2rad(result['guard']['joint_velocity_deg_s'])*.021+1e-12)
            previous=applied

    def test_monotonic_request_fields_drive_handoff_and_reference(self):
        code,result,rows,arms=self.run_case(monotonic_request=True,duration=3.)
        self.assertEqual(code,0);self.assertTrue(result['passed'])
        self.assertGreater(result['command_span_seconds'],2.9)
        self.assertGreaterEqual(min(row['source_age_ms'] for row in result['accepted_chunks']),0.)

    def test_duration_above_ten_seconds_runs_to_requested_span(self):
        code,result,rows,arms=self.run_case(duration=12.)
        self.assertEqual(code,0);self.assertTrue(result['passed'])
        self.assertGreater(result['command_span_seconds'],11.9)
        self.assertLessEqual(result['command_span_seconds'],12.)

    def test_stream_interruption_stops_before_two_seconds(self):
        code,result,rows,arms=self.run_case(refresh=False)
        self.assertEqual(code,1);self.assertFalse(result['passed'])
        self.assertIn('未及时收到新鲜动作块',result['error'])
        self.assertGreater(result['motion_cycles'],0)
        self.assertLess(result['command_span_seconds'],1.7)

    def test_one_expired_observation_is_rejected_then_fresh_chunks_continue(self):
        code,result,rows,arms=self.run_case(duration=3.,stale_refresh='once',measured=True)
        self.assertEqual(code,0,result.get('error'))
        self.assertEqual(result['rejected_chunk_count'],1)
        self.assertGreater(result['rejected_chunks'][0]['source_age_ms'],400.)
        self.assertNotIn(1,[r['chunk_sequence'] for r in rows])
        self.assertIn(2,[r['chunk_sequence'] for r in rows])
        self.assertTrue(all(abs(r['applied'][0])<1e-12 for r in rows))
        self.assertGreater(result['command_span_seconds'],2.9)
        self.assertEqual(result['gripper_control']['effort_nm'],[1.,1.])

    def test_expired_output_is_rejected_even_when_observation_is_under_400ms(self):
        code,result,rows,arms=self.run_case(duration=3.,stale_refresh='output_once')
        self.assertEqual(code,0,result.get('error'))
        record=result['rejected_chunks'][0]
        self.assertLess(record['source_age_ms'],400.)
        self.assertGreater(record['output_age_ms'],150.)
        self.assertNotIn(1,[r['chunk_sequence'] for r in rows])

    def test_repeated_stale_chunks_cannot_extend_last_valid_actions(self):
        code,result,rows,arms=self.run_case(duration=3.,stale_refresh='always')
        self.assertEqual(code,1)
        self.assertIn('未及时收到新鲜动作块',result['error'])
        self.assertGreater(result['rejected_chunk_count'],1)
        self.assertLess(result['command_span_seconds'],1.7)
        self.assertTrue(all(r['chunk_sequence']==0 for r in rows))

    def test_future_timestamp_still_stops_instead_of_being_skipped(self):
        code,result,rows,arms=self.run_case(duration=3.,stale_refresh='future_once')
        self.assertEqual(code,1)
        self.assertIn('来自未来',result['error'])
        self.assertEqual(result['rejected_chunk_count'],0)

    def test_stale_first_observation_never_sends_motion(self):
        code,result,rows,arms=self.run_case(stale_first=True)
        self.assertEqual(code,1);self.assertEqual(result['motion_cycles'],0);self.assertFalse(rows)
        for arm in arms:self.assertTrue(all(cid==0x472 for cid,payload in arm.frames))

    def test_closed_gripper_extrapolation_runs_with_zero_opening_and_physical_joint_limits(self):
        code,result,rows,arms=self.run_case(negative_gripper=True)
        self.assertEqual(code,0);self.assertTrue(result['passed'])
        self.assertGreater(result['command_span_seconds'],9.9)
        self.assertTrue(all(int.from_bytes(payload[:4],'big',signed=True)==0
                            for cid,payload in arms[0].frames if cid==0x159))
        for row in rows:
            applied=np.asarray(row['applied'])
            self.assertTrue(np.all(applied[JOINTS]>=np.tile(LOWER,2)))
            self.assertTrue(np.all(applied[JOINTS]<=np.tile(UPPER,2)))

    def test_measured_force_targets_persist_across_timed_chunk_refresh(self):
        code,result,rows,arms=self.run_case(duration=3.,measured=True)
        self.assertEqual(code,0,result.get('error'))
        self.assertGreater(result['accepted_chunk_count'],5)
        self.assertEqual(result['gripper_control']['mode'],'measured_effort_tracking')
        for row in rows:
            self.assertEqual(len(row['applied']),16)
            for record in row['gripper_command']:
                self.assertAlmostEqual(record['target_measured_effort_nm'],-.25)
                self.assertAlmostEqual(record['tracking_error_nm'],0.)

    def test_can_feedback_and_initial_hold_use_inverse_position_mapping(self):
        code,result,rows,arms=self.run_case(duration=1.,measured=True,initial_openings=(.0004,.0001))
        self.assertEqual(code,0,result.get('error'))
        np.testing.assert_allclose(np.asarray(result['initial_actual'])[GRIPPERS],[-.0014,-.0010],atol=1e-15)
        for arm,expected in zip(arms,(400,100)):
            payloads=[payload for cid,payload in arm.frames if cid==0x159]
            self.assertTrue(payloads)
            self.assertTrue(all(int.from_bytes(payload[:4],'big',signed=True)==expected for payload in payloads))
        for row in rows:
            for record in row['gripper_command']:
                self.assertAlmostEqual(record['position_gap_m'],0.,places=12)

    def test_sustained_large_torque_error_runs_to_requested_duration(self):
        code,result,rows,arms=self.run_case(duration=300.,measured=True,gripper_effort=[.5,.5],model_effort_targets=(-.8,.5))
        self.assertEqual(code,0,result.get('error'))
        self.assertTrue(result['passed'])
        self.assertGreater(result['command_span_seconds'],299.9)
        self.assertLessEqual(result['command_span_seconds'],300.)
        self.assertGreater(result['accepted_chunk_count'],900)
        self.assertEqual(result['gripper_control']['tracking_error_handling'],'control_and_log_only')
        for arm_index in (0,1):
            sustained=[r['motion_elapsed_s'] for r in rows if r['gripper_command'][arm_index]['tracking_error_abs_nm']>.30]
            self.assertGreater(sustained[-1]-sustained[0],1.)
            self.assertTrue(all(int.from_bytes(data[4:6],'big')<=500
                for cid,data in arms[arm_index].frames if cid==0x159))

    def test_one_nm_default_and_independent_position_torque_statistics(self):
        code,result,rows,arms=self.run_case(duration=3.,measured=True,model_effort_targets=(-.8,.5))
        self.assertEqual(code,0,result.get('error'))
        self.assertEqual(result['gripper_control']['effort_nm'],[1.,1.])
        for index,side in enumerate(('left','right')):
            payloads=[data for cid,data in arms[index].frames if cid==0x159]
            self.assertTrue(payloads)
            self.assertTrue(all(int.from_bytes(data[4:6],'big')<=1000 for data in payloads))
            summary=result['gripper_coordination']['sides'][side]
            self.assertEqual(summary['samples'],result['motion_cycles'])
            self.assertLess(summary['position_error_mae_mm'],1e-9)
            self.assertGreater(summary['position_near_goal']['effort_error_mae_nm'],.2)
            self.assertEqual(summary['command_effort_cap_nm'],1.)
        self.assertEqual(result['gripper_coordination']['sides']['left']['command_effort_max_nm'],1.)

    def test_joint5_target_stays_inside_actual_readback_with_per_joint_margin(self):
        code,result,rows,arms=self.run_case(duration=3.,joint5_at_limit=True,joint5_driver_upper=(60.,70.))
        self.assertEqual(code,0,result.get('error'))
        self.assertGreater(result['command_span_seconds'],2.9)
        for index,cap in ((4,55.),(11,65.)):
            self.assertTrue(all(np.rad2deg(row['applied'][index])<=cap+1e-9 for row in rows))
            self.assertAlmostEqual(np.rad2deg(rows[-1]['applied'][index]),cap)
        self.assertAlmostEqual(np.rad2deg(result['joint_command_upper_rad'][4]),55.)
        self.assertAlmostEqual(np.rad2deg(result['joint_command_upper_rad'][10]),65.)

    def test_position_and_per_arm_effort_reach_can_across_chunks(self):
        code,result,rows,arms=self.run_case(duration=3.,gripper_effort=[1.2,.8])
        self.assertEqual(code,0);self.assertGreater(result['accepted_chunk_count'],5)
        self.assertEqual(result['gripper_control']['effort_nm'],[1.2,.8])
        for index,effort in enumerate((1200,800)):
            payloads=[payload for cid,payload in arms[index].frames if cid==0x159]
            self.assertGreater(len(set(payload[:4] for payload in payloads)),1)
            self.assertTrue(all(int.from_bytes(payload[4:6],'big')==effort for payload in payloads))
            self.assertTrue(all(payload[6:]==bytes((1,0)) for payload in payloads))
            for row in rows:
                self.assertEqual(row['gripper_command'][index]['effort_nm'],effort/1000)
                self.assertEqual(row['gripper_feedback'][index]['effort_nm'],-.25)

if __name__=='__main__':unittest.main()
