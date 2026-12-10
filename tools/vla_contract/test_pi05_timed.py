"""不连接硬件，验证连续动作时长、跨块限幅和观测中断拒绝。"""
from collections import Counter
import hashlib,io,json
from pathlib import Path
import sys,tempfile,unittest
from unittest.mock import patch
import numpy as np
import execute_pi05_timed as controller
from pi05_chunk_guard import JOINTS,GRIPPERS,LOWER,UPPER,RAW_CLOSED,model_state_from_can_feedback
from pi05_timed_guard import project,load_guard
from pi05_pregrasp_motion import flange_transform,heights

class TimedTests(unittest.TestCase):
    def run_case(self,refresh=True,stale_first=False,negative_gripper=False,alternate=False,duration=10.,monotonic_request=False,gripper_effort=None,measured=False,initial_openings=(0.,0.),model_effort_targets=None,joint5_at_limit=False,joint5_driver_upper=(70.,70.),stale_refresh=None,contact=False,grasp=False,grasp_no_force=False,grasp_stale_resume=False,execution_mode='bimanual',grasp_release=False,grasp_closing_intent=False,grasp_retain_latched=False,grasp_holding_request=None,grasp_release_commit=0.,grasp_release_confirm=None,grasp_release_rebound=False,refresh_seconds=.3,grasp_parallel=False,bad_kinematics=False,stage_hold=False,return_hold_config=None,return_hold_resume=False,interpolation_override=None,can_failure_after_cycles=None,async_can_log=False):
        arms=[];sequence=-1;next_refresh=None;output=None;token=None;guard_sha=None;flow_sha=None
        grasp_progress=[]
        guard,_=load_guard()
        original_atomic=controller.atomic
        return_locked_since=None;return_resume_started=False;return_pose=None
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
                self.last_target=None;self.frames=[];self.errors=0;self.limits={};self.tx_count=Counter();self.last_rejected_frame=None
                self.counts=Counter({cid:100 for cid in controller.CORE_FEEDBACK_CAN_IDS});arms.append(self)
            def check(self):pass
            def get_end_pose(self):
                pose=np.r_[flange_transform(np.deg2rad([self.angles[j] for j in range(1,7)]))[:3,3],0.,0.,0.]
                if bad_kinematics:pose[0]+=5.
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
            def target(self,values):controller.Session.target(self,values);self.angles.update(values)
        class Lease:
            def __init__(self,port):pass
            def acquire(self):pass
            def release(self):pass
        def packet():
            nonlocal sequence,return_locked_since,return_resume_started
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
            if return_pose is not None and flow_status.exists():
                progress=json.loads(flow_status.read_text())
                if progress['phase']=='released':
                    actions[:,:6]=return_pose+(.005 if sequence%2 else -.005)
                    if progress.get('return_hold_phase')=='holding':
                        if return_locked_since is None:return_locked_since=clock.elapsed
                        actions[:,6]=.065+RAW_CLOSED[0]  # 等待时夹爪仍能按模型动作。
                        if return_hold_resume and clock.elapsed-return_locked_since>.6:return_resume_started=True
                    if return_resume_started:actions[:,0]=return_pose[0]+.3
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

    def test_stage_hold_remains_locked_when_release_never_completes(self):
        code,result,rows,arms=self.run_case(duration=26.,measured=True,contact=True,grasp=True,
            grasp_closing_intent=True,grasp_parallel=True,monotonic_request=True,
            initial_openings=(.048,.02),model_effort_targets=(-.4,-.25),stage_hold=True)
        self.assertEqual(code,0,result.get('error'))
        self.assertTrue(result['arm_stage_hold']['active'])
        self.assertTrue(all(r['arm_stage_hold']['active'] for r in rows))
        self.assertTrue(all(r['gripper_command'][1]['position_m']==.02 for r in rows))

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
        for index,cap in ((4,57.5),(11,67.5)):
            self.assertTrue(all(np.rad2deg(row['applied'][index])<=cap+1e-9 for row in rows))
            self.assertAlmostEqual(np.rad2deg(rows[-1]['applied'][index]),cap)
        self.assertAlmostEqual(np.rad2deg(result['joint_command_upper_rad'][4]),57.5)
        self.assertAlmostEqual(np.rad2deg(result['joint_command_upper_rad'][10]),67.5)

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
