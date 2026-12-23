"""双臂全流程进展保护、单帧预取与常驻模型隔离。仅使用离线输入。"""
import json
import tempfile
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

import run_pi05_real_timed as runner
from load_checkpoint17999_policy import load_policy
from pi05_async_inference import AsyncChunkPipeline
from pi05_chunk_guard import RAW_CLOSED
from pi05_flow_progress import FlowProgress, feedback_time, validate_progress
from pi05_grasp_flow import GraspFlow
from pi05_gripper_control import MeasuredEffortControl
from pi05_transport_grip import grasp_intent, limit_grasp_opening, TransportGripHold

ROOT = Path(__file__).resolve().parents[2]
CFG = json.loads((ROOT/'config/pi05_grasp_flow_banana_box.gripper.v1.json').read_text())
PARAMS = CFG['progress_control']
CAL = json.loads((ROOT/'config/pi05_gripper_contact_banana.actual.v2.json').read_text())


def state(mm):
    a = np.zeros(16)
    a[[6, 13]] = RAW_CLOSED + mm/1000
    a[14:] = -.3
    return a


def feedback(t, mm, effort=.1):
    return dict(status=64, source_monotonic_ns=round(t*1e9), position_m=mm/1000, effort_nm=effort)


class ProgressTests(unittest.TestCase):
    def test_profile_versions_and_required_safeguards(self):
        for override in [{'schema_version':'piper_grasp_flow/1'}, {'closing_intent_min_chunks':1},
                         {'stable_seconds':.4}, {'stable_opening_span_mm':.3},
                         {'progress_control':dict(PARAMS,preopen_mm=50)}]:
            with self.subTest(override=override), self.assertRaises(ValueError):
                GraspFlow({**CFG,**override},CAL)
        for override in [{'arm_opening_mm':4.}, {'arm_opening_mm':50.},
                         {'schema_version':'piper_transport_grip/1'},
                         {'stable_seconds':.3}, {'stable_opening_span_mm':.5}]:
            with self.subTest(override=override), self.assertRaises(ValueError):
                TransportGripHold({**CFG['transport_grip'],**override},closing_sign=-1)

    def test_finite_bounded_options_and_sources(self):
        for key in PARAMS:
            for value in [0, True, None, float('nan'), 10000]:
                with self.assertRaises(ValueError):validate_progress({**PARAMS,key:value})
        for sample in (feedback(.9,1),feedback(1.01,1),dict(feedback(1,1),status=65)):
            with self.assertRaises(ValueError):feedback_time(sample,1.)

    def test_both_sides_stop_on_persistent_errors_only(self):
        for side in [0,1]:
            for issued,actual in [(70,5),(2,26)]:
                p=FlowProgress(PARAMS)
                for n in range(16):
                    t=n*.02
                    p._gripper(side,t,feedback(t,actual),state(issued),n!=7)
                with self.assertRaisesRegex(ValueError,'停滞'):
                    for n in range(16,26):
                        p._gripper(side,n*.02,feedback(n*.02,actual),state(issued),True)
            p=FlowProgress(PARAMS)
            for n in range(30):
                p._gripper(side,n*.02,feedback(n*.02,5+n),state(70),True)

    def test_grasp_monitor_needs_measured_opening_and_adjacent_predictions_only(self):
        cfg=CFG['transport_grip']
        actions=np.tile(state(35),(16,1))
        actions[2]=state(1.)
        def intent(peak):
            return grasp_intent(actions,.24,state(1.),peak,cfg,-1)
        self.assertFalse(intent(35))
        actions[3]=state(1.)
        self.assertFalse(intent(4.9))
        self.assertTrue(intent(5.))
        self.assertTrue(intent(35))
        actions[2,15]=.1
        self.assertFalse(intent(35))

    def test_opening_overshoot_and_single_frame_noise_do_not_modify_arm(self):
        def adjust(wanted,goal,confirmed):
            v=state(wanted);v[7:13]=np.arange(6)*.1
            out=limit_grasp_opening(v,state(40),state(goal),peak_mm=40,
                                    intent=confirmed,travel_mm=3)
            np.testing.assert_array_equal(v[7:13],out[7:13])
            return round((out[13]-RAW_CLOSED[1])*1000,3)
        self.assertEqual(adjust(104,72,False),72)
        self.assertEqual(adjust(35,1,False),40)
        self.assertEqual(adjust(35,1,True),35)

    def test_empty_close_drive_at_lead_limit(self):
        grip = TransportGripHold(CFG['transport_grip'], closing_sign=-1)
        raw = state(43.5)[13]
        grip.empty_close_target = (3., -.138)
        self.assertFalse(grip.at_empty_close_lead_limit(raw, .0485))
        grip.phase = 'post_release_follow'
        self.assertTrue(grip.at_empty_close_lead_limit(raw, .0485))
        self.assertFalse(grip.at_empty_close_lead_limit(raw, .047))
        for target in [(50., -.138), (3., .1), (3., 0.)]:
            grip.empty_close_target = target
            self.assertFalse(grip.at_empty_close_lead_limit(raw, .0485))
        for measured, keep in [(-.182, True), (-.25, False)]:
            control = MeasuredEffortControl([1., 1.], [-1, -1])
            control.outputs[1] = .18
            payload, record = control.command(raw, 1, target_effort_nm=-.138,
                actual_effort_nm=measured, actual_position_m=.0485, status=64,
                effort_cap_nm=.2, maintain_close_drive=True)
            drive = int.from_bytes(payload[4:6], 'big')
            self.assertEqual(record['empty_close_drive_held'], keep)
            if keep:
                self.assertEqual(drive, 180)
            else:
                self.assertLess(drive, 180)

    def test_right_drive_recovers_from_low_history_with_slew_and_rebases(self):
        c=MeasuredEffortControl([1.,1.],[-1,-1])
        c.outputs[1]=.365;c.errors[1]=4.
        for i in range(16):
            before=c.outputs[1]
            _,r=c.command(.055,1,now=1+i*.02,status=64,actual_position_m=.0047,
                target_effort_nm=.1,actual_effort_nm=.5,rebase_on_change=True,start_opening=i<15)
            self.assertTrue(r['pi_rebased'])
            self.assertLessEqual(abs(c.outputs[1]-before),.020001)
            if i<15:self.assertGreater(c.outputs[1],before)
        self.assertFalse(r['opening_start_control'])
        self.assertEqual(c.outputs[0],1.)

    def test_progress_ignores_waiting_reason_and_small_noise(self):
        p=FlowProgress(PARAMS)
        seq=SimpleNamespace(phase='left_settle',final_ready=False,waiting_for='intent',
                            pending_handoff_at=None,goal=None)
        def check(t,mm):
            p.check(t,state(mm),state(mm),[{},{}],seq,
                    SimpleNamespace(phase='released'),SimpleNamespace(phase='empty_closed'))
        check(0,2)
        check(4,6)
        seq.waiting_for='arrival'
        check(13,5)
        self.assertEqual(p.record['reset_reason'],'gripper')
        with self.assertRaisesRegex(ValueError,'无实测进展'):check(14,6)

    def test_left_needs_continuous_direction_load_and_new_chunk(self):
        f=GraspFlow(CFG,CAL)
        f.configure(initial_can_positions=[.002,.002],excursion_mm=100,speed_limit_mm_s=452)
        def step(i,mm,torque,seq):
            v=state(mm);v[14]=torque;t=1.+i*.02
            f.step(v,v,state(55),[feedback(t,55,0.),{}],previous_can_mm=55.,now=t,dt=.02,sequence=seq)
        step(0,55,-.5,0)
        for i in range(1,6):step(i,52,-.5,1)
        self.assertEqual(f.phase,'await_closing')
        step(6,52,.2,2)
        step(7,52,-.1,3)
        step(8,52.5,-.5,4)
        self.assertFalse(f.closing_sequences)
        for i in range(9,12):step(i,52,-.5,5)
        self.assertEqual(f.phase,'await_closing')
        step(12,52,-.5,6)
        self.assertEqual(f.phase,'preclosing')
        self.assertEqual(len(f.closing_sequences),2)

    def test_unload_requires_fresh_sustained_feedback(self):
        f=GraspFlow(CFG,CAL)
        f.configure(initial_can_positions=[.002,.002],excursion_mm=100,speed_limit_mm_s=452)
        f.phase='releasing';f.release_started=1.;f.release_anchor_mm=41.
        f.release_position_m=state(65)[6];f.release_effort_nm=0.
        for i in range(26):
            t=1.+.02*i
            sample=feedback(t,65, -.9 if i<=17 else .05)
            v=state(65);v[14]=0.
            f.step(v,v,v,[sample,{}],previous_can_mm=65.,now=t,dt=.02)
            if i<23:self.assertEqual(f.phase,'releasing')
        self.assertTrue(f.release_verified)
        self.assertEqual(f.phase,'released')

    def test_trim_only_in_loaded_calibrated_tail(self):
        for torque,reacquire,expected in [(-.89,False,True),(-.1,False,False),
                                          (-1.01,False,False),(-.89,True,False)]:
            f=GraspFlow(CFG,CAL)
            f.configure(initial_can_positions=[.002,.002],excursion_mm=100,speed_limit_mm_s=452)
            v=state(38.03);v[14]=-1.017
            f.ever_stable=reacquire
            f._start(v,38.03,v,1.)
            goal,_=f.step(v,v,v,[feedback(1.02,40.6,torque),{}],previous_can_mm=38.03,now=1.02,dt=.02)
            self.assertEqual(f.trim_active,expected)
            self.assertGreaterEqual(goal[6],state(37.9)[6]-1e-9)
            if expected:self.assertAlmostEqual(goal[6],state(38.028)[6])

    def test_rebase_on_direction_and_thaw_preserves_cap(self):
        c=MeasuredEffortControl([1.,1.],[-1,-1])
        for n,(sign,frozen,rebase) in enumerate([(-1,False,True),(-1,False,False),
                                               (1,False,True),(1,True,False),(1,False,True)]):
            before=c.outputs[1]
            _,r=c.command(.04,1,now=1+n*.02,status=64,actual_position_m=.04,
                          target_effort_nm=.3*sign,actual_effort_nm=.2,freeze=frozen,rebase_on_change=True)
            self.assertEqual(r['pi_rebased'],rebase)
            self.assertLessEqual(abs(before-c.outputs[1]),.020001)
            self.assertLessEqual(r['effort_nm'],1.)


class SchedulingTests(unittest.TestCase):
    def test_prefetch_rechecks_after_barrier_and_drops_superseded_frames(self):
        first=threading.Event();ready=threading.Event();done=threading.Event()
        frames=iter([1,2,3,4]);inferred=[]
        def read(stop):
            v=next(frames,None)
            if v==2:first.wait(1)
            if v is None:
                ready.set();stop.wait(.1)
            return v
        def validate(v):
            if v==1:first.set();ready.wait(1);return False
            return True
        def infer(v):inferred.append(v);done.set()
        pipe=AsyncChunkPipeline(next_observation=read,infer=infer,publish=self.fail,wait_accepted=self.fail,
                                should_stop=lambda:False,prefetch_validator=validate)
        pipe.start()
        try:self.assertTrue(done.wait(2))
        finally:pipe.stop()
        self.assertTrue(pipe.stopped())
        self.assertEqual(inferred,[4])
        self.assertEqual(pipe.statistics()['skipped_observations'],3)

    def test_reader_failure_interrupts_pipeline(self):
        def read(stop):raise ValueError('摘要无效')
        pipe=AsyncChunkPipeline(next_observation=read,infer=self.fail,publish=self.fail,wait_accepted=self.fail,
                                should_stop=lambda:False,prefetch_validator=lambda v:True)
        pipe.start()
        try:
            self.assertTrue(pipe.stop_event.wait(1))
            with self.assertRaisesRegex(ValueError,'摘要无效'):pipe.handoff()
        finally:pipe.stop()

    def test_cache_requires_same_profile_and_rechecks_files(self):
        cfg=json.loads((ROOT/'config/pi05_checkpoint29999_banana20_runtime.json').read_text())
        with tempfile.TemporaryDirectory() as root:
            path=Path(root)/'profile.json';cfg['checkpoint']=root+'/29999'
            path.write_text(json.dumps(cfg))
            with self.assertRaisesRegex(ValueError,'配置变化'):load_policy(path,reuse=(object(),{}))
            with self.assertRaisesRegex(ValueError,'参数文件集合'):load_policy(path,reuse=(object(),cfg))

    def test_reuse_requires_manual_confirmation_and_new_output(self):
        calls=[]
        def run(parser,args,cache):
            calls.append(args.output_dir)
            cache.append('test')
            return 0 if len(calls)==1 else 1
        for reply,count in [('',1),('仅推理 abc',1),('真机运动 abc',2)]:
            calls.clear()
            args=SimpleNamespace(output_dir=Path('/tmp/timed_demo'),duration_seconds=1,inference_only=False)
            with patch.object(runner,'run_once',side_effect=run),patch('builtins.input',return_value=reply), \
                    patch('secrets.token_hex',return_value='abc'),patch.dict('os.environ',PIPER_TIMED_WALL_SECONDS='300'):
                runner.run_sessions(None,args)
            self.assertEqual(len(set(calls)),count)
