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
from pi05_transport_grip import ApproachSettleGate, TransportGripHold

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
    def test_finite_bounded_options_and_sources(self):
        for key in PARAMS:
            for value in [0, True, None, float('nan'), 10000]:
                with self.assertRaises(ValueError):validate_progress({**PARAMS,key:value})
        for sample in (feedback(.9,1),feedback(1.01,1),dict(feedback(1,1),status=65)):
            with self.assertRaises(ValueError):feedback_time(sample,1.)

    def test_closed_start_never_squeezes_or_rearms_after_opening(self):
        for i,phase in enumerate(['left_banana','right_lift']):
            p=FlowProgress(PARAMS)
            def apply(mm):return p.guard_start(state(mm),state(2),state(2),phase,'await_closing','await_open')
            target,held=apply(0)
            self.assertEqual(held,i)
            self.assertEqual(target[6+i*7],state(2)[6+i*7])
            self.assertIsNone(apply(10)[1])
            self.assertIsNone(apply(0)[1])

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

    def test_no_timer_release_after_mid_window_motion(self):
        gate=ApproachSettleGate(preopen_mm=50)
        for n in range(31):
            a=state(70)
            if n==23:a[7]=np.deg2rad(1.8)
            self.assertFalse(gate.update(now=n*.02,actual=a,command=state(70),desired=state(1),active=True))
        self.assertTrue(gate.update(now=.81,actual=state(70),command=state(70),desired=state(1),active=True))
        gate.update(now=.83,actual=state(12),command=state(10),desired=state(70),active=True)
        self.assertFalse(gate.released)

    def test_gate_requires_configured_closing_sign(self):
        gate=ApproachSettleGate(preopen_mm=50,closing_sign=1)
        for n in range(55):
            target=state(1)
            if n>=32:target[15]=.3
            gate.update(now=n*.02,actual=state(70),command=state(70),desired=target,active=True)
            if n<32:self.assertIsNone(gate.hold_at)
        self.assertTrue(gate.released)

    def test_approach_corrects_overshoot_without_arming_close(self):
        gate=ApproachSettleGate(preopen_mm=50)
        def apply(t,opening,issued,wanted,intent):
            desired=state(wanted)
            ok=gate.update(now=t,actual=state(opening),command=state(issued),
                           desired=desired,model=state(intent),active=True)
            if not ok:return issued
            return round((gate.limit_opening(desired)[13]-RAW_CLOSED[1])*1000,3)
        self.assertEqual(apply(0,43,55,106,74),74)
        for i in range(1,120):
            self.assertEqual(apply(i*.02,99.4,100,40,72),72)
            self.assertIsNone(gate.blocked_since)
            self.assertFalse(gate.released)
        self.assertEqual(apply(2.40,72,72,19,43),72)
        self.assertIsNone(gate.blocked_since)
        self.assertEqual(apply(2.42,72,72,19,19),72)
        self.assertEqual(gate.blocked_since,2.42)
        self.assertEqual(apply(2.44,72,72,10,65),65)
        self.assertIsNone(gate.blocked_since)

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

    def test_near_close_requires_independent_chunks_and_respects_reopening(self):
        gate=ApproachSettleGate(preopen_mm=50)
        def tick(n,seq,mm=38,indices=(4,5),sign=-1):
            actions=np.tile(state(mm),(16,1))
            for j in indices:
                actions[j]=state(12)
                actions[j,15]=sign*.35
            gate.update(now=n*.02,actual=state(51),command=state(50),desired=state(mm),
                        model=state(mm),active=True,actions=actions,elapsed=.24,sequence=seq)
        for n in range(19):tick(n,1)
        self.assertFalse(gate.grasp_requested)
        tick(19,2,indices=(5,))
        tick(20,3,indices=(6,7))
        tick(21,4,sign=1)
        tick(22,5)
        tick(23,7)
        self.assertFalse(gate.grasp_requested)
        tick(24,8)
        self.assertIsNotNone(gate.hold_at)
        tick(25,9,mm=72)
        self.assertIsNone(gate.hold_at)
        self.assertFalse(gate.released)
        for n in range(26,60):
            tick(n,10+(n-26)//5,mm=38 if n%5<4 else 23)
        self.assertTrue(gate.released)

    def test_forecast_cannot_force_close_moving_arm(self):
        gate=ApproachSettleGate(preopen_mm=50)
        actions=np.tile(state(10),(16,1))
        with self.assertRaisesRegex(ValueError,'右臂接近未稳定'):
            for n in range(120):
                desired=state(39)
                desired[7]=.08 if n%2 else 0.
                gate.update(now=n*.02,actual=state(51),command=state(50),desired=desired,
                            active=True,actions=actions,elapsed=.24,sequence=n//6)
                self.assertFalse(gate.released)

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

    def test_no_synthetic_model_close_or_single_outlier(self):
        g=TransportGripHold(CFG['transport_grip'],closing_sign=-1)
        g.target=state(60)
        actions=np.tile(state(60),(16,1));actions[10]=state(.6)
        np.testing.assert_array_equal(g.model_empty_goal(actions),g.target[g.indices])
        actions[11]=state(.7);actions[11,15]=.2
        np.testing.assert_array_equal(g.model_empty_goal(actions),g.target[g.indices])
        actions[11,15]=-.2
        np.testing.assert_array_equal(g.model_empty_goal(actions),actions[10,g.indices])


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
