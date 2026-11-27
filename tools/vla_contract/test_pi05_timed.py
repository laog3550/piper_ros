"""不连接硬件，验证连续动作时长、跨块限幅和观测中断拒绝。"""
from collections import Counter
import hashlib,io,json
from pathlib import Path
import sys,tempfile,unittest
from unittest.mock import patch
import numpy as np
import execute_pi05_timed as controller
from pi05_chunk_guard import JOINTS,GRIPPERS,LOWER,UPPER,RAW_CLOSED
from pi05_timed_guard import project,load_guard

class TimedTests(unittest.TestCase):
    def run_case(self,refresh=True,stale_first=False,negative_gripper=False,alternate=False,duration=10.,monotonic_request=False):
        arms=[];sequence=-1;next_refresh=None;output=None;token=None;guard_sha=None
        guard,_=load_guard()
        original_atomic=controller.atomic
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
                    packet();next_refresh=self.elapsed+.3
        clock=Clock()
        class Bus:
            def recv(self,timeout=0):return None
            def shutdown(self):pass
        class Arm:
            def __init__(self,port,directory):
                self.index=0 if port=='can_left' else 1;self.bus=Bus();self.log=io.StringIO()
                self.angles={j:0. for j in range(1,7)};self.gripper=RAW_CLOSED[self.index]
                self.last_target=None;self.frames=[];self.errors=0;self.limits={};self.tx_count=Counter()
                self.counts=Counter({cid:100 for cid in controller.CORE_FEEDBACK_CAN_IDS});arms.append(self)
            def check(self):pass
            def process(self,frame):raise AssertionError('测试不读取真实 CAN')
            def send(self,cid,payload):
                self.frames.append((cid,bytes(payload)));self.tx_count[f'0x{cid:03X}']+=1
                if cid==0x472:
                    j=payload[0];self.limits[j]={'min_angle_deg':float(np.rad2deg(LOWER[j-1])),
                        'max_angle_deg':float(np.rad2deg(UPPER[j-1]))}
                if cid==0x159:self.gripper=int.from_bytes(payload[:4],'big',signed=True)*1e-6+RAW_CLOSED[self.index]
            def target(self,values):controller.Session.target(self,values);self.angles.update(values)
        class Lease:
            def __init__(self,port):pass
            def acquire(self):pass
            def release(self):pass
        def packet():
            nonlocal sequence
            sequence+=1
            state=np.concatenate([np.r_[np.deg2rad(list(a.angles.values())),a.gripper] for a in arms])
            actions=np.tile(state,(16,1));actions[:,[1,8]]=.5;actions[:,GRIPPERS]=.08
            if alternate:actions[:,[0,7]]=.4 if sequence%2==0 else -.4
            if negative_gripper:actions[:,6]=-.005710126
            path=output.parent/f'actions_{sequence}.npz'
            effective,_,_=project(actions,state,np.tile(LOWER,2),np.tile(UPPER,2),guard['projection_margin_deg'],
                                 gripper_margin_mm=guard.get('gripper_projection_margin_mm'))
            np.savez(path,raw_actions=actions,actions=effective,observed_state=state,execution_mode=np.asarray('bimanual'))
            request={'sequence':sequence,'token':token,'guard_sha256':guard_sha,'execution_mode':'bimanual','actions_path':str(path),
                'actions_sha256':hashlib.sha256(path.read_bytes()).hexdigest(),
                'checkpoint':json.loads((controller.ROOT/'config/pi05_checkpoint17999_runtime.json').read_text())['checkpoint'],
                'reference_timestamp_ns':clock.time_ns(),'oldest_source_timestamp_ns':clock.time_ns()-(500_000_000 if stale_first else 10_000_000),
                'inference_finished_ns':clock.time_ns()}
            if monotonic_request:
                request.update(reference_monotonic_ns=clock.monotonic_ns(),
                    oldest_source_monotonic_ns=clock.monotonic_ns()-10_000_000,
                    inference_finished_monotonic_ns=clock.monotonic_ns())
            original_atomic(output/'request.json',request)
        def atomic(path,value):
            nonlocal token,next_refresh,guard_sha
            original_atomic(path,value)
            if path.name=='ready.json':token=value['token'];guard_sha=value['guard_sha256'];packet()
            if path.name=='started.json':next_refresh=clock.elapsed+.3
        with tempfile.TemporaryDirectory(dir=controller.ROOT/'.offline',prefix='timed_controller_') as directory:
            output=Path(directory)/'controller'
            with patch.object(controller,'ControlledArm',Arm),patch.object(controller,'CanWriterLease',Lease),\
                 patch.object(controller,'recorder_idle'),patch.object(controller,'atomic',atomic),\
                 patch.object(controller,'time',clock),patch.object(sys,'argv',['execute_pi05_timed.py','--output-dir',str(output),'--duration-seconds',str(duration)]),\
                 patch('sys.stdout',new_callable=io.StringIO):
                code=controller.main()
            result=json.loads((output/'result.json').read_text());trajectory=json.loads((output/'trajectory.json').read_text())
        return code,result,trajectory,arms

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

if __name__=='__main__':unittest.main()
