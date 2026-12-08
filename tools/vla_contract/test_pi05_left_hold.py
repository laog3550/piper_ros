"""无硬件验证阶段保持、动作文件绑定及执行器实际生成的 CAN 载荷。"""
from collections import Counter
import hashlib
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from pi05_chunk_guard import (execution_actions,validate,validate_execution_packet,
                             ActionValidationError,LOWER,UPPER,RAW_CLOSED)
import execute_pi05_chunk as controller


class LeftHoldTests(unittest.TestCase):
    def setUp(self):
        self.state=np.zeros(14);self.state[[6,13]]=[-.0017,-.0011]
        self.raw=np.tile(self.state,(16,1));self.raw[:,1]=.2
        self.raw[:,9]=np.deg2rad(4);self.raw[:,13]=.08

    def test_preserves_active_arm_and_rejects_tampered_packets(self):
        effective=execution_actions(self.raw,self.state,'left_hold_right')
        validate_execution_packet(self.raw,effective,self.state,'left_hold_right')
        np.testing.assert_array_equal(effective[:,:7],self.raw[:,:7])
        np.testing.assert_array_equal(effective[:,7:],np.broadcast_to(self.state[7:],(16,7)))
        for dimension in (0,9,13):
            changed=effective.copy();changed[0,dimension]+=.001
            with self.assertRaises(ValueError):validate_execution_packet(self.raw,changed,self.state,'left_hold_right')
        with self.assertRaises(ActionValidationError):validate_execution_packet(self.raw,self.raw,self.state,'bimanual')

    def test_invalid_inactive_values_and_invalid_hold_pose_still_rejected(self):
        for value in (np.nan,np.inf):
            changed=self.raw.copy();changed[0,9]=value
            with self.assertRaises(ValueError):execution_actions(changed,self.state,'left_hold_right')
        invalid_state=self.state.copy();invalid_state[9]=np.deg2rad(4)
        with self.assertRaises(ActionValidationError):validate(execution_actions(self.raw,invalid_state,'left_hold_right'),invalid_state)
        with self.assertRaises(ValueError):execution_actions(self.raw,self.state,'unknown')

    def run_controller(self,mutation=None,execution_mode='left_hold_right',gripper_effort=None,measured=False,freeze_right_gripper=False,right_feedback_effort=-.25):
        initial=self.state.copy()
        # 让执行器的右臂实测值与图像观测相差 0.2°，检查保持目标确实由执行器锁定。
        initial[10]+=np.deg2rad(.2)
        arms=[]
        class Clock:
            elapsed=0.
            def monotonic(self):return self.elapsed
            def time(self):return 1_800_000_000+self.elapsed
            def time_ns(self):return 1_800_000_000_000_000_000+round(self.elapsed*1e9)
            def sleep(self,seconds):self.elapsed+=max(seconds,0.00001)
        clock=Clock()
        class Bus:
            def recv(self,timeout=0):return None
            def shutdown(self):pass
        class Arm:
            def __init__(self,port,directory):
                index=0 if port=='can_left' else 1;offset=index*7
                self.index=index;self.bus=Bus();self.log=io.StringIO();self.errors=0
                self.angles={j:float(np.rad2deg(initial[offset+j-1])) for j in range(1,7)}
                self.gripper=float(initial[offset+6]-RAW_CLOSED[index]);self.last_target=None;self.frames=[]
                self.gripper_effort_nm=-.25 if index==0 else right_feedback_effort;self.gripper_status=0x40
                self.counts=Counter({cid:100 for cid in controller.CORE_FEEDBACK_CAN_IDS})
                self.limits={};self.tx_count=Counter();arms.append(self)
            def check(self):pass
            def process(self,frame):raise AssertionError('测试不会接收实际 CAN 帧')
            def send(self,cid,payload):
                self.frames.append((cid,bytes(payload)));self.tx_count[f'0x{cid:03X}']+=1
                if cid==0x472:
                    j=payload[0];self.limits[j]={'min_angle_deg':float(np.rad2deg(LOWER[j-1])),
                                               'max_angle_deg':float(np.rad2deg(UPPER[j-1]))}
                if cid==0x159 and not (self.index==1 and freeze_right_gripper):
                    self.gripper=int.from_bytes(payload[:4],'big',signed=True)*1e-6
            def target(self,values):
                # 使用真实 Session 的目标编码逻辑，只有传输和反馈被替换。
                controller.Session.target(self,values);self.angles.update(values)
        class Lease:
            def __init__(self,port):pass
            def acquire(self):pass
            def release(self):pass
        with tempfile.TemporaryDirectory(dir=controller.ROOT/'.offline',prefix='left_hold_controller_') as directory:
            output=Path(directory)/'controller'
            argv=['execute_pi05_chunk.py','--output-dir',str(output),'--execution-mode',execution_mode]
            if measured:
                profile=json.loads((controller.ROOT/'config/pi05_checkpoint17999_runtime.json').read_text())
                profile.update(control_mode='position_effort',effort_action_source='follower_next_state')
                profile_path=Path(directory)/'profile.json';profile_path.write_text(json.dumps(profile))
                argv+=['--profile',str(profile_path),'--gripper-feedback-control','--gripper-closing-sign','-1','-1']
            if gripper_effort is not None:argv+=['--gripper-effort-nm',*map(str,gripper_effort)]
            original_atomic=controller.atomic
            def atomic(path,value):
                original_atomic(path,value)
                if path.name!='ready.json':return
                effective=execution_actions(self.raw,self.state,execution_mode)
                packet_mode=execution_mode;request_mode=execution_mode
                if mutation=='mode':request_mode='bimanual'
                if mutation=='right_target':effective[0,9]=.001
                actions_path=output.parent/'actions.npz'
                np.savez(actions_path,raw_actions=self.raw,actions=effective,observed_state=self.state,
                         execution_mode=np.asarray(packet_mode))
                request={'token':value['token'],'execution_mode':request_mode,'actions_path':str(actions_path),
                         'actions_sha256':hashlib.sha256(actions_path.read_bytes()).hexdigest(),
                         'checkpoint':json.loads((controller.ROOT/'config/pi05_checkpoint17999_runtime.json').read_text())['checkpoint'],
                         'reference_timestamp_ns':clock.time_ns(),'oldest_source_timestamp_ns':clock.time_ns()-10_000_000,
                         'inference_finished_ns':clock.time_ns()}
                original_atomic(output/'request.json',request)
            with patch.object(controller,'ControlledArm',Arm),patch.object(controller,'CanWriterLease',Lease),\
                 patch.object(controller,'recorder_idle'),patch.object(controller,'atomic',atomic),\
                 patch.object(controller,'time',clock),patch('pi05_gripper_control.time',clock),patch.object(sys,'argv',argv),\
                 patch('sys.stdout',new_callable=io.StringIO):
                code=controller.main()
            result=json.loads((output/'result.json').read_text())
            trajectory=json.loads((output/'trajectory.json').read_text())
        return code,result,trajectory,arms,initial

    def test_measured_torque_reaches_controller_and_right_goal_is_held(self):
        self.state=np.r_[self.state,[-.25,-.25]]
        self.raw=np.tile(self.state,(16,1));self.raw[:,1]=.2;self.raw[:,15]=2.
        code,result,rows,arms,initial=self.run_controller(measured=True)
        self.assertEqual(code,0,result.get('error'))
        self.assertEqual(result['gripper_control']['mode'],'measured_effort_tracking')
        self.assertEqual(result['gripper_control']['effort_nm'],[1.,1.])
        self.assertEqual(len(result['final_command']),16)
        for row in rows:
            self.assertEqual(row['applied'][15],-.25)
            for record in row['gripper_command']:
                self.assertAlmostEqual(record['target_measured_effort_nm'],-.25)
                self.assertAlmostEqual(record['tracking_error_nm'],0.)
                self.assertLessEqual(record['effort_nm'],1.)
        for arm in arms:
            self.assertTrue(any(cid==0x159 for cid,_ in arm.frames))

    def test_force_packet_without_feedback_control_is_refused_without_motion(self):
        self.state=np.r_[self.state,[-.25,-.25]]
        self.raw=np.tile(self.state,(16,1))
        code,result,rows,arms,initial=self.run_controller()
        self.assertEqual(code,1)
        self.assertIn('维度',result['error'])
        self.assertFalse(rows)
        for arm in arms:self.assertTrue(all(cid==0x472 for cid,_ in arm.frames))

    def test_controller_right_can_targets_constant_and_left_moves_with_limits(self):
        code,result,trajectory,arms,initial=self.run_controller()
        self.assertEqual(code,0)
        self.assertGreater(result['motion_cycles'],0)
        for cid in (0x155,0x156,0x157,0x159):
            payloads=[p for c,p in arms[1].frames if c==cid]
            self.assertTrue(payloads);self.assertEqual(len(set(payloads)),1)
        self.assertGreater(len(set(p for c,p in arms[0].frames if c==0x155)),1)
        np.testing.assert_allclose(result['right_hold']['target_state'],initial[7:14],atol=1e-15)
        self.assertEqual(result['right_hold']['max_commanded_joint_delta_deg'],0)
        self.assertEqual(result['right_hold']['gripper_command_counts'],[0])
        previous=initial.copy();previous_elapsed=None
        for row in trajectory:
            applied=np.array(row['applied'])
            np.testing.assert_allclose(applied[7:13],initial[7:13],atol=1e-15)
            dt=.02 if previous_elapsed is None else row['elapsed_s']-previous_elapsed
            self.assertLessEqual(np.max(abs(applied[:6]-previous[:6])),np.deg2rad(3)*min(.04,dt)+1e-12)
            previous=applied;previous_elapsed=row['elapsed_s']

    def test_controller_refuses_wrong_mode_and_modified_right_targets_without_motion(self):
        for mutation in ('mode','right_target'):
            with self.subTest(mutation=mutation):
                code,result,trajectory,arms,initial=self.run_controller(mutation)
                self.assertEqual(code,1);self.assertEqual(result['motion_cycles'],0)
                self.assertFalse(trajectory)
                for arm in arms:self.assertTrue(all(cid==0x472 for cid,payload in arm.frames))

    def test_controller_blocks_right_target_change_after_limiting_before_any_motion(self):
        original=controller.Limiter
        class BrokenLimiter(original):
            def step(self,desired,dt):
                applied=super().step(desired,dt);applied[9]+=.001;return applied
        with patch.object(controller,'Limiter',BrokenLimiter):
            code,result,trajectory,arms,initial=self.run_controller()
        self.assertEqual(code,1);self.assertEqual(result['motion_cycles'],0)
        self.assertIn('右臂目标偏离',result['error'])
        for arm in arms:self.assertTrue(all(cid==0x472 for cid,payload in arm.frames))

    def test_persistent_direction_difference_is_logged_without_stopping(self):
        self.state=np.r_[self.state,[-.25,-.25]]
        self.raw=np.tile(self.state,(16,1))
        original=controller.Limiter
        class ConflictingLimiter(original):
            def step(self,desired,dt):
                applied=super().step(desired,dt)
                applied[13]=0.  # CAN 为 1.1 mm，右侧当前为 0；与负闭合力矩冲突。
                return applied
        with patch.object(controller,'Limiter',ConflictingLimiter):
            code,result,rows,arms,initial=self.run_controller(execution_mode='bimanual',measured=True,freeze_right_gripper=True)
        self.assertEqual(code,0,result.get('error'))
        self.assertGreater(result['motion_cycles'],0)
        self.assertEqual(result['motion_cycles'],len(rows))
        self.assertTrue(rows[-1]['gripper_command'][1]['direction_persistent'])
        self.assertAlmostEqual(rows[-1]['gripper_command'][1]['tracking_error_nm'],0.)
        self.assertEqual(result['gripper_control']['direction_handling'],'diagnostic_only')
        self.assertEqual(len(arms[0].frames),len(arms[1].frames))

    def test_large_right_tracking_error_completes_and_remains_logged(self):
        self.state=np.r_[self.state,[-.25,-.25]]
        self.raw=np.tile(self.state,(16,1))
        code,result,rows,arms,initial=self.run_controller(execution_mode='bimanual',measured=True,
            gripper_effort=[.5,.5],right_feedback_effort=.2)
        self.assertEqual(code,0,result.get('error'))
        self.assertEqual(result['gripper_control']['tracking_error_handling'],'control_and_log_only')
        self.assertGreater(result['motion_cycles'],0)
        self.assertGreater(rows[-1]['gripper_command'][1]['tracking_error_abs_nm'],.30)
        for arm in arms:
            self.assertGreater(sum(cid==0x159 for cid,_ in arm.frames),len(rows))
            self.assertTrue(all(int.from_bytes(data[4:6],'big')<=500 for cid,data in arm.frames if cid==0x159))

    def test_original_bimanual_mode_still_executes_both_arms(self):
        self.raw[:,9]=np.deg2rad(-4)
        code,result,trajectory,arms,initial=self.run_controller(execution_mode='bimanual')
        self.assertEqual(code,0)
        self.assertNotIn('right_hold',result)
        for arm,cid in zip(arms,(0x155,0x156)):
            self.assertGreater(len(set(p for c,p in arm.frames if c==cid)),1)

    def test_position_effort_control_preserves_right_hold_and_post_chunk_hold(self):
        code,result,trajectory,arms,initial=self.run_controller(gripper_effort=[1.2,.8])
        self.assertEqual(code,0)
        self.assertEqual(result['gripper_control']['mode'],'position_effort')
        for index,effort in enumerate((1200,800)):
            payloads=[payload for cid,payload in arms[index].frames if cid==0x159]
            # 轨迹结束后另有 0.5 s 保持，也必须沿用所选力矩。
            self.assertGreater(len(payloads),len(trajectory))
            self.assertTrue(all(int.from_bytes(payload[4:6],'big')==effort for payload in payloads))
            self.assertTrue(all(payload[6:]==bytes((1,0)) for payload in payloads))
            self.assertEqual(result['final_gripper_feedback'][index]['effort_nm'],-.25)
        self.assertEqual(len(set(payload for cid,payload in arms[1].frames if cid==0x159)),1)
        self.assertEqual(result['right_hold']['max_commanded_joint_delta_deg'],0)


if __name__=='__main__':unittest.main()
