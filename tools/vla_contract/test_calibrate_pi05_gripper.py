"""空载标定的范围、斜率、故障拒绝和默认只读行为；不连接机械臂。"""
import io
import sys
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import calibrate_pi05_gripper as calibration
import real_control


class CalibrationTests(unittest.TestCase):
    def test_payload_limits_and_no_hardware_zero(self):
        for position in (0.,1.,5.):
            for effort in (.2,.35,.5):
                data=calibration.payload(position,effort)
                self.assertEqual(int.from_bytes(data[:4],'big',signed=True),round(position*1000))
                self.assertEqual(int.from_bytes(data[4:6],'big'),round(effort*1000))
                self.assertEqual(data[6:],bytes((1,0)))
        for position,effort in ((-.001,.2),(5.001,.5),(float('nan'),.2),(0.,.199),(0.,.501),(0.,float('inf'))):
            with self.assertRaises(ValueError):calibration.payload(position,effort)

    def test_default_plan_and_missing_load_condition_never_construct_can_session(self):
        with patch.object(calibration,'CalibrationSession') as session,patch('sys.stdout',new_callable=io.StringIO),\
             patch.object(sys,'argv',['calibration']):
            self.assertEqual(calibration.main(),0);session.assert_not_called()
        with patch.object(calibration,'CalibrationSession') as session,patch('sys.stderr',new_callable=io.StringIO),\
             patch.object(sys,'argv',['calibration','--send']):
            with self.assertRaises(SystemExit) as raised:calibration.main()
            self.assertEqual(raised.exception.code,2);session.assert_not_called()

    def test_low_level_sender_cannot_bypass_plan(self):
        arm=calibration.CalibrationSession.__new__(calibration.CalibrationSession)
        for cid,data in ((0x151,bytes(8)),(0x159,bytes.fromhex('0000000001f401ae')),
                         (0x159,bytes.fromhex('0000138901f40100'))):
            with self.assertRaises((ValueError,calibration.Refused)):arm.send(cid,data)

    def test_readiness_blocks_fault_and_joint_motion(self):
        arm=calibration.CalibrationSession.__new__(calibration.CalibrationSession)
        arm.gripper_status=0x41;arm.gripper=.001;arm.calibration_base=None
        with patch.object(calibration.GripperSession,'check'):
            with self.assertRaises(calibration.Refused):arm.check()
            arm.gripper_status=0x40;arm.calibration_base={j:0. for j in range(1,7)}
            arm.angles={**arm.calibration_base,2:.6}
            with self.assertRaisesRegex(calibration.Refused,'关节漂移'):arm.check()

    def test_grid_only_moves_selected_gripper_with_bounded_speed_and_all_stages(self):
        class Clock:
            now=0.
            def monotonic(self):return self.now
        clock=Clock()
        class Arm:
            def __init__(self):
                self.gripper=.0003;self.effort=-.1;self.stage=None;self.stage_samples=[];self.sent=[]
            def check(self):pass
            def send(self,cid,data):
                self.sent.append((clock.now,cid,data))
                self.gripper=int.from_bytes(data[:4],'big',signed=True)*1e-6
                self.effort=-int.from_bytes(data[4:6],'big')*.001*.2
        arms={side:Arm() for side in ('left','right')}
        def pump(seconds):
            for _ in range(round(seconds/.005)):
                clock.now+=.005
                for arm in arms.values():
                    if arm.stage is not None:
                        arm.stage_samples.append({'t':clock.now,'stage':arm.stage,
                            'position_mm':arm.gripper*1000,'effort_nm':arm.effort})
        stages=calibration.run_grid(arms,('left',),pump,clock)
        self.assertEqual(len(stages),21);self.assertFalse(arms['right'].sent)
        previous_time=0.;previous_position=.3
        for now,cid,data in arms['left'].sent:
            self.assertEqual(cid,0x159)
            position=int.from_bytes(data[:4],'big',signed=True)*.001
            self.assertGreaterEqual(position,0);self.assertLessEqual(position,5)
            self.assertLessEqual(abs(position-previous_position),2*(now-previous_time)+.00101)
            self.assertLessEqual(int.from_bytes(data[4:6],'big'),500)
            previous_time=now;previous_position=position
        for row in stages:
            self.assertGreaterEqual(row['稳态帧数'],40)
            self.assertAlmostEqual(row['反馈位置_mm']['median'],row['CAN目标_mm'])
            self.assertAlmostEqual(row['反馈力矩_Nm']['median'],-row['指令力矩_Nm']*.2)
        self.assertEqual(previous_position,0.)

    def test_incomplete_steady_data_is_rejected(self):
        with self.assertRaises(calibration.Refused):calibration.summarize([], 'left',0.,'left',0.,.2)

    def test_existing_stop_recognizes_owned_calibration_process(self):
        with tempfile.TemporaryDirectory() as directory:
            active=Path(directory)/'active.json';active.write_text(json.dumps({'controller_pid':123456789}))
            command=(f'/usr/bin/python3 {calibration.ROOT}/tools/vla_contract/calibrate_pi05_gripper.py --send').encode()
            with patch.object(real_control,'ACTIVE',active),patch.object(Path,'read_bytes',return_value=command),\
                 patch.object(real_control.os,'kill') as kill:
                self.assertEqual(real_control.stop_owned_processes(),[123456789])
                kill.assert_called_once_with(123456789,real_control.signal.SIGKILL)
                self.assertFalse(active.exists())


if __name__=='__main__':unittest.main()
