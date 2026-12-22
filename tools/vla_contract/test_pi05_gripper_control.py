"""夹爪混合控制的单位、SDK 解码、参数拒绝及反馈时效验证；不连接硬件。"""
import argparse
import io
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch
from types import SimpleNamespace

import can

from piper.piper_direct_can_decode import decode_frame
from piper_can_session import GripperSession, Refused, Session
from pi05_gripper_control import GripperControl, MeasuredEffortControl, add_gripper_arguments, gripper_control_from_args
from load_checkpoint17999_policy import runtime_control_spec
from capture_pi05_live import feedback_effort
from pi05_chunk_guard import model_state_from_can_feedback,gripper_command_counts
import numpy as np
import execute_pi05_chunk
import execute_pi05_timed
import run_pi05_real_once
import run_pi05_real_timed


class GripperControlTests(unittest.TestCase):
    def parse(self, *values):
        parser = argparse.ArgumentParser()
        add_gripper_arguments(parser)
        args = parser.parse_args(list(values))
        return gripper_control_from_args(parser, args)

    def test_position_and_effort_round_trip_through_sdk(self):
        control = GripperControl((1.2, .8))
        for index, raw, opening, effort in ((0, .0182, .02, 1.2), (1, .0289, .03, .8)):
            payload, command = control.command(raw, index)
            decoded = decode_frame(can.Message(arbitration_id=0x159, data=payload, timestamp=1.,
                                               is_extended_id=False))
            self.assertAlmostEqual(decoded['gripper_position_m'], opening)
            self.assertAlmostEqual(decoded['gripper_effort_nm'], effort)
            self.assertEqual(decoded['gripper_status'], 1)
            self.assertEqual(decoded['gripper_set_zero'], 0)
            self.assertEqual(command['effort_nm'], effort)

    def test_default_matches_previous_payload_and_opening_clamps(self):
        control = self.parse()
        payload, _ = control.command(-.0018, 0)
        self.assertEqual(payload, bytes.fromhex('0000000001f40100'))
        payload, _ = control.command(.2, 1)
        self.assertEqual(int.from_bytes(payload[:4], 'big', signed=True), 100000)
        self.assertEqual(control.metadata()['effort_nm'], [.5, .5])

    def test_one_or_two_values_and_can_quantization(self):
        self.assertEqual(self.parse('--gripper-effort-nm', '1.2344').effort_nm, (1.234, 1.234))
        control = self.parse('--gripper-effort-nm', '0', '5')
        self.assertEqual(control.effort_nm, (0., 5.))
        self.assertEqual(self.parse(*control.controller_args()), control)
        for index, expected in enumerate((0, 5000)):
            payload, _ = control.command(0, index)
            self.assertEqual(int.from_bytes(payload[4:6], 'big'), expected)

    def test_temporary_empty_close_cap_tightens_actual_payload_and_frozen_output(self):
        for freeze in (False,True):
            control=MeasuredEffortControl([1.,1.],[-1,-1])
            payload,record=control.command(.01,1,target_effort_nm=-.04,actual_effort_nm=-.05,
                actual_position_m=.0111,status=64,now=1.,freeze=freeze,effort_cap_nm=.2006)
            self.assertEqual(int.from_bytes(payload[4:6],'big'),200)
            self.assertEqual(control.outputs[1],.2)
            self.assertEqual(record['temporary_effort_cap_nm'],.2)
            for invalid in [1.1,-.1,float('nan')]:
                with self.assertRaises(ValueError):control.command(.01,1,target_effort_nm=-.04,
                    actual_effort_nm=-.05,actual_position_m=.0111,status=64,now=1.02,effort_cap_nm=invalid)

    def test_measured_default_one_nm_reaches_payload_and_child_arguments(self):
        control = self.parse('--gripper-feedback-control', '--gripper-closing-sign', '-1', '-1')
        self.assertEqual(control.metadata()['effort_nm'], [1., 1.])
        self.assertEqual(self.parse(*control.controller_args()).metadata(), control.metadata())
        for index, raw in enumerate((.0182, .0189)):
            payload, record = control.command(raw, index, target_effort_nm=-.4, actual_effort_nm=-.4,
                actual_position_m=.02, status=0x40, now=1.)
            decoded = decode_frame(can.Message(arbitration_id=0x159, data=payload,
                timestamp=1., is_extended_id=False))
            self.assertAlmostEqual(decoded['gripper_position_m'], .02)
            self.assertEqual(decoded['gripper_effort_nm'], 1.)
            self.assertEqual(record['target_measured_effort_nm'], -.4)
        override = self.parse('--gripper-feedback-control', '--gripper-closing-sign', '-1', '-1',
                              '--gripper-effort-nm', '.5', '.8')
        self.assertEqual(override.metadata()['effort_nm'], [.5, .8])

    def test_invalid_effort_is_rejected_before_can_or_output_creation(self):
        for module in (execute_pi05_chunk, execute_pi05_timed):
            for values in (['nan'], ['inf'], ['-0.1'], ['5.001'], ['1', '2', '3']):
                with self.subTest(module=module.__name__, values=values), \
                     patch.object(module, 'ControlledArm') as arm, \
                     patch.object(module, 'CanWriterLease') as lease, \
                     patch.object(module, 'recorder_idle') as recorder, \
                     patch.object(sys, 'argv', ['controller', '--output-dir', '/unused',
                                               '--gripper-effort-nm', *values]), \
                     patch('sys.stderr', new_callable=io.StringIO):
                    with self.assertRaises(SystemExit) as raised:
                        module.main()
                    self.assertEqual(raised.exception.code, 2)
                    arm.assert_not_called()
                    lease.assert_not_called()
                    recorder.assert_not_called()

    def test_inference_entrypoints_reject_invalid_effort_before_loading_model(self):
        for module in (run_pi05_real_once, run_pi05_real_timed):
            with self.subTest(module=module.__name__), \
                 patch.object(module, 'load_policy') as load, \
                 patch.object(sys, 'argv', ['inference', '--output-dir', '/unused',
                                           '--gripper-effort-nm', 'nan']), \
                 patch('sys.stderr', new_callable=io.StringIO):
                with self.assertRaises(SystemExit) as raised:
                    module.main()
                self.assertEqual(raised.exception.code, 2)
                load.assert_not_called()


class GripperFeedbackTests(unittest.TestCase):
    def test_live_capture_checks_signed_source_bytes_and_enabled_status(self):
        raw=bytes.fromhex('00004e20ff064000')
        msg=SimpleNamespace(can_id=0x2A8,raw_data=raw,gripper_position_m=.02,gripper_effort_nm=-.25,
                            gripper_status=0x40,header=SimpleNamespace(frame_id='can_left',
                            stamp=SimpleNamespace(sec=1,nanosec=123)))
        self.assertEqual(feedback_effort(msg,'left'),(1_000_000_123,-.25))
        for field,value in (('gripper_status',0),('gripper_effort_nm',.25)):
            with self.subTest(field=field):
                with self.assertRaises(ValueError):feedback_effort(SimpleNamespace(**{**vars(msg),field:value}),'left')
        with self.assertRaises(ValueError):feedback_effort(msg,'right')

    def test_signed_feedback_matches_sdk_and_staleness_uses_frame_timestamp(self):
        payload = ((-300).to_bytes(4, 'big', signed=True)
                   + (-1200).to_bytes(2, 'big', signed=True) + bytes((0x40, 0)))
        frame = can.Message(arbitration_id=0x2A8, data=payload, timestamp=99.99, is_extended_id=False)
        decoded = decode_frame(frame)
        with tempfile.TemporaryDirectory() as directory, \
             patch('piper_can_session.can.Bus'), \
             patch('piper_can_session.time.monotonic', return_value=10.) as monotonic, \
             patch('piper_can_session.time.time', return_value=100.):
            arm = GripperSession('fake', Path(directory))
            try:
                arm.process(frame)
                self.assertEqual(arm.gripper, decoded['gripper_position_m'])
                self.assertEqual(arm.gripper_effort_nm, decoded['gripper_effort_nm'])
                self.assertEqual(arm.gripper_status, 0x40)
                self.assertAlmostEqual(arm.gripper_seen, 9.99)
                with patch.object(Session, 'check'):
                    arm.check()
                    monotonic.return_value = 10.071
                    with self.assertRaisesRegex(Refused, '过期'):
                        arm.check()
            finally:
                arm.log.close()

    def test_truncated_feedback_cannot_refresh_position_without_effort(self):
        with tempfile.TemporaryDirectory() as directory, patch('piper_can_session.can.Bus'):
            arm = GripperSession('fake', Path(directory))
            try:
                with patch.object(Session, 'process'):
                    with self.assertRaisesRegex(Refused, '8 字节'):
                        arm.process(can.Message(arbitration_id=0x2A8, data=bytes(4)))
                self.assertIsNone(arm.gripper)
                self.assertIsNone(arm.gripper_effort_nm)
            finally:
                arm.log.close()


class MeasuredEffortTests(unittest.TestCase):
    def test_large_sustained_error_is_logged_and_command_remains_bounded(self):
        for error in (.25, .30, 4.):
            control=MeasuredEffortControl((.5,.5),(-1,-1))
            self.assertEqual(control.metadata()['tracking_error_handling'],'control_and_log_only')
            self.assertNotIn('tracking_tolerance_nm',control.metadata())
            self.assertNotIn('tracking_timeout_s',control.metadata())
            for index in range(200):
                payload,record=control.command(.0082,0,target_effort_nm=-error,actual_effort_nm=0.,
                    actual_position_m=.01,status=0x40,now=1.+index*.02)
                self.assertAlmostEqual(record['tracking_error_abs_nm'],error)
                self.assertEqual(record['target_measured_effort_nm'],-error)
                self.assertLessEqual(int.from_bytes(payload[4:6],'big'),500)

    def test_explicit_sign_mapping_preserves_target_and_limits_unsigned_command(self):
        control=MeasuredEffortControl((.5,.8),(-1,1))
        for index,target,actual in ((0,-.4,-.1),(1,.4,.1)):
            payload,record=control.command((.0082,.0089)[index],index,target_effort_nm=target,actual_effort_nm=actual,
                actual_position_m=.01,status=0x40,now=1.)
            self.assertEqual(record['target_measured_effort_nm'],target)
            self.assertAlmostEqual(record['tracking_error_nm'],.3)
            self.assertLessEqual(int.from_bytes(payload[4:6],'big'),(500,800)[index])
            self.assertEqual(payload[6:],bytes((1,0)))

    def test_pi_changes_command_with_error_and_limits_slew_without_windup(self):
        control=MeasuredEffortControl((.5,.5),(1,1))
        def step(target,actual,at):
            return control.command(.0082,0,target_effort_nm=target,actual_effort_nm=actual,
                actual_position_m=.01,status=0x40,now=at)[1]['effort_nm']
        previous=.5
        for index in range(80):
            value=step(4.,0.,1.+index*.02)
            self.assertEqual(value,.5)
            previous=value
        # 饱和期间没有积累隐含积分，误差反向时当周期即可降低设定。
        value=step(0.,.3,2.6)
        self.assertLess(value,previous)
        self.assertLessEqual(previous-value,.021)
        previous=value
        for index in range(1,30):
            value=step(0.,.3,2.6+index*.02)
            self.assertLessEqual(abs(value-previous),.021)
            self.assertGreaterEqual(value,0.)
            previous=value

    def test_missing_signs_and_profile_mismatches_fail_before_execution(self):
        with self.assertRaisesRegex(ValueError,'符号'):MeasuredEffortControl((.5,.5),None)
        control=MeasuredEffortControl((.5,.5),(-1,-1))
        self.assertEqual(runtime_control_spec({'control_mode':'position_effort'},control)['state_action_dim'],16)
        for profile,execution in (({},control),({'control_mode':'position_effort'},GripperControl()),
             ({'control_mode':'position_effort','effort_action_source':'command'},control)):
            with self.assertRaises(ValueError):runtime_control_spec(profile,execution)
        parser=argparse.ArgumentParser();add_gripper_arguments(parser)
        parsed=parser.parse_args(control.controller_args())
        self.assertEqual(gripper_control_from_args(parser,parsed).metadata(),control.metadata())

    def test_fault_and_stale_cycle_still_refuse(self):
        control=MeasuredEffortControl((.5,.5),(-1,1))
        kwargs=dict(target_effort_nm=-.4,actual_effort_nm=0.,actual_position_m=.01,status=0x40,now=1.)
        for status in (0,0x41):
            with self.assertRaises(ValueError):control.command(.01,0,**{**kwargs,'status':status})
        control=MeasuredEffortControl((.5,.5),(-1,1))
        control.command(.0082,0,**kwargs)
        with self.assertRaisesRegex(ValueError,'周期'):control.command(.0082,0,**{**kwargs,'now':1.2})

    def test_direction_diagnostic_uses_quantized_can_target_in_both_directions(self):
        for index in (0,1):
            control=MeasuredEffortControl((.5,.5),(-1,-1))
            # 两侧模型 raw 目标均小于反馈，但加闭合偏置后实际指向张开。
            for cycle in range(65):
                _,record=control.command(0.,index,target_effort_nm=-.1,actual_effort_nm=-.1,
                    actual_position_m=.0004,status=0x40,now=1.+cycle*.02)
                self.assertTrue(record['direction_conflict'])
            self.assertTrue(record['direction_persistent'])
            # 同一个 CAN 张开目标配合张开力矩应通过，不能误用 raw 差值拒绝。
            control=MeasuredEffortControl((.5,.5),(-1,-1))
            payload,record=control.command(0.,index,target_effort_nm=.1,actual_effort_nm=.1,
                actual_position_m=.0004,status=0x40,now=1.)
            self.assertEqual(record['position_m'],int.from_bytes(payload[:4],'big',signed=True)*1e-6)
            self.assertAlmostEqual(record['position_gap_m'],record['position_m']-.0004)
            self.assertFalse(record['direction_conflict'])

    def test_direction_diagnostic_uses_clipped_target(self):
        control=MeasuredEffortControl((.5,.5),(-1,-1))
        # 超出最大行程的 raw 目标被限到 100 mm；反馈也是 100 mm，允许静态保持。
        payload,record=control.command(.2,0,target_effort_nm=-.1,actual_effort_nm=-.1,
            actual_position_m=.1,status=0x40,now=1.)
        self.assertEqual(int.from_bytes(payload[:4],'big',signed=True),100000)
        self.assertAlmostEqual(record['position_gap_m'],0.)
        for cycle in range(18):
            _,record=control.command(0.,1,target_effort_nm=-.1,actual_effort_nm=-.1,
                actual_position_m=.0004,status=0x40,now=1.+cycle*.02)
        self.assertTrue(record['direction_persistent'])

    def test_logged_right_gripper_case_does_not_stop_with_error_below_tolerance(self):
        control=MeasuredEffortControl((.5,.5),(-1,-1))
        for cycle in range(101):
            payload,record=control.command(-.000309,1,target_effort_nm=-.094629,actual_effort_nm=.117,
                actual_position_m=.0004,status=0x40,now=1.+cycle*.02)
            self.assertLess(abs(record['tracking_error_nm']),.30)
            self.assertLessEqual(int.from_bytes(payload[4:6],'big'),500)
        self.assertTrue(record['direction_persistent'])
        self.assertEqual(control.metadata()['direction_handling'],'diagnostic_only')

    def test_simultaneous_direction_and_tracking_difference_stays_diagnostic(self):
        control=MeasuredEffortControl((.5,.5),(-1,-1))
        for cycle in range(200):
            _,record=control.command(0.,1,target_effort_nm=-.4,actual_effort_nm=.1,
                actual_position_m=.0004,status=0x40,now=1.+cycle*.02)
        self.assertTrue(record['direction_persistent'])
        self.assertAlmostEqual(record['tracking_error_abs_nm'],.5)

    def test_transient_direction_conflict_is_recorded_and_timer_resets(self):
        control=MeasuredEffortControl((.5,.5),(-1,-1))
        self.assertEqual(control.metadata()['direction_persistence_s'],.30)
        for cycle in range(12):
            _,record=control.command(-.001188,0,target_effort_nm=-.237696,actual_effort_nm=-.1,
                actual_position_m=.0003,status=0x40,now=1.+cycle*.02)
            self.assertTrue(record['direction_conflict'])
            self.assertLessEqual(record['direction_conflict_seconds'],.23)
        _,record=control.command(-.0015,0,target_effort_nm=-.237696,actual_effort_nm=-.1,
            actual_position_m=.0003,status=0x40,now=1.24)
        self.assertFalse(record['direction_conflict'])
        self.assertIsNone(control.direction_bad_since[0])
        _,record=control.command(-.001188,0,target_effort_nm=-.237696,actual_effort_nm=-.1,
            actual_position_m=.0003,status=0x40,now=1.26)
        self.assertEqual(record['direction_conflict_seconds'],0.)


class RuntimePositionTests(unittest.TestCase):
    def test_feedback_inverse_mapping_preserves_joints_effort_and_source(self):
        for dim in (14,16):
            for opening in (0.,.0004,.02,.1):
                source=np.arange(dim,dtype=float)/100
                source[[6,13]]=[opening,.1-opening]
                if dim==16:source[14:]=[-.43,.12]
                before=source.copy();model=model_state_from_can_feedback(source)
                np.testing.assert_array_equal(source,before)
                keep=[i for i in range(dim) if i not in (6,13)]
                np.testing.assert_array_equal(model[keep],source[keep])
                for arm,index in enumerate((6,13)):
                    self.assertEqual(gripper_command_counts(model[index],arm),round(source[index]*1e6))
        # 负反馈保留数值，不取绝对值或裁剪。
        source=np.zeros(14);source[6]=-.0002
        self.assertAlmostEqual(model_state_from_can_feedback(source)[6],-.002)

    def test_feedback_inverse_mapping_rejects_invalid_state(self):
        for source in (np.zeros(7),np.zeros((1,14)),np.full(14,np.nan)):
            with self.assertRaises(ValueError):model_state_from_can_feedback(source)


if __name__ == '__main__':
    unittest.main()
