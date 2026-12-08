"""位置补偿的标定绑定、CAN限幅、释放与模拟接触响应，不连接机械臂。"""
import argparse
import copy
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from pi05_chunk_guard import RAW_CLOSED
from pi05_gripper_contact import derive_side, make_profile, load_profile, ContactPositionAssist
from pi05_gripper_control import MeasuredEffortControl, add_gripper_arguments, gripper_control_from_args


def calibration_record(side='left', sign=-1):
    return {'schema_version': 'piper_contact_calibration/1', 'status': 'contact_sampling_completed',
            'start_clear_confirmed': True, 'fixed_object_confirmed': True,
            'parameters': {'side': side, 'closing_sign': sign, 'max_close_mm': 3.,
                           'speed_mm_s': .5, 'command_effort_nm': 1., 'contact_delta_nm': .15,
                           'max_measured_effort_nm': .8},
            'stages': [dict(command_mm=c, samples=100, position_median_mm=p,
                            effort_median_nm=sign*f, effort_span_nm=.002)
                       for c,p,f in [(46.,46.,0.),(44.,44.1,.2),(43.8,44.1,.3),(43.6,44.1,.4)]]}


class ProfileTests(unittest.TestCase):
    def test_only_measured_monotonic_contact_response_can_enable_assist(self):
        record=calibration_record();values=derive_side(record)
        self.assertEqual(values['min_command_mm'],43.6)
        self.assertLessEqual(values['max_correction_mm'],3.)
        for mutate in [lambda r:r.update(status='read_only_ready'),
                       lambda r:r.update(fixed_object_confirmed=False),
                       lambda r:r['stages'].__delitem__(-1),
                       lambda r:r['stages'][-1].update(effort_median_nm=-.19),
                       lambda r:r['stages'][-1].update(position_median_mm=43.),
                       lambda r:r['stages'][2].update(effort_median_nm=-.7),
                       lambda r:[s.update(position_median_mm=.2) for s in r['stages'][1:]],
                       lambda r:r['stages'][0].update(effort_span_nm=.2),
                       lambda r:r['parameters'].update(speed_mm_s=float('nan'))]:
            with self.subTest(mutate=mutate):
                bad=copy.deepcopy(record);mutate(bad)
                with self.assertRaises(ValueError):derive_side(bad)

    def test_profile_and_evidence_tampering_and_coordinate_mismatch_are_rejected(self):
        with tempfile.TemporaryDirectory() as d:
            source=Path(d)/'result.json';source.write_text(json.dumps(calibration_record()))
            profile=make_profile(source);path=Path(d)/'profile.json';path.write_text(json.dumps(profile))
            _,sha=load_profile(path);self.assertEqual(len(sha),64)
            with self.assertRaises(ValueError):load_profile(path,'0'*64)
            bad=copy.deepcopy(profile);bad['sides']['left']['max_correction_mm']=5.
            path.write_text(json.dumps(bad))
            with self.assertRaisesRegex(ValueError,'实测标定'):load_profile(path)
            bad=copy.deepcopy(profile);bad['model_closed_reference_m']=[0,0]
            path.write_text(json.dumps(bad))
            with self.assertRaisesRegex(ValueError,'坐标'):load_profile(path)
            path.write_text(json.dumps(profile));source.write_text(source.read_text()+' ')
            with self.assertRaisesRegex(ValueError,'摘要'):load_profile(path)

    def test_cli_roundtrip_and_sign_cap_binding(self):
        parser=argparse.ArgumentParser();add_gripper_arguments(parser)
        with tempfile.TemporaryDirectory() as d:
            source=Path(d)/'result.json';source.write_text(json.dumps(calibration_record()))
            path=Path(d)/'profile.json';path.write_text(json.dumps(make_profile(source)))
            args=['--gripper-feedback-control','--gripper-closing-sign','-1','-1','--gripper-contact-profile',str(path)]
            control=gripper_control_from_args(parser,parser.parse_args(args))
            other=gripper_control_from_args(parser,parser.parse_args(control.controller_args()))
            self.assertEqual(control.metadata(),other.metadata())
            with patch('sys.stderr',new_callable=io.StringIO):
                for more in [['--gripper-contact-profile',str(path)],args+['--gripper-effort-nm','.5'],
                             args+['--gripper-closing-sign','1','1']]:
                    with self.assertRaises(SystemExit):gripper_control_from_args(parser,parser.parse_args(more))


class AssistTests(unittest.TestCase):
    def assist(self, sign=-1):
        values=derive_side(calibration_record(sign=sign))
        helper=ContactPositionAssist({'sides':{'left':values}})
        helper.configure(speed_limit_mm_s=452.,initial_can_positions=[.044,.02],excursion_mm=100.)
        return helper

    def test_logged_failure_pair_closes_instead_of_opening_without_changing_torque_target(self):
        with tempfile.TemporaryDirectory() as d:
            source=Path(d)/'result.json';source.write_text(json.dumps(calibration_record()))
            path=Path(d)/'profile.json';path.write_text(json.dumps(make_profile(source)))
            control=MeasuredEffortControl((1.,1.),(-1,-1),contact_profile=path)
            control.configure_execution(speed_limit_mm_s=452.,initial_can_positions=[.044,.02],excursion_mm=100.)
            payload,row=control.command(.045658+RAW_CLOSED[0],0,target_effort_nm=-1.04,
                actual_effort_nm=-.034,actual_position_m=.044,status=0x40,now=1.)
            opening=int.from_bytes(payload[:4],'big',signed=True)*1e-6
            self.assertLess(opening,.044)
            self.assertEqual(row['target_measured_effort_nm'],-1.04)
            self.assertTrue(row['assist_target_saturated'])
            self.assertGreaterEqual(opening,.0436)
            self.assertLessEqual(int.from_bytes(payload[4:6],'big'),1000)
            self.assertEqual(payload[6:],bytes((1,0)))

    def test_feedback_failure_is_rejected_before_mutating_position_state(self):
        with tempfile.TemporaryDirectory() as d:
            source=Path(d)/'result.json';source.write_text(json.dumps(calibration_record()))
            path=Path(d)/'profile.json';path.write_text(json.dumps(make_profile(source)))
            control=MeasuredEffortControl((1,1),(-1,-1),contact_profile=path)
            control.configure_execution(speed_limit_mm_s=2,initial_can_positions=[.044,.02],excursion_mm=2)
            before=list(control.contact.offsets)
            for status in [0,0x41]:
                with self.assertRaises(ValueError):control.command(.0438,0,target_effort_nm=-.4,
                    actual_effort_nm=0,actual_position_m=.044,status=status,now=1.)
            self.assertEqual(before,control.contact.offsets)

    def test_position_limiter_uses_same_cycle_as_executor_despite_can_call_timing_jitter(self):
        with tempfile.TemporaryDirectory() as d:
            source=Path(d)/'result.json';source.write_text(json.dumps(calibration_record()))
            path=Path(d)/'profile.json';path.write_text(json.dumps(make_profile(source)))
            control=MeasuredEffortControl((1,1),(-1,-1),contact_profile=path)
            control.configure_execution(speed_limit_mm_s=2,initial_can_positions=[.02,.02],excursion_mm=2)
            control.command(.02+RAW_CLOSED[0],0,target_effort_nm=-.4,actual_effort_nm=0.,
                actual_position_m=.02,status=0x40,now=1.,execution_dt=.02)
            payload,_=control.command(.01996+RAW_CLOSED[0],0,target_effort_nm=-.4,actual_effort_nm=0.,
                actual_position_m=.02,status=0x40,now=1.019,execution_dt=.02)
            self.assertEqual(int.from_bytes(payload[:4],'big',signed=True),19960)

    def test_simulated_contact_settles_and_overforce_unwinds_with_both_signs(self):
        for sign in [-1,1]:
            helper=self.assist(sign);actual=.0441;force=0.;phases=[]
            for i in range(1500):
                final,row=helper.step(.045,0,actual,sign*.30,sign*force,.02,1+i*.02)
                self.assertGreaterEqual(final,.0436);self.assertLessEqual(final,.045)
                force=max(0.,(.0441-final)*1000*.8)
                phases.append(row['contact_phase'])
            self.assertAlmostEqual(force,.30,delta=.022)
            self.assertIn('holding',phases)
            previous=final
            for i in range(300):final,row=helper.step(.045,0,actual,sign*.30,sign*.7,.02,40+i*.02)
            self.assertGreater(final,previous)

    def test_unreachable_target_stays_in_calibrated_bounds_and_never_claims_holding(self):
        helper=self.assist();phases=set()
        for i in range(3000):
            final,row=helper.step(.045658,0,.044,-4.,0.,.02,1+i*.02)
            self.assertGreaterEqual(final,.0436);self.assertLessEqual(row['position_correction_mm'],2.4+1e-9)
            phases.add(row['contact_phase'])
        self.assertIn('bounded_no_contact',phases);self.assertNotIn('holding',phases)

    def test_release_removes_correction_and_other_arm_is_unchanged(self):
        helper=self.assist()
        for i in range(100):helper.step(.045,0,.044,-.4,0.,.02,1+i*.02)
        self.assertGreater(helper.offsets[0],0)
        for i in range(300):final,row=helper.step(.045,0,.044,.1,0.,.02,4+i*.02)
        self.assertAlmostEqual(final,.045);self.assertEqual(helper.offsets[0],0.)
        final,row=helper.step(.025,1,.02,-.4,0.,.02,1.)
        self.assertEqual(final,.025);self.assertEqual(row['contact_phase'],'disabled')

    def test_velocity_and_total_excursion_are_checked_after_compensation_and_can_quantization(self):
        helper=self.assist();helper.configure(speed_limit_mm_s=2.,initial_can_positions=[.044,.02],excursion_mm=.25)
        previous=.044
        for i in range(600):
            base=.0442 if i%2 else .04418
            final,row=helper.step(base,0,.044,-1.,0.,.02,1+i*.02)
            self.assertLessEqual(abs(final-previous),.000040001)
            self.assertGreaterEqual(final,.04375-1e-9)
            self.assertLessEqual(final,.04425+1e-9);previous=final

    def test_contact_command_speed_is_bounded_even_when_model_moves_faster(self):
        helper=self.assist();previous=.044
        for i in range(200):
            base=.0456 if i%2 else .0442
            final,row=helper.step(base,0,.044,-.4,0.,.02,1+i*.02)
            self.assertLessEqual(abs(final-previous),.000010001)
            previous=final

    def test_real_calibration_decimal_boundaries_survive_can_roundtrip_and_repeated_cycles(self):
        record=calibration_record()
        record['stages']=[dict(command_mm=c,samples=103,position_median_mm=42.699999999999996,
                              effort_median_nm=e,effort_span_nm=.027)
                          for c,e in [(42.699999999999996,-.072),(42.5,-.140),(42.3,-.203),
                                      (42.099999999999994,-.266),(41.9,-.326),(41.699999999999996,-.383)]]
        values=derive_side(record)
        helper=ContactPositionAssist({'sides':{'left':values}})
        helper.configure(speed_limit_mm_s=452,initial_can_positions=[.0427,0.],excursion_mm=100.9)
        for i,feedback in enumerate([-.383,-.383,-.072,-.072,-.072]):
            final,row=helper.step(42700*1e-6,0,42700*1e-6,-.383,feedback,.02,1+i*.02)
            self.assertTrue(row['contact_eligible'])
            self.assertGreaterEqual(final,.0417);self.assertLessEqual(final,.0427)
            if i>=2:self.assertLess(final,.0427)
        helper.configure(speed_limit_mm_s=452,initial_can_positions=[.0417,0.],excursion_mm=100.9)
        _,row=helper.step(41700*1e-6,0,42700*1e-6,-.383,-.072,.02,2.)
        self.assertTrue(row['contact_eligible'])
        # 恰好区间外1µm仍须禁用，不能把此修正当成扩大标定范围。
        helper.configure(speed_limit_mm_s=452,initial_can_positions=[.042701,0.],excursion_mm=100.9)
        _,row=helper.step(.042701,0,.042701,-.383,-.072,.02,3.)
        self.assertFalse(row['contact_eligible'])

    def test_right_hold_explicitly_disables_even_a_calibrated_right_side(self):
        helper=self.assist()
        helper.profile['sides']['right']=derive_side(calibration_record('right'))
        helper.configure(speed_limit_mm_s=452,initial_can_positions=[.044,.044],excursion_mm=100,disabled=(1,))
        final,row=helper.step(.044,1,.0439,-.8,0.,.02,1.)
        self.assertEqual(final,.044);self.assertEqual(row['contact_phase'],'disabled')

    def test_leaving_calibrated_window_does_not_add_pressure_below_tested_region(self):
        helper=self.assist()
        for i in range(100):helper.step(.045,0,.044,-.4,0.,.02,1+i*.02)
        self.assertGreater(helper.offsets[0],0)
        final,row=helper.step(.04,0,.044,-.4,0.,.02,4.)
        self.assertAlmostEqual(final,.04)
        self.assertEqual(row['position_correction_mm'],0.)
        self.assertFalse(row['contact_eligible'])

    def test_contact_slowdown_can_handover_to_fast_model_without_velocity_jump(self):
        helper=self.assist();previous=.044
        # 模型在接触窗口内快速闭合时，最终CAN目标可以比模型目标滞后，但仍须能平滑交接。
        final,_=helper.step(.0437,0,.044,-.4,0.,.02,1.)
        self.assertGreater(final,.0437)
        final2,row=helper.step(.03466,0,.044,-.4,0.,.02,1.02)
        self.assertLessEqual(abs(final2-final),.009040001)
        self.assertFalse(row['contact_eligible'])


if __name__=='__main__':unittest.main()
