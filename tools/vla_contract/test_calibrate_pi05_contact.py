"""接触标定默认只读、指定行程、固定负载和拒绝无效响应的验证。"""
import io
import json
from pathlib import Path
import sys
import tempfile
import time
import unittest
from collections import Counter
from types import SimpleNamespace
from unittest.mock import patch
import can

import calibrate_pi05_contact as calibration
from pi05_gripper_contact import derive_side
import real_control
from piper_can_session import Session


class ContactCalibrationTests(unittest.TestCase):
    def test_default_plan_and_incomplete_authorization_do_not_open_can(self):
        for args,success in [([],True),(['--send'],False),
                             (['--send','--fixed-object','--start-clear'],False),
                             (['--command-effort-nm','0.0001'],False),
                             (['--send','--fixed-object','--start-clear','--max-close-mm','nan'],False)]:
            with patch.object(calibration,'ContactSession') as session,patch.object(sys,'argv',['calibration',*args]),\
                 patch('sys.stdout',new_callable=io.StringIO),patch('sys.stderr',new_callable=io.StringIO):
                if success:self.assertEqual(calibration.main(),0)
                else:
                    with self.assertRaises(SystemExit):calibration.main()
                session.assert_not_called()

    def test_sender_cannot_change_joints_zero_mode_or_exceed_scan_window(self):
        arm=calibration.ContactSession.__new__(calibration.ContactSession);arm.allowed=(43.6,46.,1.)
        for cid,data in [(0x151,bytes(8)),(0x159,calibration.payload(43.,1.)),
                         (0x159,calibration.payload(47.,1.)),(0x159,calibration.payload(44.,.5)),
                         (0x159,bytes.fromhex('0000abe003e801ae'))]:
            with self.assertRaises(calibration.Refused):arm.send(cid,data)

    def scan(self,contact=True,extra=None):
        class Clock:
            now=0.
            def monotonic(self):return self.now
        clock=Clock()
        class Arm:
            def __init__(self):
                self.gripper=.046;self.samples=[];self.stage=None;self.sent=[];self.effort=0.;self.gripper_effort_nm=0.
            def check(self):pass
            def send(self,cid,data):
                p=int.from_bytes(data[:4],'big',signed=True)/1000
                self.sent.append((clock.now,cid,p))
                self.gripper=max(p,44.1)/1000 if contact else p/1000
                self.effort=-max(0.,44.1-p)*.8 if contact else -.005
                self.gripper_effort_nm=self.effort
        arms={s:Arm() for s in ('left','right')}
        def pump(seconds):
            for _ in range(round(seconds/.005)):
                clock.now+=.005
                for arm in arms.values():
                    if arm.stage is not None:arm.samples.append({'t':clock.now,'stage':arm.stage,'position_mm':arm.gripper*1000,'effort_nm':arm.effort})
        cfg={'side':'left','closing_sign':-1,'max_close_mm':3.,'speed_mm_s':.5,
             'command_effort_nm':1.,'contact_delta_nm':.15,'max_measured_effort_nm':.8}
        cfg.update(extra or {})
        stages=[]
        result=calibration.run_scan(arms['left'],arms,cfg,pump,lambda r,_:stages.append(r),clock)
        self.assertFalse(arms['right'].sent)
        previous_t=0.;previous_p=46.
        for now,cid,p in arms['left'].sent:
            self.assertEqual(cid,0x159);self.assertGreaterEqual(p,46.-cfg['max_close_mm'])
            self.assertLessEqual(abs(p-previous_p),.5*(now-previous_t)+.00101)
            previous_t=now;previous_p=p
        return cfg,result

    def test_scan_produces_three_contact_points_without_exceeding_travel_or_speed(self):
        cfg,stages=self.scan()
        record={'schema_version':'piper_contact_calibration/1','status':'contact_sampling_completed',
                'start_clear_confirmed':True,'fixed_object_confirmed':True,'parameters':cfg,'stages':stages}
        self.assertGreaterEqual(len(stages),4);self.assertGreater(derive_side(record)['gain_mm_s_per_nm'],0.)

    def test_no_contact_does_not_generate_profile(self):
        with self.assertRaisesRegex(calibration.Refused,'未获得'):self.scan(contact=False)

    def test_target_coverage_continues_past_three_contact_points(self):
        _,old=self.scan()
        cfg,stages=self.scan(extra={'target_measured_effort_nm':-1.04,'hard_reference_object':True,
                                    'max_close_mm':4.,'max_measured_effort_nm':1.1,'max_position_correction_mm':4.})
        self.assertGreater(len(stages),len(old))
        self.assertLessEqual(stages[-1]['effort_median_nm'],-1.04)
        record={'schema_version':'piper_contact_calibration/1','status':'contact_sampling_completed',
                'start_clear_confirmed':True,'fixed_object_confirmed':True,'parameters':cfg,'stages':stages}
        v=derive_side(record)
        self.assertLessEqual(v['max_correction_mm'],stages[0]['command_mm']-stages[-1]['command_mm'])
        record['stages']=old
        with self.assertRaisesRegex(ValueError,'覆盖'):derive_side(record)

    def test_unreachable_target_does_not_generate_profile(self):
        with self.assertRaisesRegex(calibration.Refused,'未覆盖'):
            self.scan(extra={'target_measured_effort_nm':-1.04,'hard_reference_object':True,
                             'max_measured_effort_nm':1.1})

    def test_extended_limits_require_explicit_hard_reference_and_target(self):
        cases=[(['--max-measured-effort-nm','1.1'],False),
               (['--hard-reference-object','--max-measured-effort-nm','1.1'],False),
               (['--target-measured-effort-nm','-1.04','--max-measured-effort-nm','1.1'],False),
               (['--hard-reference-object','--target-measured-effort-nm','-1.04',
                 '--max-measured-effort-nm','1.1','--max-position-correction-mm','4'],True),
               (['--max-position-correction-mm','2'],True)]
        for argv,valid in cases:
            with self.subTest(argv=argv),patch.object(calibration,'ContactSession') as session,\
                 patch.object(sys,'argv',['calibration',*argv]),patch('sys.stdout',new_callable=io.StringIO) as output,\
                 patch('sys.stderr',new_callable=io.StringIO):
                if valid:
                    self.assertEqual(calibration.main(),0)
                    self.assertEqual(json.loads(output.getvalue())['计划']['max_position_correction_mm'],float(argv[-1]))
                else:
                    with self.assertRaises(SystemExit):calibration.main()
                session.assert_not_called()

    def test_existing_estop_can_identify_the_new_owned_process(self):
        with tempfile.TemporaryDirectory() as d:
            path=Path(d)/'active.json';path.write_text(json.dumps({'controller_pid':123456789}))
            command=f'/usr/bin/python3 {calibration.ROOT}/tools/vla_contract/calibrate_pi05_contact.py --send'.encode()
            with patch.object(real_control,'ACTIVE',path),patch.object(Path,'read_bytes',return_value=command),patch.object(real_control.os,'kill') as kill:
                self.assertEqual(real_control.stop_owned_processes(),[123456789]);kill.assert_called_once()

    def test_logged_negative_monitor_feedback_remains_signed_and_does_not_block_other_side(self):
        arm=calibration.ContactSession.__new__(calibration.ContactSession)
        arm.port='can_right';arm.stage=None;arm.allowed=None;arm.maximum_effort=None;arm.joint_base=None
        with patch.object(Session,'process'),patch.object(Session,'check'):
            arm.process(can.Message(arbitration_id=0x2A8,data=bytes.fromhex('fffffa88ff984000'),
                                    timestamp=time.time(),is_extended_id=False))
            arm.check()
        self.assertAlmostEqual(arm.gripper,-.0014)
        self.assertAlmostEqual(arm.gripper_effort_nm,-.104)
        arm.allowed=(0.,5.,1.)
        with patch.object(Session,'check'):
            with self.assertRaisesRegex(calibration.Refused,'can_right.*-1.400'):arm.check()

    def test_preloaded_selected_gripper_is_rejected_before_any_send_or_pump(self):
        arm=SimpleNamespace(gripper=.0417,gripper_effort_nm=-1.044)
        cfg={'side':'left','max_measured_effort_nm':.8}
        with patch.object(calibration,'payload') as encode:
            with self.assertRaisesRegex(calibration.Refused,'起始实测力矩 -1.044.*未发送指令'):
                calibration.run_scan(arm,{'left':arm},cfg,
                                     lambda _:self.fail('预检失败不应继续等待或运动'),lambda *_:None)
            encode.assert_not_called()

    def test_selected_negative_start_is_not_converted_into_a_valid_command(self):
        arm=SimpleNamespace(gripper=-.0014,gripper_effort_nm=-.104)
        with patch.object(calibration,'payload') as encode:
            with self.assertRaisesRegex(calibration.Refused,'right.*-1.400'):
                calibration.run_scan(arm,{'right':arm},{'side':'right'},lambda _:None,lambda *_:None)
            encode.assert_not_called()

    def test_fault_and_nonfinite_monitor_feedback_still_refuse(self):
        arm=calibration.ContactSession.__new__(calibration.ContactSession)
        arm.port='can_right';arm.allowed=None;arm.maximum_effort=None;arm.joint_base=None
        arm.gripper=-.0014;arm.gripper_effort_nm=-.104;arm.gripper_status=0x41
        with patch.object(calibration.GripperSession,'check'):
            with self.assertRaisesRegex(calibration.Refused,'故障'):arm.check()
            arm.gripper_status=0x40;arm.gripper=float('nan')
            with self.assertRaisesRegex(calibration.Refused,'有限'):arm.check()

    def test_main_preserves_both_feedbacks_and_loaded_start_refuses_without_commands(self):
        cls=calibration.ContactSession
        for operation in ('inspect','calibration','release'):
            sending=operation!='inspect'
            with self.subTest(operation=operation),tempfile.TemporaryDirectory() as d:
                root=Path(d);(root/'.offline/real17999').mkdir(parents=True)
                output=root/'result'
                def fake_session(port,directory):
                    arm=cls.__new__(cls);arm.port=port;arm.gripper=.0417 if port=='can_left' else -.0014
                    arm.gripper_effort_nm=-1.044 if port=='can_left' else -.104;arm.gripper_status=0x40
                    arm.angles={j:0. for j in range(1,7)};arm.joint_base=None
                    arm.allowed=None;arm.maximum_effort=None;arm.stage=None;arm.samples=[];arm.tx_count=Counter()
                    arm.bus=SimpleNamespace(recv=lambda _:None,shutdown=lambda:None);arm.log=io.StringIO()
                    return arm
                argv=['calibration','--output-dir',str(output)]
                if operation=='release':argv+=['--send','--fixed-object','--release-mm','3']
                else:argv+=['--send','--fixed-object','--start-clear','--max-close-mm','3'] if sending else ['--inspect']
                with patch.object(calibration,'ROOT',root),patch.object(calibration,'ContactSession',side_effect=fake_session),\
                     patch.object(calibration.GripperSession,'check'),patch.object(calibration,'recorder_idle'),\
                     patch.object(calibration,'CanWriterLease'),patch.object(calibration.signal,'signal'),\
                     patch.object(calibration,'run_release',return_value={'physical_clearance_verified':False}) as release,\
                     patch.object(calibration,'make_profile') as make_profile,\
                     patch.object(sys,'argv',argv),patch('sys.stdout',new_callable=io.StringIO):
                    code=calibration.main()
                    if operation=='release':release.assert_called_once()
                    else:release.assert_not_called()
                    make_profile.assert_not_called()
                result=json.loads((output/'result.json').read_text())
                self.assertEqual(result['robot_commands'],0)
                self.assertAlmostEqual(result['preflight_feedback']['right']['raw_position_mm'],-1.4)
                self.assertAlmostEqual(result['last_feedback']['left']['effort_nm'],-1.044)
                self.assertFalse(result['selected_start_checks']['within_calibration_effort_limit'])
                if operation=='release':
                    self.assertEqual(code,0);self.assertEqual(result['status'],'release_preparation_completed')
                    self.assertEqual(result['schema_version'],'piper_gripper_release_preparation/1')
                    self.assertFalse(result['selected_start_checks']['calibration_effort_limit_applies'])
                    self.assertFalse((output/'contact_profile.json').exists())
                elif sending:
                    self.assertEqual(code,1);self.assertIn('起始实测力矩 -1.044',result['error'])
                else:
                    self.assertEqual(code,0);self.assertEqual(result['status'],'read_only_ready')


if __name__=='__main__':unittest.main()
