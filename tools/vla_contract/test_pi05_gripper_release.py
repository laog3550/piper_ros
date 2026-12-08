"""负载下只张开准备的位移、速度、方向与入口隔离验证；不连接机械臂。"""
import io
import sys
import unittest
from types import SimpleNamespace
from unittest.mock import Mock,patch

import calibrate_pi05_contact as calibration


class ReleaseTests(unittest.TestCase):
    def test_plan_only_and_invalid_options_never_open_can(self):
        for args,ok in [(['--release-mm','3'],True),
                        (['--send','--release-mm','3'],False),
                        (['--release-mm','nan'],False),(['--release-mm','5.001'],False),
                        (['--release-mm','-1'],False),(['--inspect','--release-mm','3'],False),
                        (['--send','--fixed-object','--release-mm','3','--start-clear'],False),
                        (['--send','--fixed-object','--release-mm','3','--profile-output','unused.json'],False)]:
            with self.subTest(args=args),patch.object(calibration,'ContactSession') as session,\
                 patch.object(sys,'argv',['prepare',*args]),patch('sys.stdout',new_callable=io.StringIO),\
                 patch('sys.stderr',new_callable=io.StringIO):
                if ok:self.assertEqual(calibration.main(),0)
                else:
                    with self.assertRaises(SystemExit):calibration.main()
                session.assert_not_called()

    def simulate(self,start=41.7,delta=3.):
        class Clock:
            now=0.
            def monotonic(self):return self.now
        clock=Clock()
        class Arm:
            def __init__(self,position):
                self.gripper=position/1000;self.gripper_effort_nm=-1.044
                self.stage=None;self.samples=[];self.sent=[]
            def check(self):pass
            def send(self,cid,data):
                self.sent.append((clock.now,cid,bytes(data)))
                p=int.from_bytes(data[:4],'big',signed=True)/1000
                self.gripper=p/1000;self.gripper_effort_nm=-max(0.,1.044-(p-start)*.8)
        arms={'left':Arm(start),'right':Arm(-1.4)}
        def pump(seconds):
            for _ in range(round(seconds/.005)):
                clock.now+=.005
                for arm in arms.values():
                    if arm.stage is not None:arm.samples.append({'stage':arm.stage,'t':clock.now,
                        'position_mm':arm.gripper*1000,'effort_nm':arm.gripper_effort_nm})
        cfg={'side':'left','release_mm':delta,'speed_mm_s':.5,'command_effort_nm':1.}
        rows=[];result=calibration.run_release(arms['left'],arms,cfg,pump,lambda r,_:rows.append(r),clock)
        return result,arms,rows

    def test_preloaded_left_opens_three_mm_slowly_and_right_receives_no_commands(self):
        result,arms,rows=self.simulate()
        self.assertAlmostEqual(result['initial_command_mm'],41.7)
        self.assertAlmostEqual(result['final_command_mm'],44.7)
        self.assertAlmostEqual(result['commanded_opening_delta_mm'],3.)
        self.assertFalse(result['physical_clearance_verified'])
        self.assertEqual(len(rows),1);self.assertGreaterEqual(rows[0]['samples'],40)
        self.assertFalse(arms['right'].sent)
        previous_time=0.;previous_opening=41.7
        for now,cid,data in arms['left'].sent:
            opening=int.from_bytes(data[:4],'big',signed=True)/1000
            self.assertEqual(cid,0x159);self.assertEqual(data[6:],bytes((1,0)))
            self.assertEqual(int.from_bytes(data[4:6],'big'),1000)
            self.assertGreaterEqual(opening,previous_opening-.000001)
            self.assertLessEqual(opening-previous_opening,.5*(now-previous_time)+.00101)
            self.assertGreaterEqual(opening,41.7);self.assertLessEqual(opening,44.7)
            previous_time=now;previous_opening=opening
        self.assertAlmostEqual(previous_opening,44.7)

    def test_release_near_upper_limit_stays_within_100mm(self):
        result,arms,_=self.simulate(start=99.,delta=3.)
        self.assertEqual(result['final_command_mm'],100.)
        self.assertEqual(result['commanded_opening_delta_mm'],1.)
        self.assertTrue(all(int.from_bytes(data[:4],'big',signed=True)<=100000
                            for _,_,data in arms['left'].sent))

    def test_low_level_sender_refuses_closing_even_inside_original_window(self):
        arm=calibration.ContactSession.__new__(calibration.ContactSession)
        arm.allowed=(41.7,44.7,1.);arm.open_only=True;arm.last_opening_counts=43000
        with patch.object(calibration.GripperSession,'send') as send:
            with self.assertRaisesRegex(calibration.Refused,'反向夹紧'):
                arm.send(0x159,calibration.payload(42.9,1.))
            send.assert_not_called()
            arm.send(0x159,calibration.payload(43.01,1.))
            self.assertEqual(arm.last_opening_counts,43010);send.assert_called_once()

    def test_release_still_refuses_faults_before_first_command_and_invalid_raw_start(self):
        cfg={'side':'left','release_mm':3.,'speed_mm_s':.5,'command_effort_nm':1.}
        arm=SimpleNamespace(gripper=.0417,gripper_effort_nm=-1.044,
                            check=Mock(side_effect=calibration.Refused('模拟故障')),send=Mock())
        with self.assertRaisesRegex(calibration.Refused,'模拟故障'):
            calibration.run_release(arm,{'left':arm},cfg,lambda _:None,lambda *_:None)
        arm.send.assert_not_called()
        arm.gripper=-.0014
        with self.assertRaisesRegex(calibration.Refused,'松开起点 -1.400'):
            calibration.run_release(arm,{'left':arm},cfg,lambda _:None,lambda *_:None)
        arm.send.assert_not_called()

    def test_bad_parameters_cannot_bypass_internal_release_limits(self):
        for value in [-1.,float('nan'),6.]:
            arm=SimpleNamespace(gripper=.0417,send=Mock())
            cfg={'side':'left','release_mm':value,'speed_mm_s':.5,'command_effort_nm':1.}
            with self.assertRaises(calibration.Refused):
                calibration.run_release(arm,{'left':arm},cfg,lambda _:None,lambda *_:None)
            arm.send.assert_not_called()


if __name__=='__main__':unittest.main()
