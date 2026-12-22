"""用现场跟踪偏差验证指令余量，以及真实 CAN 会话的反馈限位拒绝。"""
from contextlib import contextmanager
from pathlib import Path
import tempfile
from unittest.mock import patch
import unittest

import numpy as np

from pi05_chunk_guard import Limiter,LOWER,UPPER
from pi05_timed_guard import load_guard
from piper_can_session import Session,Refused
from pi05_return import ReturnSession
from piper.piper_feedback import JOINT_COMMAND_LIMITS_DEG


class JointLimitFeedbackTests(unittest.TestCase):
    @contextmanager
    def session(self,port='can_left',limit=70.,tolerance=.2,return_mode=False):
        with tempfile.TemporaryDirectory() as directory, \
                patch('piper_can_session.can.Bus'), \
                patch('piper_can_session.time.monotonic',return_value=10.):
            if return_mode:
                arm=ReturnSession(port,Path(directory),{j:0. for j in range(1,7)},-.00174)
                arm.gripper=.001;arm.gripper_seen=10.
            else:
                arm=Session(port,Path(directory))
            arm.angles={j:0. for j in range(1,7)}
            arm.angle_seen={cid:10. for cid in (0x2A5,0x2A6,0x2A7)}
            arm.motors={j:None for j in range(1,7)}
            arm.motor_seen={j:10. for j in range(1,7)}
            arm.status_seen=10.
            arm.limits={j:{'min_angle_deg':low,'max_angle_deg':high}
                        for j,(low,high) in JOINT_COMMAND_LIMITS_DEG.items()}
            arm.limits[5]={'min_angle_deg':-limit,'max_angle_deg':limit}
            if not return_mode:arm.limit_tolerance_deg=tolerance
            try:yield arm
            finally:
                arm.bus.shutdown()
                arm.log.close()

    def limited_target(self,limit,sign,margin=None):
        guard,_=load_guard()
        margins=list(guard['joint_limit_margins_deg'])
        if margin is not None:margins[4]=margin
        lower=np.tile(LOWER,2);upper=np.tile(UPPER,2)
        lower[[4,10]]=np.deg2rad(-limit);upper[[4,10]]=np.deg2rad(limit)
        limiter=Limiter(np.zeros(14),joint_velocity_deg_s=guard['joint_velocity_deg_s'],
            joint_excursion_deg=guard['joint_excursion_deg'],
            limit_margin_deg=guard['command_limit_margin_deg'],
            joint_limit_margins_deg=margins,driver_lower=lower,driver_upper=upper)
        desired=np.zeros(14);desired[[4,11]]=sign*np.deg2rad(limit)
        for _ in range(100):target=limiter.step(desired,.02)
        return target

    def test_old_margin_reproduces_limit_stop_with_observed_tracking_bias(self):
        target=self.limited_target(70.,1,margin=2.5)
        with self.session() as arm:
            command={j:float(np.rad2deg(target[j-1])) for j in range(1,7)}
            arm.target(command)
            arm.angles[5]=command[5]+3.3202
            with self.assertRaisesRegex(Refused,'can_left joint5.*70.820°'):
                arm.check()

    def test_four_degree_margin_reproduces_second_recorded_feedback_overshoot(self):
        target=self.limited_target(70.,1,margin=4.)
        with self.session() as arm:
            command={j:float(np.rad2deg(target[j-1])) for j in range(1,7)}
            arm.target(command)
            arm.angles[5]=command[5]+4.283
            with self.assertRaisesRegex(Refused,'can_left joint5.*70.283°'):
                arm.check()

    def test_new_margin_covers_observed_bias_for_both_sides_and_readback_limits(self):
        for limit in (60.,70.):
            for sign in (-1,1):
                target=self.limited_target(limit,sign)
                for port,offset in (('can_left',0),('can_right',7)):
                    for bias in (3.3202,4.283):
                        with self.subTest(limit=limit,sign=sign,port=port,bias=bias), \
                                self.session(port,limit) as arm:
                            command={j:float(np.rad2deg(target[offset+j-1])) for j in range(1,7)}
                            arm.target(command)
                            arm.angles[5]=command[5]+sign*bias
                            arm.check()
                            self.assertLess(abs(arm.angles[5]),limit)

    def test_recorded_feedback_overshoot_still_refuses_before_transmission(self):
        for port in ('can_left','can_right'):
            for angle in (70.256,70.265):
                with self.subTest(port=port,angle=angle),self.session(port) as arm:
                    arm.angles[5]=angle
                    with self.assertRaisesRegex(Refused,port+' joint5.*反馈容差 0.200°'):
                        arm.target({j:0. for j in range(1,7)})
                    arm.bus.send.assert_not_called()

    def test_previous_half_degree_tolerance_refuses_recorded_resting_pose(self):
        with self.session(tolerance=.5) as arm:
            arm.angles[5]=70.626
            with self.assertRaisesRegex(Refused,'70.626°.*反馈容差 0.500°'):
                arm.target({j:0. for j in range(1,7)})
            arm.bus.send.assert_not_called()

    def test_authorized_return_tolerance_accepts_resting_pose_and_boundary(self):
        for angle in (70.626,70.8,-70.626,-70.8):
            with self.subTest(angle=angle),self.session(return_mode=True) as arm:
                self.assertEqual(arm.limit_tolerance_deg,.8)
                arm.angles[5]=angle
                arm.check()
                arm.bus.send.assert_not_called()

    def test_return_refuses_beyond_eight_tenths_before_transmission(self):
        for angle in (70.801,-70.801):
            with self.subTest(angle=angle),self.session(return_mode=True) as arm:
                arm.angles[5]=angle
                with self.assertRaisesRegex(Refused,'反馈容差 0.800°'):
                    arm.target({j:0. for j in range(1,7)})
                arm.bus.send.assert_not_called()

    def test_return_clamps_targets_inside_driver_limits(self):
        for limit in (60.,70.):
            for sign in (-1,1):
                with self.subTest(limit=limit,sign=sign), \
                        self.session(limit=limit,return_mode=True) as arm:
                    arm.angles[5]=sign*(limit+.626)
                    arm.target(dict(arm.angles))
                    self.assertEqual(arm.last_target[5],sign*limit)
                    sent=[call.args[0] for call in arm.bus.send.call_args_list]
                    joint5_frame=next(frame for frame in sent if frame.arbitration_id==0x157)
                    encoded=int.from_bytes(joint5_frame.data[:4],'big',signed=True)*.001
                    self.assertAlmostEqual(encoded,sign*limit)


    def test_joint5_feedback_tolerance_accepts_table_contact_overshoot_only_for_joint5(self):
        for angle in (70.212,71.119,71.573,72.5):
            with self.subTest(angle=angle),self.session() as arm:
                arm.joint_limit_tolerances_deg={5:2.5}
                arm.angles[5]=angle
                arm.check()
        with self.session() as arm:
            arm.joint_limit_tolerances_deg={5:2.5}
            arm.angles[5]=72.501
            with self.assertRaisesRegex(Refused,'joint5.*反馈容差 2.500°'):
                arm.check()
        with self.session() as arm:
            arm.joint_limit_tolerances_deg={5:2.5}
            arm.angles[4]=100.3
            with self.assertRaisesRegex(Refused,'joint4.*反馈容差 0.200°'):
                arm.check()


if __name__=='__main__':unittest.main()
