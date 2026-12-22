"""离线验证左臂 joint5 恢复的身份范围、向内目标、速度、位移和反馈限位。"""
from collections import Counter
from contextlib import contextmanager
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from recover_pi05_joint5_limit import Joint5InwardSession
from piper_can_session import Refused
from piper.piper_feedback import JOINT_COMMAND_LIMITS_DEG,CORE_FEEDBACK_CAN_IDS


class Joint5RecoveryTests(unittest.TestCase):
    def plan(self,arm):
        anchor={j:0. for j in range(1,7)}
        anchor[5]=67.5 if arm.angles[5]>0 else -67.5
        return arm.plan(anchor)
    @contextmanager
    def session(self,angle=70.626):
        with tempfile.TemporaryDirectory() as directory,patch('piper_can_session.can.Bus'),\
                patch('piper_can_session.time.monotonic',return_value=10.):
            arm=Joint5InwardSession('can_left',Path(directory))
            arm.angles={j:0. for j in range(1,7)};arm.angles[5]=angle
            arm.angle_seen={cid:10. for cid in (0x2A5,0x2A6,0x2A7)}
            arm.motors={j:None for j in range(1,7)}
            arm.motor_seen={j:10. for j in range(1,7)};arm.status_seen=10.
            arm.counts=Counter({cid:100 for cid in CORE_FEEDBACK_CAN_IDS})
            arm.limits={j:{'min_angle_deg':low,'max_angle_deg':high,'max_joint_spd':300}
                        for j,(low,high) in JOINT_COMMAND_LIMITS_DEG.items()}
            arm.joint5_window.extend([angle]*100)
            try:yield arm
            finally:arm.bus.shutdown();arm.log.close()

    def test_upper_and_lower_recovery_only_command_joint5_pair_with_increment_bound(self):
        for angle,goal in ((70.626,62.),(-70.626,-62.)):
            with self.subTest(angle=angle),self.session(angle) as arm:
                plan=self.plan(arm)
                self.assertEqual(plan['target_deg'][5],goal)
                self.assertEqual(plan['command_speed_deg_s'],.7)
                self.assertEqual(plan['motion_ctrl_2_payload'],'010164ad00000000')
                arm.target(dict(arm.command_start))
                next_target=dict(arm.command_start);next_target[5]+=.014*arm.direction
                arm.target(next_target)
                self.assertEqual(arm.tx_count,{'0x151':2,'0x157':2})
                self.assertFalse(any(cid=='0x159' for cid in arm.tx_count))

    def test_wrong_side_refuses_before_opening_bus(self):
        with patch('piper_can_session.can.Bus') as bus:
            with self.assertRaises(ValueError):Joint5InwardSession('can_right',Path('/unused'))
            bus.assert_not_called()

    def test_recorded_recurrence_bias_can_reuse_anchor_but_bias_above_five_degrees_refuses(self):
        for difference,accepted in ((4.265,True),(5.,True),(5.001,False)):
            with self.subTest(difference=difference),self.session(70.265) as arm:
                anchor={j:0. for j in range(1,7)};anchor[5]=70.265-difference
                if accepted:
                    arm.plan(anchor)
                    arm.target(anchor)
                    self.assertEqual(arm.last_target[5],anchor[5])
                else:
                    with self.assertRaisesRegex(Refused,'超过 5°'):arm.plan(anchor)
                    arm.bus.send.assert_not_called()

    def test_unstable_start_other_joint_overshoot_and_large_joint5_overshoot_refuse(self):
        for case in ('unstable','other_joint','large','already_inside','missing_limits'):
            with self.subTest(case=case),self.session() as arm:
                if case=='unstable':arm.joint5_window.append(70.4)
                elif case=='other_joint':arm.angles[2]=-2.1
                elif case=='large':arm.angles[5]=71.001
                elif case=='already_inside':arm.angles[5]=69.
                elif case=='missing_limits':del arm.limits[1]
                with self.assertRaises(Refused):self.plan(arm)
                arm.bus.send.assert_not_called()

    def test_unplanned_or_outward_target_is_never_sent(self):
        with self.session() as arm:
            with self.assertRaises(Refused):arm.target(dict(arm.angles))
            self.plan(arm);bad=dict(arm.command_start);bad[5]=69.
            with self.assertRaises(Refused):arm.target(bad)
            bad=dict(arm.goal);bad[1]=.1
            with self.assertRaises(Refused):arm.target(bad)
            arm.bus.send.assert_not_called()

    def test_outward_motion_other_joint_drift_and_excess_inward_travel_stop(self):
        for joint,value in ((5,70.677),(1,1.001),(5,64.625)):
            with self.subTest(joint=joint,value=value),self.session() as arm:
                self.plan(arm);arm.angles[joint]=value
                with self.assertRaises(Refused):arm.target(arm.command_start)
                arm.bus.send.assert_not_called()

    def test_return_outward_after_inward_progress_stops_even_below_original_start(self):
        with self.session() as arm:
            self.plan(arm);arm.angles[5]=68.;arm.check()
            arm.angles[5]=68.151
            with self.assertRaisesRegex(Refused,'向外反向'):arm.check()

    def test_finished_recovery_restores_strict_feedback_limit_check(self):
        with self.session() as arm:
            self.plan(arm);arm.angles[5]=65.;arm.limit_tolerance_deg=0.
            arm.check()
            arm.angles[5]=70.001
            with self.assertRaisesRegex(Refused,'超出指令限位'):arm.check()

    def test_execute_reaches_inward_goal_and_removes_recovery_tolerance(self):
        with self.session() as arm:
            self.plan(arm);now=[10.]
            def drain(seconds):
                now[0]+=seconds
                if arm.last_target:
                    # 复现本次内收时静差从约 3.126° 增至约 3.779° 的情形。
                    progress=min(1.,(67.5-arm.last_target[5])/5.5)
                    arm.angles[5]=arm.last_target[5]+3.126+.653*progress
                arm.angle_seen={cid:now[0] for cid in arm.angle_seen}
                arm.motor_seen={j:now[0] for j in arm.motor_seen};arm.status_seen=now[0]
            with patch('piper_can_session.time.monotonic',side_effect=lambda:now[0]),\
                    patch.object(arm,'drain',side_effect=drain):
                result=arm.execute()
            self.assertTrue(result['passed'])
            self.assertTrue(result['strict_limit_check_passed'])
            self.assertEqual(arm.limit_tolerance_deg,0.)
            self.assertLessEqual(result['final_deg'][5],66.)
            self.assertGreaterEqual(result['final_deg'][5],64.626)
            self.assertGreater(now[0]-10.,6.)

    def test_mode_switch_outward_drift_refuses_before_joint_commands(self):
        with self.session() as arm:
            self.plan(arm)
            def outward(_):arm.angles[5]=70.687
            with patch.object(arm,'drain',side_effect=outward),\
                    self.assertRaisesRegex(Refused,'单向恢复'):
                arm.execute()
            self.assertEqual(arm.tx_count,{'0x151':1})

    def test_stationary_unresponsive_joint_times_out_without_returning_success(self):
        with self.session() as arm:
            self.plan(arm);now=[10.]
            def drain(seconds):
                now[0]+=seconds
                arm.angle_seen={cid:now[0] for cid in arm.angle_seen}
                arm.motor_seen={j:now[0] for j in arm.motor_seen};arm.status_seen=now[0]
            with patch('piper_can_session.time.monotonic',side_effect=lambda:now[0]),\
                    patch.object(arm,'drain',side_effect=drain),\
                    self.assertRaisesRegex(Refused,'15 秒内'):
                arm.execute()
            self.assertEqual(arm.limit_tolerance_deg,1.)


if __name__=='__main__':unittest.main()
