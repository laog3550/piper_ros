"""并行预夹持的正解来源、运动连续性及抬升边界验证。"""
import math
import time
import unittest

import numpy as np

from pi05_pregrasp_motion import PregraspMotionGuard,flange_transform,heights


def parameters():
    return {'contact_confirm_seconds':.1,'contact_opening_span_mm':.2,
            'max_unverified_lift_mm':.5,'brake_distance_mm':5.,'joint_acceleration_deg_s2':180.}


class MotionTests(unittest.TestCase):
    def apply(self,guard,goal,previous,active=True):
        return guard.apply(goal,previous,.02,guarding=active,joint_lower=np.full(6,-math.pi),
                           joint_upper=np.full(6,math.pi))

    def test_mdh_matches_independent_can_initial_pose(self):
        # 来自 095034 原始 CAN 的关节及 0x2A2/3；保留 0.01 mm 的帧不同步余量。
        q=np.deg2rad([-1.863,.110,-.230,-1.109,21.455,5.355])
        np.testing.assert_allclose(flange_transform(q)[:3,3],[52.733,-2.360,180.809],atol=.015,rtol=0)

    def test_parallel_yaw_moves_and_does_not_freeze_other_arm_or_grippers(self):
        guard=PregraspMotionGuard(parameters(),'left');previous=np.zeros(16);initial=heights(previous[:6])
        for _ in range(30):
            goal=previous.copy();goal[0]+=.02;goal[7]+=.01;goal[6]=.05;goal[14]=-.3
            output=self.apply(guard,goal,previous)
            self.assertGreater(output[0],previous[0])
            self.assertEqual(output[7],goal[7]);self.assertEqual(output[6],.05);self.assertEqual(output[14],-.3)
            np.testing.assert_allclose(heights(output[:6]),initial,atol=1e-9)
            self.assertFalse(guard.record['pregrasp_height_projection'])
            previous=output

    def test_upward_motion_is_bounded_until_confirmation_then_resumes_smoothly(self):
        guard=PregraspMotionGuard(parameters(),'left');previous=np.zeros(16)
        floor=heights(previous[:6]);last_velocity=np.zeros(6);maximum_runtime=0.
        for _ in range(60):
            goal=previous.copy();goal[4]-=.04
            began=time.perf_counter();output=self.apply(guard,goal,previous)
            maximum_runtime=max(maximum_runtime,time.perf_counter()-began)
            self.assertTrue(np.all(heights(output[:6])<=floor+.5+1e-6))
            velocity=(output[:6]-previous[:6])/.02
            if not guard.record['pregrasp_hard_boundary_applied']:
                self.assertLessEqual(np.max(abs(velocity-last_velocity)),math.radians(180)*.02+1e-8)
            last_velocity=velocity;previous=output
        self.assertLess(maximum_runtime,.08)
        before=previous.copy()
        for _ in range(30):
            goal=previous.copy();goal[4]-=.04
            output=self.apply(guard,goal,previous,False)
            velocity=(output[:6]-previous[:6])/.02
            self.assertLessEqual(np.max(abs(velocity-last_velocity)),math.radians(180)*.02+1e-8)
            last_velocity=velocity;previous=output
        self.assertGreater(float(np.max(heights(previous[:6])-heights(before[:6]))),1.)

    def test_path_check_does_not_accept_safe_endpoints_with_an_upward_middle(self):
        guard=PregraspMotionGuard(parameters(),'left');start=np.zeros(6);end=start.copy();end[1]=-math.pi
        ceiling=np.maximum(heights(start),heights(end))+1.
        self.assertTrue(np.any(heights((start+end)/2)>ceiling))
        self.assertFalse(guard._safe_path(start,end,ceiling))

    def test_guard_rejects_bad_parameters_and_invalid_cycle(self):
        for change in [{'max_unverified_lift_mm':20.},{'joint_acceleration_deg_s2':float('nan')},
                       {'contact_confirm_seconds':True}]:
            with self.assertRaises(ValueError):PregraspMotionGuard(dict(parameters(),**change),'left')
        guard=PregraspMotionGuard(parameters(),'left')
        with self.assertRaises(ValueError):
            guard.apply(np.zeros(16),np.zeros(16),.1,guarding=True,
                        joint_lower=np.full(6,-3.),joint_upper=np.full(6,3.))

    def test_regular_model_motion_is_not_reported_as_a_pregrasp_hard_boundary(self):
        guard=PregraspMotionGuard(parameters(),'left');previous=np.zeros(16)
        goal=previous.copy();goal[0]=.04
        output=self.apply(guard,goal,previous,False)
        np.testing.assert_array_equal(output,goal)
        self.assertFalse(guard.record['pregrasp_hard_boundary_applied'])

    def test_right_guard_only_changes_right_joint_targets(self):
        guard=PregraspMotionGuard(parameters(),'right');previous=np.zeros(16)
        goal=previous.copy();goal[7]=.02;goal[0]=.04;goal[13]=.06;goal[15]=.2
        output=self.apply(guard,goal,previous)
        self.assertGreater(output[7],0.);self.assertLess(output[7],goal[7])
        self.assertEqual(output[0],goal[0]);self.assertEqual(output[13],.06);self.assertEqual(output[15],.2)

    def test_online_end_pose_requires_three_fresh_synchronized_frames(self):
        from unittest.mock import patch
        from execute_pi05_timed import ControlledArm
        from piper_can_session import Refused
        arm=ControlledArm.__new__(ControlledArm)
        arm.end_pose_parts={0x2A2:[52.733,-2.36],0x2A3:[180.809,165.955],0x2A4:[73.15,163.065]}
        arm.end_pose_seen={0x2A2:9.99,0x2A3:9.991,0x2A4:9.992}
        with patch('execute_pi05_timed.time.monotonic',return_value=10.):
            self.assertEqual(arm.get_end_pose()[:3],[52.733,-2.36,180.809])
            for times in [{0x2A2:9.,0x2A3:9.991,0x2A4:9.992},
                          {0x2A2:9.95,0x2A3:9.99,0x2A4:9.992}]:
                arm.end_pose_seen=times
                with self.assertRaises(Refused):arm.get_end_pose()
            arm.end_pose_parts.pop(0x2A4)
            with self.assertRaises(Refused):arm.get_end_pose()


if __name__=='__main__':unittest.main()
