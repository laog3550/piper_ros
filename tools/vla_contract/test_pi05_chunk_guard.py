"""验证原始动作拒绝、时效、混合单位和执行限幅。"""
import unittest
import numpy as np
from pi05_chunk_guard import Limiter,desired_at,transition_target,gripper_command_counts,validate,JOINTS,GRIPPERS,ActionValidationError,LOWER,UPPER,RAW_CLOSED


class GuardTests(unittest.TestCase):
    def setUp(self):
        self.state=np.zeros(14)
        self.state[GRIPPERS]=[-.0017,-.0011]
        self.actions=np.tile(self.state,(16,1))

    def test_reject_nonfinite_and_uncommandable_joint(self):
        bad=self.actions.copy();bad[0,0]=np.nan
        with self.assertRaises(ValueError):validate(bad,self.state)
        bad=self.actions.copy();bad[0,1]=np.deg2rad(-3)
        with self.assertRaises(ValueError):validate(bad,self.state)

    def test_schedule_uses_reference_time_and_rejects_expired_chunk(self):
        self.actions[:,0]=np.arange(1,17)
        self.assertAlmostEqual(desired_at(self.actions,self.state,.05)[0],.5)
        self.assertAlmostEqual(desired_at(self.actions,self.state,.25)[0],2.5)
        with self.assertRaises(ValueError):desired_at(self.actions,self.state,1.6)

    def test_rejection_identifies_both_arms_steps_and_degree_limits(self):
        bad=self.actions.copy();bad[0,1]=np.deg2rad(-3);bad[15,9]=np.deg2rad(4)
        with self.assertRaises(ActionValidationError) as caught:validate(bad,self.state)
        left,right=caught.exception.details
        self.assertEqual((left['arm'],left['joint'],left['step_number']),('left','joint2',1))
        self.assertAlmostEqual(left['lower_deg'],-2)
        self.assertAlmostEqual(left['excess_deg'],1)
        self.assertEqual((right['arm'],right['joint'],right['step_number']),('right','joint3',16))
        self.assertAlmostEqual(right['upper_deg'],2)
        self.assertAlmostEqual(right['excess_deg'],2)

    def test_gripper_rejection_keeps_raw_millimetre_units(self):
        bad=self.actions.copy();bad[4,13]=.106
        with self.assertRaises(ActionValidationError) as caught:validate(bad,self.state)
        row=caught.exception.details[0]
        self.assertEqual((row['arm'],row['step_number']),('right',5))
        self.assertAlmostEqual(row['target_raw_mm'],106)
        self.assertEqual(row['upper_raw_mm'],105)

    def test_velocity_excursion_and_joint_order_under_reversing_targets(self):
        limiter=Limiter(self.state)
        previous=self.state.copy()
        for i in range(400):
            target=self.state.copy();target[JOINTS]=np.deg2rad(100 if i<200 else -100);target[GRIPPERS]=.05
            current=limiter.step(target,.02)
            self.assertLessEqual(np.max(abs(current[JOINTS]-previous[JOINTS])),np.deg2rad(3)*.02+1e-12)
            self.assertLessEqual(np.max(abs(current[GRIPPERS]-previous[GRIPPERS])),.002*.02+1e-12)
            self.assertLessEqual(np.max(abs(current[JOINTS]-self.state[JOINTS])),np.deg2rad(5)+1e-12)
            self.assertLessEqual(np.max(abs(current[GRIPPERS]-self.state[GRIPPERS])),.002+1e-12)
            previous=current

    def test_command_limit_margin_keeps_joint_targets_inside_soft_limit(self):
        limiter=Limiter(self.state,joint_velocity_deg_s=1000.,joint_excursion_deg=1000.,limit_margin_deg=.2)
        target=self.state.copy();target[4]=np.deg2rad(80);target[GRIPPERS]=-.001
        for _ in range(5):current=limiter.step(target,.04)
        self.assertLessEqual(np.rad2deg(current[4]),70-.2+1e-9)
        with self.assertRaises(ValueError):Limiter(self.state,limit_margin_deg=.6)

    def test_joint5_inner_margin_respects_both_sides_and_stricter_driver_limits(self):
        margins=[.2,.2,.2,.2,2.5,.2]
        for dim in (14,16):
            state=np.r_[self.state,[.1,-.2]] if dim==16 else self.state.copy()
            lower=np.tile(LOWER,2);upper=np.tile(UPPER,2)
            lower[4]=np.deg2rad(-65);upper[4]=np.deg2rad(60)
            before_lower=lower.copy();before_upper=upper.copy()
            limiter=Limiter(state,joint_velocity_deg_s=1000.,joint_excursion_deg=1000.,
                limit_margin_deg=.2,joint_limit_margins_deg=margins,driver_lower=lower,driver_upper=upper)
            target=state.copy();target[JOINTS]=upper+np.deg2rad(10)
            for _ in range(12):current=limiter.step(target,.04)
            np.testing.assert_allclose(current[JOINTS],upper-np.deg2rad(margins*2),atol=1e-12)
            self.assertAlmostEqual(np.rad2deg(current[4]),57.5)
            self.assertAlmostEqual(np.rad2deg(current[11]),67.5)
            target[JOINTS]=lower-np.deg2rad(10)
            for _ in range(12):current=limiter.step(target,.04)
            np.testing.assert_allclose(current[JOINTS],lower+np.deg2rad(margins*2),atol=1e-12)
            np.testing.assert_array_equal(lower,before_lower);np.testing.assert_array_equal(upper,before_upper)
            if dim==16:np.testing.assert_array_equal(current[14:],state[14:])

    def test_joint_margin_and_driver_limits_reject_invalid_configuration(self):
        for margins in ([.2]*5,[.1]*6,[.2]*4+[float('nan'),.2],[.2]*4+[5.01,.2]):
            with self.subTest(margins=margins),self.assertRaises(ValueError):
                Limiter(self.state,limit_margin_deg=.2,joint_limit_margins_deg=margins)
        with self.assertRaises(ValueError):Limiter(self.state,driver_lower=np.zeros(12))
        lower=np.tile(LOWER,2);upper=np.tile(UPPER,2)
        lower[4]=0;upper[4]=np.deg2rad(4)
        with self.assertRaises(ValueError):
            Limiter(self.state,joint_limit_margins_deg=[.2,.2,.2,.2,2.5,.2],driver_lower=lower,driver_upper=upper)

    def test_transition_target_starts_at_anchor_and_decays_to_new_chunk(self):
        desired=np.full(14,.1);offset=np.full(14,.05)
        np.testing.assert_allclose(transition_target(desired,offset,0.),desired+offset)
        np.testing.assert_allclose(transition_target(desired,offset,.5),desired+offset*.25)
        np.testing.assert_allclose(transition_target(desired,offset,1.),desired)
        for progress in (-.01,1.01,np.nan):
            with self.subTest(progress=progress),self.assertRaises(ValueError):
                transition_target(desired,offset,progress)
        with self.assertRaises(ValueError):transition_target(desired[:-1],offset,0.)

    def test_negative_raw_gripper_is_closed_without_absolute_value(self):
        self.assertEqual(gripper_command_counts(-.0018,0),0)
        self.assertEqual(gripper_command_counts(-.0011,1),0)
        self.assertEqual(gripper_command_counts(-.0013,0),500)
        self.assertEqual(gripper_command_counts(-.003,0),0)

    def test_initial_closed_command_preserves_feedback_and_wire_target(self):
        for dim in (14,16):
            for offsets in ((-.0003,-.0003),(0.,0.),(.0002,.02),(-.0003,.02)):
                with self.subTest(dim=dim,offsets=offsets):
                    state=np.r_[self.state,[.09,.043]] if dim==16 else self.state.copy()
                    state[GRIPPERS]=RAW_CLOSED+offsets
                    original=state.copy()
                    limiter=Limiter(state)
                    np.testing.assert_array_equal(state,original)
                    np.testing.assert_array_equal(limiter.initial,original)
                    np.testing.assert_array_equal(limiter.position[JOINTS],state[JOINTS])
                    if dim==16:np.testing.assert_array_equal(limiter.position[14:],state[14:])
                    for arm,index in enumerate(GRIPPERS):
                        self.assertEqual(gripper_command_counts(limiter.position[index],arm),
                                         gripper_command_counts(state[index],arm))
                    held=limiter.position.copy()
                    for dt in (.001,.02,.04):
                        np.testing.assert_array_equal(limiter.step(held,dt),held)


if __name__=='__main__':unittest.main()
