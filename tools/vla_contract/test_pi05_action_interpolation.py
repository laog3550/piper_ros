"""验证关节插值的节点、速度连续性、保形性及执行门禁。"""
import unittest

import numpy as np

from pi05_action_interpolation import ActionInterpolator
from pi05_chunk_guard import JOINTS, Limiter, desired_at
from pi05_motion_handoff import InactiveArmHold, VelocityContinuousTransition, velocity_at


class InterpolationTests(unittest.TestCase):
    def chunk(self, dim=16):
        rng = np.random.default_rng(20261209)
        points = rng.uniform(-.4, .4, (17, dim))
        points[:, [6, 13]] = rng.uniform(0., .08, (17, 2))
        return points[1:], points[0]

    def test_linear_mode_reproduces_existing_positions_and_velocities(self):
        for dim in (14, 16):
            actions, state = self.chunk(dim)
            curve = ActionInterpolator(actions, state, 'linear')
            for t in np.linspace(0., 1.599999, 333):
                np.testing.assert_allclose(curve.position(t), desired_at(actions, state, t), atol=1e-14)
                np.testing.assert_allclose(curve.velocity(t), velocity_at(actions, state, t), atol=1e-14)

    def test_passes_through_knots_and_retains_linear_gripper_and_effort(self):
        actions, state = self.chunk()
        curve = ActionInterpolator(actions, state, 'monotone_cubic')
        for index in range(16):
            np.testing.assert_allclose(curve.position(index*.1), state if index == 0 else actions[index-1], atol=1e-14)
        np.testing.assert_allclose(curve.position(1.6-1e-12), actions[-1], atol=1e-10)
        for t in np.linspace(0., 1.599999, 181):
            np.testing.assert_allclose(curve.position(t)[[6, 13, 14, 15]],
                                       desired_at(actions, state, t)[[6, 13, 14, 15]], atol=1e-14)

    def test_joint_velocities_are_continuous_at_every_internal_knot(self):
        actions, state = self.chunk()
        curve = ActionInterpolator(actions, state, 'monotone_cubic')
        eps = 1e-10
        for t in np.arange(1, 16)*.1:
            np.testing.assert_allclose(curve.velocity(t-eps)[JOINTS], curve.velocity(t+eps)[JOINTS], atol=2e-7)
            np.testing.assert_allclose((curve.position(t+eps)-curve.position(t-eps))[JOINTS]/(2*eps),
                                       curve.velocity(t)[JOINTS], atol=2e-6)

    def test_nonmonotonic_and_flat_segments_never_overshoot_either_endpoint(self):
        actions, state = self.chunk()
        actions[3:7, 0] = .2
        actions[8:12, 7] = -.1
        curve = ActionInterpolator(actions, state, 'monotone_cubic')
        for index in range(16):
            lower = np.minimum(curve.points[index], curve.points[index+1])
            upper = np.maximum(curve.points[index], curve.points[index+1])
            for u in np.linspace(0., .999999, 41):
                sample = curve.position((index+u)*.1)
                self.assertTrue(np.all(sample >= lower-1e-14))
                self.assertTrue(np.all(sample <= upper+1e-14))

    def test_uniform_motion_does_not_add_slowdown(self):
        state = np.zeros(14)
        actions = np.arange(1, 17)[:, None]*np.full((1, 14), .01)
        curve = ActionInterpolator(actions, state, 'monotone_cubic')
        for t in np.linspace(0., 1.599999, 101):
            np.testing.assert_allclose(curve.position(t), .1*t, atol=1e-14)
            np.testing.assert_allclose(curve.velocity(t), .1, atol=1e-14)

    def test_transition_uses_cubic_position_and_velocity_at_both_ends(self):
        actions, state = self.chunk()
        curve = ActionInterpolator(actions, state, 'monotone_cubic')
        transition = VelocityContinuousTransition(.3, interpolation='monotone_cubic')
        start = .23
        position = np.full(16, .01)
        velocity = np.full(16, -.02)
        transition.begin(actions, state, 0., position=position, velocity=velocity, anchor_time=start)
        def sample(t):
            return transition.apply(curve.position(t), t)
        eps = 1e-8
        np.testing.assert_allclose(sample(start), position, atol=1e-14)
        np.testing.assert_allclose((sample(start+eps)-sample(start))/eps, velocity, atol=1e-5)
        end = start+.3
        np.testing.assert_allclose(sample(end), curve.position(end), atol=1e-14)
        np.testing.assert_allclose((sample(end)-sample(end-eps))/eps, curve.velocity(end), atol=1e-5)

    def test_stage_hold_and_final_limiter_remain_effective(self):
        state = np.zeros(16)
        actions = np.tile(state, (16, 1))
        actions[:, [0, 7]] = .5
        hold = InactiveArmHold(state, active_side='left')
        curve = ActionInterpolator(hold.apply(actions), hold.apply(state), 'monotone_cubic')
        limiter = Limiter(state, joint_velocity_deg_s=3., joint_excursion_deg=1.)
        previous = limiter.position.copy()
        for t in np.arange(1, 80)*.02:
            desired = curve.position(t)
            np.testing.assert_array_equal(desired[hold.indices], state[hold.indices])
            applied = limiter.step(desired, .02)
            self.assertLessEqual(np.max(abs(applied[JOINTS]-previous[JOINTS])), np.deg2rad(3)*.02+1e-12)
            self.assertLessEqual(np.max(abs(applied[JOINTS]-state[JOINTS])), np.deg2rad(1)+1e-12)
            previous = applied

    def test_rejects_bad_input_and_expired_times_and_copies_knots(self):
        actions, state = self.chunk()
        curve = ActionInterpolator(actions, state, 'monotone_cubic')
        expected = curve.position(.23)
        actions[:] = 7.
        state[:] = 8.
        np.testing.assert_array_equal(curve.position(.23), expected)
        for t in (-.01, 1.6, np.inf, np.nan):
            with self.assertRaises(ValueError):
                curve.position(t)
            with self.assertRaises(ValueError):
                curve.velocity(t)
        with self.assertRaises(ValueError):
            ActionInterpolator(actions, state, 'spline')
        with self.assertRaises(ValueError):
            ActionInterpolator(actions[:-1], state)
        actions[0, 0] = np.nan
        with self.assertRaises(ValueError):
            ActionInterpolator(actions, state)


if __name__ == '__main__':
    unittest.main()
