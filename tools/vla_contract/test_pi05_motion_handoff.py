"""连续交接与阶段保持的数值回归，不连接硬件。"""
import unittest

import numpy as np

from pi05_chunk_guard import desired_at
from pi05_motion_handoff import InactiveArmHold,VelocityContinuousTransition,velocity_at


class TransitionTests(unittest.TestCase):
    def ramp(self, reference=0., dim=14):
        state=np.zeros(dim);state[0]=reference
        actions=np.tile(state,(16,1));actions[:,0]=reference+np.arange(1,17)*.1
        return actions,state

    def test_matches_position_and_velocity_at_both_ends(self):
        actions,state=self.ramp()
        start=.23;position=np.zeros(14);position[0]=.6
        velocity=np.zeros(14);velocity[0]=-.4
        transition=VelocityContinuousTransition(.3)
        transition.begin(actions,state,0.,position=position,velocity=velocity,anchor_time=start)
        def sample(t):return transition.apply(desired_at(actions,state,t),t)
        np.testing.assert_allclose(sample(start),position,atol=1e-12)
        eps=1e-7
        np.testing.assert_allclose((sample(start+eps)-sample(start))/eps,velocity,atol=1e-5)
        end=start+.3
        np.testing.assert_allclose(sample(end),desired_at(actions,state,end),atol=1e-12)
        np.testing.assert_allclose((sample(end)-sample(end-eps))/eps,velocity_at(actions,state,end),atol=1e-5)

    def test_frequent_consistent_ramp_does_not_restart_from_zero_speed(self):
        # 每0.12秒接入，0.3秒过渡永远尚未结束；接入时必须保留已下发速度。
        transition=VelocityContinuousTransition(.3)
        position=np.zeros(14);velocity=np.zeros(14);velocity[0]=1.
        speeds=[]
        for k in range(501):
            now=k*.02
            if k%6==0:
                reference=now-.2
                actions,state=self.ramp(reference)
                transition.begin(actions,state,reference,position=position,velocity=velocity,
                                 anchor_time=now if k==0 else now-.02)
            if k:
                previous=position.copy()
                position=transition.apply(desired_at(actions,state,now-reference),now)
                velocity=(position-previous)/.02
                speeds.append(velocity[0])
        np.testing.assert_allclose(speeds,1.,atol=1e-9)

    def test_anchor_before_new_observation_preserves_fast_handoff(self):
        actions,state=self.ramp(.12)
        position=np.zeros(14);position[0]=.1
        velocity=np.zeros(14);velocity[0]=1.
        transition=VelocityContinuousTransition(.3)
        transition.begin(actions,state,.12,position=position,velocity=velocity,anchor_time=.1)
        np.testing.assert_allclose(transition.apply(desired_at(actions,state,0.),.12),state,atol=1e-12)

    def test_stopped_or_limited_previous_command_is_the_velocity_anchor(self):
        actions,state=self.ramp()
        transition=VelocityContinuousTransition(.3)
        position=np.zeros(14);position[0]=.02
        transition.begin(actions,state,0.,position=position,velocity=np.zeros(14),anchor_time=.2)
        eps=1e-7
        at_start=transition.apply(desired_at(actions,state,.2),.2)
        after=transition.apply(desired_at(actions,state,.2+eps),.2+eps)
        self.assertAlmostEqual(float((after[0]-at_start[0])/eps),0.,places=4)

    def test_rejects_invalid_duration_shape_and_time(self):
        for seconds in (0.,-.1,np.nan,np.inf,.6):
            with self.assertRaises(ValueError):VelocityContinuousTransition(seconds)
        actions,state=self.ramp()
        transition=VelocityContinuousTransition(.3)
        with self.assertRaises(ValueError):transition.apply(state,0.)
        with self.assertRaises(ValueError):transition.begin(actions,state,0.,position=state[:-1],velocity=state,anchor_time=.2)
        with self.assertRaises(ValueError):transition.begin(actions,state,0.,position=state,velocity=state,anchor_time=np.nan)


class StageHoldTests(unittest.TestCase):
    def test_hold_is_fixed_across_feedback_and_actions_until_release_completed(self):
        initial=np.arange(16,dtype=float)/100
        hold=InactiveArmHold(initial,active_side='left')
        original_target=initial.copy();initial[:]=9.
        for phase in ('await_closing','preclosing','acquiring','await_fresh','holding','releasing'):
            self.assertFalse(hold.release(phase,1.))
            model=np.ones((16,16))*2
            actual=hold.apply(model)
            np.testing.assert_array_equal(actual[:,hold.indices],np.broadcast_to(original_target[hold.indices],(16,8)))
            np.testing.assert_array_equal(actual[:,:7],model[:,:7])
            np.testing.assert_array_equal(actual[:,14],model[:,14])
        self.assertTrue(hold.release('released',2.))
        self.assertFalse(hold.release('released',3.))
        np.testing.assert_array_equal(hold.apply(model),model)
        self.assertEqual(hold.record()['released_at_monotonic'],2.)

    def test_symmetric_right_grasp_holds_left_and_position_only_is_supported(self):
        initial=np.arange(14,dtype=float)/100
        hold=InactiveArmHold(initial,active_side='right')
        actual=hold.apply(np.ones(14))
        np.testing.assert_array_equal(actual[:7],initial[:7])
        np.testing.assert_array_equal(actual[7:],np.ones(7))
        self.assertEqual(hold.side,'left')

    def test_nonfinite_unused_prediction_is_not_hidden(self):
        hold=InactiveArmHold(np.zeros(16),active_side='left')
        value=np.zeros(16);value[8]=np.nan
        with self.assertRaises(ValueError):hold.apply(value)
        with self.assertRaises(ValueError):hold.apply(np.zeros(14))


if __name__=='__main__':unittest.main()
