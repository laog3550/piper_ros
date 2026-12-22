"""无硬件验证支撑臂保持的触发、锁存、释放与配置校验。"""
import json
import unittest

import numpy as np

from pi05_support_hold import SupportArmHold, validate_settings
from pi05_chunk_guard import RAW_CLOSED


def settings(**overrides):
    base = {
        'schema_version': 'piper_support_hold/1',
        'enabled': True,
        'side': 'right',
        'contact_opening_span_mm': 1.5,
        'contact_effort_nm': .08,
        'contact_confirm_seconds': .5,
        'latch_window_seconds': .5,
        'latch_max_target_span_deg': 12.,
        'other_active_deg': 5.,
        'other_active_confirm_seconds': .3,
        'latch_confirm_seconds': .5,
        'release_delta_deg': 6.,
        'release_confirm_seconds': .3,
        'min_hold_seconds': .2,
        'max_hold_seconds': 5.,
        'rearm_seconds': 1.,
        'freeze_gripper': True,
        'hold_when_other_held': True,
    }
    base.update(overrides)
    return base


def make_state(right_deg=(0.,)*6, left_deg=(0.,)*6, opening=.06, effort=-.25):
    state = np.zeros(16)
    state[0:6] = np.deg2rad(left_deg)
    state[7:13] = np.deg2rad(right_deg)
    state[13] = RAW_CLOSED[1] + opening
    state[15] = effort
    return state


def make_feedback(opening=.06, effort=-.25, status=0x40):
    return [
        {'position_m': 0., 'effort_nm': 0., 'status': 0x40},
        {'position_m': opening, 'effort_nm': effort, 'status': status},
    ]


def make_predicted(observed, *, other_jump_deg=10., support_jump_deg=0.):
    predicted = np.tile(observed, (16, 1))
    predicted[-1, 0:6] += np.deg2rad(other_jump_deg)
    predicted[-1, 7:13] += np.deg2rad(support_jump_deg)
    return predicted


class SupportHoldTests(unittest.TestCase):
    def run_until(self, hold, cycles, *, observed, command, feedback, predicted, start=0., other_held=False):
        event = None
        now = start
        for _ in range(cycles):
            now += .02
            event = hold.update(now=now, actual=observed, command=command, feedback=feedback,
                                predicted=predicted, observed=observed, elapsed=.2,
                                other_held=other_held)
            if event is not None:
                break
        return event, now

    def test_record_serializes_when_contact_span_fails(self):
        observed = make_state()
        hold = SupportArmHold(settings(), dim=16)
        now = 0.
        for index in range(70):
            now += .02
            feedback = make_feedback(opening=.06 if index % 2 else .063)
            hold.update(now=now, actual=observed, command=observed, feedback=feedback,
                        predicted=make_predicted(observed), observed=observed, elapsed=.2)
        self.assertIs(type(hold.contact_ready), bool)
        self.assertIs(hold.contact_ready, False)
        self.assertIn('"contact_ready": false', json.dumps(hold.record()))

    def test_validation_rejects_unknown_bad_or_conflicting_values(self):
        with self.assertRaises(ValueError):
            validate_settings({**settings(), 'unknown': 1})
        with self.assertRaises(ValueError):
            validate_settings(settings(side='middle'))
        with self.assertRaises(ValueError):
            validate_settings(settings(contact_confirm_seconds=.01))
        with self.assertRaises(ValueError):
            validate_settings(settings(max_hold_seconds=1.))
        with self.assertRaises(ValueError):
            validate_settings(settings(freeze_gripper=1))
        with self.assertRaises(ValueError):
            validate_settings(settings(hold_when_other_held=1))
        self.assertTrue(validate_settings(settings())['enabled'])

    def test_latches_and_holds_joints_gripper_and_effort(self):
        observed = make_state()
        hold = SupportArmHold(settings(), dim=16)
        predicted = make_predicted(observed)
        feedback = make_feedback()
        event, now = self.run_until(hold, 80, observed=observed, command=observed,
                                    feedback=feedback, predicted=predicted)
        self.assertEqual(event, 'locked')
        self.assertTrue(hold.active)
        self.assertGreaterEqual(now, 1.)
        applied = hold.apply(np.zeros(16))
        np.testing.assert_array_equal(applied[hold.hold_indices], observed[hold.hold_indices])
        self.assertEqual(applied[15], observed[15])
        record = hold.record()
        self.assertEqual(record['side'], 'right')
        self.assertTrue(record['active'])
        self.assertEqual(record['held_indices'], [7, 8, 9, 10, 11, 12, 13])

    def test_does_not_latch_without_contact_other_motion_or_stable_target(self):
        observed = make_state()
        cases = {
            'no_contact': (make_feedback(effort=0.), make_predicted(observed), observed),
            'other_idle': (make_feedback(), make_predicted(observed, other_jump_deg=2.), observed),
        }
        for name, (feedback, predicted, command) in cases.items():
            with self.subTest(name=name):
                hold = SupportArmHold(settings(), dim=16)
                event, _ = self.run_until(hold, 100, observed=observed, command=command,
                                          feedback=feedback, predicted=predicted)
                self.assertIsNone(event)
                self.assertFalse(hold.active)
        moving = observed.copy()
        hold = SupportArmHold(settings(), dim=16)
        event = None
        now = 0.
        for index in range(100):
            now += .02
            moving[7] = observed[7] + np.deg2rad(10. if index % 2 else -10.)
            event = hold.update(now=now, actual=observed, command=moving, feedback=make_feedback(),
                                predicted=make_predicted(observed), observed=observed, elapsed=.2)
            if event is not None:
                break
        self.assertIsNone(event)
        self.assertFalse(hold.active)

    def test_held_other_arm_allows_latch_while_support_is_stable(self):
        observed = make_state()
        hold = SupportArmHold(settings(), dim=16)
        event, _ = self.run_until(hold, 80, observed=observed, command=observed,
                                  feedback=make_feedback(), predicted=make_predicted(observed, other_jump_deg=0.),
                                  other_held=True)
        self.assertEqual(event, 'locked')
        self.assertTrue(hold.active)
        self.assertTrue(hold.record()['other_held'])

    def test_releases_on_sustained_model_intent_after_minimum_hold(self):
        observed = make_state()
        hold = SupportArmHold(settings(), dim=16)
        event, now = self.run_until(hold, 80, observed=observed, command=observed,
                                    feedback=make_feedback(), predicted=make_predicted(observed))
        self.assertEqual(event, 'locked')
        event, now = self.run_until(hold, 20, observed=observed, command=observed,
                                    feedback=make_feedback(), predicted=make_predicted(observed), start=now)
        self.assertIsNone(event)
        event, now = self.run_until(hold, 30, observed=observed, command=observed,
                                    feedback=make_feedback(),
                                    predicted=make_predicted(observed, support_jump_deg=10.), start=now)
        self.assertEqual(event, 'released')
        self.assertFalse(hold.active)
        self.assertEqual(hold.release_reason, 'model_intent')
        self.assertFalse(any(hold.apply(np.zeros(16))))

    def test_releases_when_gripper_contact_is_lost(self):
        observed = make_state()
        hold = SupportArmHold(settings(), dim=16)
        event, now = self.run_until(hold, 80, observed=observed, command=observed,
                                    feedback=make_feedback(), predicted=make_predicted(observed))
        self.assertEqual(event, 'locked')
        event, _ = self.run_until(hold, 40, observed=observed, command=observed,
                                  feedback=make_feedback(opening=.10), predicted=make_predicted(observed), start=now)
        self.assertEqual(event, 'released')
        self.assertEqual(hold.release_reason, 'contact_lost')

    def test_releases_at_maximum_hold_and_rearms(self):
        observed = make_state()
        hold = SupportArmHold(settings(max_hold_seconds=5.), dim=16)
        event, now = self.run_until(hold, 80, observed=observed, command=observed,
                                    feedback=make_feedback(), predicted=make_predicted(observed))
        self.assertEqual(event, 'locked')
        event = None
        for _ in range(260):
            now += .02
            event = hold.update(now=now, actual=observed, command=observed, feedback=make_feedback(),
                                predicted=make_predicted(observed), observed=observed, elapsed=.2)
            if event is not None:
                break
        self.assertEqual(event, 'released')
        self.assertEqual(hold.release_reason, 'max_hold')
        event, _ = self.run_until(hold, 80, observed=observed, command=observed,
                                  feedback=make_feedback(), predicted=make_predicted(observed), start=now)
        self.assertEqual(event, 'locked')

    def test_apply_supports_batched_targets_and_rejects_bad_shapes(self):
        observed = make_state()
        hold = SupportArmHold(settings(), dim=16)
        event, _ = self.run_until(hold, 80, observed=observed, command=observed,
                                  feedback=make_feedback(), predicted=make_predicted(observed))
        self.assertEqual(event, 'locked')
        batch = np.zeros((3, 16))
        applied = hold.apply(batch)
        self.assertEqual(applied.shape, (3, 16))
        for row in applied:
            np.testing.assert_array_equal(row[hold.hold_indices], observed[hold.hold_indices])
        with self.assertRaises(ValueError):
            hold.apply(np.zeros(15))

    def test_record_and_metadata_are_json_safe(self):
        hold = SupportArmHold(settings(), dim=16)
        record = hold.record()
        self.assertEqual(record['phase'], 'idle')
        self.assertFalse(record['active'])
        metadata = hold.metadata()
        self.assertEqual(metadata['schema_version'], 'piper_support_hold/1')
        self.assertEqual(metadata['settings']['side'], 'right')


if __name__ == '__main__':
    unittest.main()
