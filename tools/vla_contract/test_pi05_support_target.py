"""无硬件验证模型目标筛选、实测到位、静止保持及正常放置交接。"""
import unittest

import numpy as np

from pi05_support_target import GoalSupportArmHold, validate_target


def settings(**changes):
    from test_pi05_support_hold import settings as legacy_settings
    cfg = legacy_settings(max_hold_seconds=60.)
    cfg['model_target'] = {
        'schema_version': 'piper_support_model_target/1',
        'lookahead_start_seconds': 0.5,
        'lookahead_end_seconds': 1.2,
        'forecast_span_deg': 5.0,
        'history_span_deg': 8.0,
        'history_window_seconds': 1.2,
        'confirm_seconds': 0.6,
        'min_chunks': 4,
        'arrival_error_deg': 1.5,
        'arrival_span_deg': 1.0,
        'arrival_confirm_seconds': 0.4,
        'transition_seconds': 0.5,
        'reach_timeout_seconds': 6.0,
        'acquisition_timeout_seconds': 12.0,
        'release_min_chunks': 4,
    }
    cfg['model_target'].update(changes)
    return cfg


class SupportTargetTests(unittest.TestCase):
    def setUp(self):
        self.hold = GoalSupportArmHold(settings())
        self.hold.configure_goal_limits(np.full(6, -1.), np.full(6, 1.))
        self.hold.reset_for_transport(0.)
        self.now = 0.
        self.sequence = 0

    def tick(self, goal=.3, actual=0., command=0., *, fresh=True, other=True, moving=False):
        self.now += .1
        if fresh:self.sequence += 1
        cmd, measured, observed = np.zeros((3, 16))
        cmd[7], measured[7] = command, actual
        cmd[13] = measured[13] = .009
        cmd[15] = measured[15] = -.4
        actions = np.zeros((16, 16));actions[:, 7] = goal
        if moving:actions[:, 7] = np.linspace(0., .8, 16)
        if other:actions[-1, 0] = .3
        feedback = [{}, {'position_m': .010, 'effort_nm': -.4, 'status': 64}]
        return self.hold.update(now=self.now, actual=measured, command=cmd, feedback=feedback,
            predicted=actions, observed=observed, elapsed=0., sequence=self.sequence)

    def select(self):
        for _ in range(20):
            if self.tick() == 'target_selected':return
        self.fail('稳定的模型平台未选择为目标')

    def arrive(self):
        for _ in range(10):
            if self.tick(actual=.3, command=.3) == 'locked':return
        self.fail('实测到位后未进入保持')

    def test_selects_future_target_and_does_not_freeze_current_midway_pose(self):
        self.select()
        self.assertFalse(self.hold.active)
        self.assertTrue(self.hold.engaged)
        self.assertEqual(self.hold.phase, 'reaching')
        self.assertAlmostEqual(self.hold.target[7], .3)
        self.assertEqual(self.hold.indices.tolist(), [7, 8, 9, 10, 11, 12])
        for _ in range(5):self.tick(goal=.8, actual=0., command=.3)
        self.assertFalse(self.hold.active)
        self.assertAlmostEqual(self.hold.target[7], .3)
        self.arrive()
        self.assertTrue(self.hold.active)
        desired = np.ones(16) * .4
        result = self.hold.apply(desired)
        np.testing.assert_array_equal(result[7:13], self.hold.target[7:13])
        np.testing.assert_array_equal(result[[6, 13, 14, 15]], desired[[6, 13, 14, 15]])
        self.assertLessEqual(self.hold.record()['arrival_error_deg'], 1.5)

    def test_motion_in_horizon_and_disagreeing_chunks_do_not_form_stop_goal(self):
        for _ in range(30):self.tick(moving=True)
        self.assertIsNone(self.hold.target)
        for i in range(30):self.tick(goal=.3 if i % 2 else -.3)
        self.assertIsNone(self.hold.target)

    def test_same_chunk_cannot_confirm_arrival_target(self):
        for _ in range(25):self.tick(fresh=False)
        self.assertIsNone(self.hold.target)

    def test_goal_is_projected_into_existing_command_limits(self):
        self.hold.configure_goal_limits(np.full(6, -.1), np.full(6, .1))
        for _ in range(20):
            if self.tick(goal=.3) == 'target_selected':break
        self.assertAlmostEqual(self.hold.target[7], .1)

    def test_reach_timeout_stops_instead_of_reporting_stationary(self):
        self.select()
        with self.assertRaisesRegex(ValueError, '未到模型停留目标'):
            for _ in range(65):self.tick(goal=.3, actual=0., command=0.)
        self.assertFalse(self.hold.active)
        self.assertTrue(self.hold.engaged)
        self.assertEqual(self.hold.phase, 'fault')

    def test_feedback_gap_cannot_count_as_stable_arrival(self):
        self.select()
        self.tick(actual=.3, command=.3)
        self.now += .2
        with self.assertRaisesRegex(ValueError, '反馈周期中断'):
            self.tick(actual=.3, command=.3)
        self.assertFalse(self.hold.active)

    def test_acquisition_timeout_does_not_pick_an_arbitrary_current_pose(self):
        with self.assertRaisesRegex(ValueError, '尚未形成稳定'):
            for _ in range(125):self.tick(moving=True)
        self.assertIsNone(self.hold.target)

    def test_cannot_open_before_arrival_and_holding_handoff(self):
        self.select()
        self.assertFalse(self.hold.allows_gripper_release)
        with self.assertRaises(ValueError):self.hold.release_for_transport(self.now)
        self.arrive()
        self.assertFalse(self.hold.allows_gripper_release)
        for _ in range(12):self.tick(actual=.3, command=.3)
        # 一个旧块和方向交替的预测均不能解除保持。
        for _ in range(10):self.tick(goal=.7, actual=.3, command=.3, fresh=False)
        for i in range(8):self.tick(goal=.7 if i % 2 else -.1, actual=.3, command=.3)
        self.assertTrue(self.hold.active)
        for _ in range(10):
            if self.tick(goal=.7, actual=.3, command=.3) == 'released':break
        self.assertTrue(self.hold.allows_gripper_release)
        self.assertFalse(self.hold.active)
        for _ in range(5):self.tick()
        self.assertEqual(self.hold.phase, 'released')
        self.hold.reset_for_transport(self.now)
        self.assertFalse(self.hold.allows_gripper_release)
        self.assertIsNone(self.hold.target)

    def test_invalid_settings_and_missing_limits_are_rejected(self):
        for change in [{'typo': 1}, {'min_chunks': 1}, {'arrival_error_deg': 4.},
                       {'lookahead_start_seconds': .8, 'lookahead_end_seconds': .6}]:
            with self.subTest(change=change), self.assertRaises(ValueError):
                validate_target({**settings()['model_target'], **change})
        self.hold.goal_lower = None
        with self.assertRaisesRegex(ValueError, '尚未绑定执行限位'):self.tick()


if __name__ == '__main__':unittest.main()
