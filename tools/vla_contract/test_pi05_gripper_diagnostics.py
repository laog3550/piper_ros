"""确认位置与力矩分开统计，不因其中一项跟随就宣称抓取通过。"""
import unittest
from pi05_gripper_diagnostics import summarize_coordination


def row(position, actual_position, target, actual, command=1.):
    record = {'position_m': position, 'actual_position_m': actual_position,
              'target_measured_effort_nm': target, 'actual_measured_effort_nm': actual,
              'effort_nm': command}
    return {'gripper_command': [record, dict(record)]}


class GripperDiagnosticsTests(unittest.TestCase):
    def test_position_tracking_does_not_hide_torque_failure(self):
        rows = [row(.044, .044, -1., 0.), row(.044, .0435, -.8, -.1, .8)]
        report = summarize_coordination(rows, {'effort_nm': [1., 1.]})
        side = report['sides']['left']
        self.assertAlmostEqual(side['position_error_mae_mm'], .25)
        self.assertAlmostEqual(side['effort_error_mae_nm'], .85)
        self.assertAlmostEqual(side['position_near_goal']['effort_error_mae_nm'], .85)
        self.assertEqual(side['command_cap_fraction'], .5)
        self.assertNotIn('passed', report)
        self.assertNotIn('passed', side)

    def test_matched_torque_does_not_hide_position_error(self):
        report = summarize_coordination([row(.04, .05, -.4, -.4)], {'effort_nm': [1., 1.]})
        side = report['sides']['right']
        self.assertAlmostEqual(side['position_error_mae_mm'], 10.)
        self.assertEqual(side['effort_error_mae_nm'], 0.)
        self.assertEqual(side['target_effort_median_nm'], -.4)
        self.assertIsNone(side['position_near_goal']['effort_error_mae_nm'])

    def test_no_actions_does_not_claim_valid_measurements(self):
        report = summarize_coordination([], {'effort_nm': [1., 1.]})
        for side in report['sides'].values():
            self.assertFalse(side['available'])
            self.assertEqual(side['samples'], 0)

    def test_invalid_statistics_cannot_be_reported_as_finite_tracking(self):
        with self.assertRaises(ValueError):
            summarize_coordination([row(.04, .04, -.4, float('nan'))], {'effort_nm': [1., 1.]})


if __name__ == '__main__':unittest.main()
