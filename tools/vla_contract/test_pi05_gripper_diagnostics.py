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


class RightBoxOpeningTests(unittest.TestCase):
    def sample(self, i, opening=4.7, command=70., phase='await_open'):
        sample = row(command / 1000, opening / 1000, .14, .38, .36)
        sample.update(motion_elapsed_s=i * .02,
            grasp_flow={'arm_sequence': {'phase': 'right_lift'}, 'transport_grip': {'phase': phase}},
            gripper_feedback=[{}, dict(position_m=opening / 1000, effort_nm=.38,
                status=64, source_monotonic_ns=1_000_000_000 + i * 20_000_000)])
        return sample

    def report(self, samples):
        return summarize_coordination(samples, {'effort_nm': [1., 1.]}).get('right_box_opening')

    def test_stall_needs_previous_command_and_full_source_window(self):
        samples = [self.sample(i) for i in range(17)]
        self.assertIsNone(self.report(samples[:-1])['first_stall'])
        report = self.report(samples)
        self.assertAlmostEqual(report['first_stall']['detected_s'], .32)
        self.assertAlmostEqual(report['first_stall']['feedback_mm'], 4.7)
        self.assertEqual(report['first_open_command']['drive_nm'], .36)
        self.assertIsNone(report['first_open_feedback_s'])

    def test_opening_above_five_mm_can_still_stall(self):
        samples = [self.sample(i, 5.8, phase='await_contact') for i in range(21)]
        report = self.report(samples + [self.sample(21, 51.)])
        self.assertAlmostEqual(report['first_stall']['feedback_mm'], 5.8)
        self.assertAlmostEqual(report['first_open_feedback_s'], 0.)

    def test_summary_separates_open_monitor_and_empty_close(self):
        rows=[self.sample(i,opening=4.7 if i<2 else 18.,command=24.) for i in range(6)]
        rows[0]['gripper_command'][1]['opening_start_control']=True
        rows[2]['grasp_flow']['right_grasp']={'model_closing_intent':True}
        rows[2]['grasp_flow']['transport_grip'].update(phase='await_contact',contact_monitoring=True)
        rows[3]['grasp_flow']['transport_grip']['phase']='released_hold'
        rows[4]['grasp_flow']['transport_grip']['phase']='empty_closing'
        result=summarize_coordination(rows,{'effort_nm':[1.,1.]})
        opening=result['right_box_opening']
        self.assertEqual(opening['opening_start_cycles'],1)
        self.assertEqual(opening['first_contact_monitor_s'],.04)
        self.assertEqual(opening['peak_feedback_mm'],18.)
        self.assertAlmostEqual(result['release_to_empty_close_s'],.02)

    def test_progress_or_small_gap_not_stalled(self):
        self.assertIsNone(self.report([self.sample(i, 3+i) for i in range(50)])['first_stall'])
        self.assertIsNone(self.report([self.sample(i, command=15.) for i in range(30)])['first_stall'])

    def test_missing_repeated_faulty_or_stale_feedback_breaks_window(self):
        for override in ({'source_monotonic_ns': None}, {'source_monotonic_ns': 1_140_000_000},
                         {'source_monotonic_ns': 2_000_000_000}, {'status': 65}):
            samples = [self.sample(i) for i in range(20)]
            samples[8]['gripper_feedback'][1].update(override)
            self.assertIsNone(self.report(samples)['first_stall'])

    def test_ignores_holds_and_later_phases(self):
        self.assertIsNone(self.report([self.sample(i, phase='holding') for i in range(30)]))
        samples = [self.sample(i) for i in range(30)]
        for sample in samples:
            sample['gripper_command'][1]['feedback_control_frozen'] = True
        self.assertIsNone(self.report(samples))
        for sample in samples:
            sample['gripper_command'][1]['feedback_control_frozen'] = False
            sample['grasp_flow']['arm_sequence']['phase'] = 'right_place'
        self.assertIsNone(self.report(samples))


if __name__ == '__main__':unittest.main()
