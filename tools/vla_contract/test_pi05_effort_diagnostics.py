"""验证力矩方向、首步分组和未知标签排除。"""
import unittest
import numpy as np
from pi05_effort_diagnostics import effort_diagnostics


class DiagnosticTests(unittest.TestCase):
    def test_signed_force_and_holding_are_not_absolute_value_matches(self):
        target = np.zeros((1, 16, 16)); target[..., 14:] = -.4
        prediction = target.copy(); prediction[..., 14] = .4
        state = target[:, 0].copy()
        result = effort_diagnostics(prediction, target, state, np.ones_like(target))
        left = result['left']['holding_position_with_closing_force_proxy']
        self.assertAlmostEqual(left['mae_nm'], .8)
        self.assertEqual(left['signed_accuracy_at_005'], 0.)
        self.assertEqual(result['right']['all']['mae_nm'], 0.)
        self.assertEqual(result['left']['first_action']['entries'], 1)

    def test_closing_proxy_uses_previous_target_and_ignores_unknown_force(self):
        target = np.zeros((1, 16, 16)); target[..., 6] = np.arange(16)[None, :] * -.001
        target[..., 14] = -.3
        state = np.zeros((1, 16)); state[:, 6] = .001
        mask = np.ones_like(target); mask[:, 3, 14] = 0
        prediction = target.copy(); prediction[:, 3, 14] = 99
        result = effort_diagnostics(prediction, target, state, mask)
        self.assertEqual(result['left']['closing_position_proxy']['entries'], 15)
        self.assertEqual(result['left']['all']['mae_nm'], 0.)
        self.assertEqual(result['left']['holding_position_with_closing_force_proxy']['entries'], 0)


if __name__ == '__main__':
    unittest.main()
