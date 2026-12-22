"""大跳变不能被平均误差改善掩盖，统计阈值只来自训练来源。"""
import copy
import unittest
import numpy as np
from pi05_repair_gate import train_continuity_limits, continuity_diagnostics, validation_gate


class RepairGateTests(unittest.TestCase):
    def test_training_envelope_and_each_arm_joint_are_respected(self):
        state=np.zeros((3,16));action=state.copy();action[:,12]=.2
        limits=train_continuity_limits(state,action)
        prediction=np.zeros((2,16,16));prediction[1,0,12]=1.5
        result=continuity_diagnostics(prediction,np.zeros((2,16)),limits)
        self.assertEqual(result['train_envelope_exceeding_windows'],1)
        self.assertEqual(result['exceeding_window_offsets'],[1])
        self.assertEqual(result['windows_jump_gt_0_5rad'],1)
        self.assertAlmostEqual(limits[-1],.250001)

    def test_improved_mean_does_not_allow_one_discontinuous_window(self):
        baseline={k:1. for k in ('joint_rmse_rad','gripper_mae_mm','first_action_joint_rmse_rad','first_action_gripper_mae_mm')}
        baseline['effort']={'mae_nm':1.}
        better={k:.5 for k in baseline if k!='effort'};better['effort']={'mae_nm':.5}
        continuity={'train_envelope_exceeding_windows':1,'windows_jump_gt_0_5rad':1}
        self.assertFalse(validation_gate(better,baseline,continuity)['passed'])
        continuity={k:0 for k in continuity}
        self.assertTrue(validation_gate(better,baseline,continuity)['passed'])
        worse=copy.deepcopy(better);worse['gripper_mae_mm']=1.06
        self.assertFalse(validation_gate(worse,baseline,continuity)['passed'])


if __name__=='__main__':unittest.main()
