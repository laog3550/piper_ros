"""检验离线评分单位、掩码和有符号力矩，不连接模型或设备。"""
import unittest
import numpy as np
from pi05_effort_scoring import score,positions,bootstrap_episode_difference

class ScoringTests(unittest.TestCase):
    def test_units_and_signed_effort_errors_are_not_merged(self):
        target=np.zeros((2,16,16));state=np.zeros((2,16));predicted=target.copy();mask=np.ones_like(target)
        predicted[...,[0,1,2,3,4,5,7,8,9,10,11,12]]=1.
        predicted[...,[6,13]]=.001
        target[...,14:]=[-.5,.5];predicted[...,14:]=[-.4,.4]
        result=score(predicted,target,state,mask)
        self.assertAlmostEqual(result['joint_rmse_rad'],1.)
        self.assertAlmostEqual(result['gripper_mae_mm'],1.)
        self.assertAlmostEqual(result['effort']['mae_nm'],.1)
        self.assertEqual(result['effort']['signed_direction']['accuracy'],1.)
    def test_unknown_force_values_do_not_affect_metrics(self):
        target=np.zeros((1,16,16));state=np.zeros((1,16));prediction=target.copy();mask=np.ones_like(target)
        target[...,14]=123456.;mask[...,14]=0
        result=score(prediction,target,state,mask)
        self.assertEqual(result['effort']['valid_entries'],16)
        self.assertEqual(result['effort']['mae_nm'],0.)
        self.assertIsNone(result['effort']['left']['mae_nm'])
    def test_same_physical_values_and_bootstrap_have_zero_error(self):
        x=np.zeros((2,16,16));x[...,6]=-.0018;x[...,13]=-.0011;x[...,14:]=[-.3,-.2]
        result=score(x,x,x[:,0],np.ones_like(x))
        self.assertEqual(result['gripper_mae_mm'],0.)
        self.assertEqual(result['effort']['mae_nm'],0.)
        self.assertEqual(bootstrap_episode_difference([.1,.2],[.1,.2])['percentile_95_interval_nm'],[0.,0.])
    def test_rare_first_action_jump_is_reported_despite_small_average(self):
        target=np.zeros((100,16,16));state=np.zeros((100,16));prediction=target.copy()
        prediction[48,0,12]=1.5
        result=score(prediction,target,state,np.ones_like(target))
        self.assertLess(result['joint_rmse_rad'],.02)
        self.assertEqual(result['first_from_state_joint_p95_rad'],0.)
        self.assertEqual(result['first_from_state_joint_max_rad'],1.5)
        self.assertEqual(result['first_from_state_joint_gt_0_5rad_windows'],1)
        self.assertEqual(result['first_from_state_joint_gt_1rad_windows'],1)
        self.assertEqual(result['joint_abs_error_max_rad'],1.5)

if __name__=='__main__':unittest.main()
