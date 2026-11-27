"""离线验证拒绝动作仍保存预测证据，不加载模型或连接机械臂。"""
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

from pi05_chunk_guard import ActionValidationError,validate_execution_packet
from run_pi05_real_once import ROOT,persist_prediction


class PredictionDiagnosticsTests(unittest.TestCase):
    def test_rejected_prediction_retains_raw_values_and_all_violations(self):
        state=np.zeros(14,np.float32)
        actions=np.tile(state,(16,1))
        actions[0,1]=np.deg2rad(-3)
        actions[15,9]=np.deg2rad(4)
        with tempfile.TemporaryDirectory(dir=ROOT/'.offline',prefix='prediction_diagnostics_') as directory:
            output=Path(directory)
            with self.assertRaises(ActionValidationError):
                persist_prediction(output,{'actions':actions},state,{'checkpoint':'17999'})
            with np.load(output/'actions.npz',allow_pickle=False) as saved:
                np.testing.assert_array_equal(saved['actions'],actions)
                np.testing.assert_array_equal(saved['observed_state'],state)
            report=json.loads((output/'action_rejection.json').read_text())
            self.assertEqual(report['violation_count'],2)
            self.assertEqual(report['violations'][0]['joint'],'joint2')
            self.assertEqual(report['violations'][1]['step_number'],16)
            self.assertFalse(report['motion_request_submitted'])
            self.assertFalse((output/'controller/request.json').exists())

    def test_left_mode_retains_raw_rejection_but_only_executes_right_hold(self):
        state=np.zeros(14,np.float32);state[13]=-.0011
        raw=np.tile(state,(16,1));raw[:,0]=.02;raw[:,9]=np.deg2rad(4);raw[:,13]=.08
        with tempfile.TemporaryDirectory(dir=ROOT/'.offline',prefix='prediction_diagnostics_') as directory:
            output=Path(directory)
            effective,observed,path=persist_prediction(output,{'actions':raw},state,{},'left_hold_right')
            np.testing.assert_array_equal(effective[:,:7],raw[:,:7])
            np.testing.assert_array_equal(effective[:,7:],np.broadcast_to(state[7:],(16,7)))
            with np.load(output/'raw_actions.npz',allow_pickle=False) as saved:
                np.testing.assert_array_equal(saved['actions'],raw)
            with np.load(path,allow_pickle=False) as packet:
                validate_execution_packet(packet['raw_actions'],packet['actions'],packet['observed_state'],str(packet['execution_mode'].item()))
            report=json.loads((output/'action_processing.json').read_text())
            self.assertEqual(report['raw_prediction_violation_count'],16)
            self.assertFalse((output/'action_rejection.json').exists())

    def test_left_limit_remains_fatal_in_right_hold_mode(self):
        state=np.zeros(14,np.float32);raw=np.tile(state,(16,1));raw[2,1]=np.deg2rad(-3)
        with tempfile.TemporaryDirectory(dir=ROOT/'.offline',prefix='prediction_diagnostics_') as directory:
            output=Path(directory)
            with self.assertRaises(ActionValidationError):
                persist_prediction(output,{'actions':raw},state,{},'left_hold_right')
            report=json.loads((output/'action_rejection.json').read_text())
            self.assertEqual(report['violations'][0]['arm'],'left')
            self.assertFalse(report['motion_request_submitted'])


if __name__=='__main__':unittest.main()
