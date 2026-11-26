"""双臂维度、左右顺序、原始夹爪和拒绝路径回归测试。"""
import unittest
import numpy as np
from piper_pi05_adapter import PiperInputs, PiperOutputs


class BimanualTest(unittest.TestCase):
    def setUp(self):
        self.images = {name: np.full((480, 640, 3), i, np.uint8)
                       for i, name in enumerate(("top_rgb", "left_wrist_rgb", "right_wrist_rgb"))}
        self.state = np.arange(14, dtype=np.float32) / 10
        self.state[[6, 13]] = [-0.0018, -0.002]
        self.obs = dict(images=self.images, state=self.state, prompt="双臂扣上盒盖")

    def test_order_and_no_clipping(self):
        actions = np.tile(self.state, (16, 1))
        result = PiperInputs("bimanual", gripper_space="raw")(dict(self.obs, actions=actions))
        np.testing.assert_array_equal(result["state"], self.state)
        self.assertTrue(all(result["image_mask"].values()))
        for i, name in enumerate(("base_0_rgb", "left_wrist_0_rgb", "right_wrist_0_rgb")):
            self.assertTrue(np.all(result["image"][name] == i))
        padded = np.full((16, 32), 99, np.float32)
        padded[:, :14] = actions
        np.testing.assert_array_equal(PiperOutputs("bimanual", gripper_space="raw")(
            {"actions": padded})["actions"], actions)

    def test_reject_missing_camera_wrong_dim_and_nonfinite(self):
        transform = PiperInputs("bimanual", gripper_space="raw")
        for state in (np.zeros(7), np.zeros(32), np.full(14, np.nan)):
            with self.assertRaises(ValueError):
                transform(dict(self.obs, state=state))
        for name in self.images:
            with self.assertRaises(ValueError):
                transform(dict(self.obs, images={k:v for k,v in self.images.items() if k != name}))
        with self.assertRaises(ValueError):
            PiperOutputs("bimanual", gripper_space="raw")({"actions": np.zeros((16, 14))})

    def test_both_zero_corrected_grippers_checked(self):
        for index in (6, 13):
            state = np.zeros(14); state[index] = -0.001
            with self.assertRaises(ValueError):
                PiperInputs("bimanual")(dict(self.obs, state=state))

    def test_float_images_match_training_truncation(self):
        images = {k:np.full((3,480,640), 0.5, np.float32) for k in self.images}
        result = PiperInputs("bimanual", gripper_space="raw")(dict(self.obs, images=images))
        self.assertTrue(np.all(result["image"]["base_0_rgb"] == 127))

class EvidenceTest(unittest.TestCase):
    def test_reject_unbound_or_wrong_contract(self):
        import json
        import tempfile
        from pathlib import Path
        from unittest.mock import patch
        from piper_pi05_bimanual import verify_evidence
        from piper_pi05_openpi import OPENPI_COMMIT, digest
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory); checkpoint = root / 'checkpoint'
            asset = checkpoint / 'assets/local/test/norm_stats.json'
            asset.parent.mkdir(parents=True)
            asset.write_text(json.dumps({'norm_stats':{k:{'mean':[0]*14,'std':[1]*14,
                              'q01':[-1]*14,'q99':[1]*14} for k in ['state','actions']}}))
            record = {'arm_mode':'BIMANUAL','openpi_commit':OPENPI_COMMIT,
                      'adapter':'AlohaInputs(adapt_to_pi=False)', 'checkpoint_dir':str(checkpoint),
                      'train_only_normalization':{'sha256':digest(asset)}}
            record_path = root/'record.json'; record_path.write_text(json.dumps(record))
            integrity={'status':'integrity_passed','checkpoint':str(checkpoint),
                       'training_record_sha256':digest(record_path),'checkpoint_sha256':{'params':'hash'},
                       'normalization':str(asset),'normalization_sha256':digest(asset)}
            integrity_path=root/'integrity.json';integrity_path.write_text(json.dumps(integrity))
            evaluation={'status':'offline_validation_completed','checkpoint':str(checkpoint),
                        'integrity_sha256':digest(integrity_path)}
            (root/'evaluation.json').write_text(json.dumps(evaluation))
            with patch('piper_pi05_bimanual.checkpoint_hashes',return_value={'params':'hash'}):
                self.assertEqual(verify_evidence(checkpoint,record_path,root)[1],'local/test')
            with patch('piper_pi05_bimanual.checkpoint_hashes',return_value={'params':'changed'}):
                with self.assertRaisesRegex(ValueError,'摘要'):
                    verify_evidence(checkpoint,record_path,root)
            record['arm_mode']='LEFT';record_path.write_text(json.dumps(record))
            with self.assertRaisesRegex(ValueError,'双臂'):
                verify_evidence(checkpoint,record_path,root)


if __name__ == "__main__":
    unittest.main()
