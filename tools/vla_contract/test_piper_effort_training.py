"""位置/力矩适配、训练门禁与统计绑定的合成回归；不训练或控制真机。"""
import importlib.util
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from piper_pi05_adapter import PiperInputs, PiperOutputs
from piper_control_schema import control_spec
from piper_pi05_openpi import (check_dataset, build_config, digest, episode_source_digest,
                              normalization_stats, write_normalization_provenance, bind_checkpoint_normalization, CHECKPOINT_NORMALIZATION,
                              install_lerobot_v3_compat, verify_openpi_v3_reader)
from test_piper_normalization_gate import audited_dataset, write_json


class EffortAdapterTests(unittest.TestCase):
    def test_unknown_placeholder_is_masked_and_internal_padding_never_supervised(self):
        actions = np.zeros((16, 16), np.float32)
        actions[:, 14:] = [.8, 123456]
        mask = np.ones_like(actions)
        mask[:, 15] = 0
        sample = {'state': np.zeros(16), 'actions': actions, 'action_mask': mask, 'prompt': '轻拿',
                  'images': {n: np.zeros((480,640,3), np.uint8)
                             for n in ('top_rgb','left_wrist_rgb','right_wrist_rgb')}}
        result = PiperInputs('bimanual', control_mode='position_effort')(sample)
        np.testing.assert_array_equal(result['actions'][:, 15], 0.)
        np.testing.assert_array_equal(result['action_mask'][:, 15:], False)
        with self.assertRaisesRegex(ValueError, 'action_mask'):
            PiperInputs('bimanual', control_mode='position_effort')({k:v for k,v in sample.items() if k!='action_mask'})
    def test_sixteen_dimensions_preserve_positions_and_signed_feedback(self):
        state = np.zeros(16, np.float32)
        state[14:] = [-.2, -.3]
        actions = np.tile(state, (16, 1))
        actions[:, 14:] = [-1.2, -.8]
        adapted = PiperInputs('bimanual', control_mode='position_effort')({
            'state': state, 'actions': actions, 'action_mask': np.ones_like(actions), 'prompt': '轻拿香蕉',
            'images': {name: np.zeros((480, 640, 3), np.uint8)
                       for name in ('top_rgb', 'left_wrist_rgb', 'right_wrist_rgb')}})
        np.testing.assert_array_equal(adapted['state'], state)
        np.testing.assert_array_equal(adapted['actions'], actions)
        padded = np.pad(actions, ((0, 0), (0, 16)))
        np.testing.assert_array_equal(PiperOutputs('bimanual', control_mode='position_effort')(
            {'actions': padded})['actions'], actions)
        with self.assertRaises(ValueError):
            PiperInputs('bimanual')({'state': state, 'prompt': '抓取',
                'images': {n: np.zeros((480, 640, 3), np.uint8)
                           for n in ('top_rgb', 'left_wrist_rgb', 'right_wrist_rgb')}})

    def test_single_arm_eighth_dimension_and_invalid_command_torque(self):
        actions = np.zeros((16, 32), np.float32)
        actions[:, 7] = .9
        output = PiperOutputs('right', control_mode='position_effort',effort_action_source='command')({'actions': actions})['actions']
        self.assertEqual(output.shape, (16, 8))
        np.testing.assert_allclose(output[:, 7], .9)
        for value in (-.1, 5.001, np.nan):
            actions[:, 7] = value
            with self.assertRaises(ValueError):
                PiperOutputs('right', control_mode='position_effort',effort_action_source='command')({'actions': actions})


class EffortTrainingGateTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)
        audited_dataset(self.root)
        self.manifest_path = self.root / 'conversion_manifest.json'
        self.audit_path = self.root / 'audit.json'
        self.proof_path = self.root / 'evidence.json'

    def prepare(self, *, complete=False):
        manifest = json.loads(self.manifest_path.read_text())
        proof = json.loads(self.proof_path.read_text())
        audit = json.loads(self.audit_path.read_text())
        mode = 'BIMANUAL' if complete else 'LEFT'
        spec = control_spec('position_effort', ('left', 'right') if complete else ('left',))
        manifest.update(spec, arm_mode=mode)
        if complete:
            manifest['purpose'] = 'complete_task'
        manifest['joint_names'] = spec['feature_names'][:14 if complete else 7]
        proof.update(spec, arm_mode=mode)
        for row, audited in zip(manifest['episodes'], audit['sources']):
            source = Path(row['source'])
            meta = json.loads((source / 'episode.json').read_text())
            meta['task_metadata'].update(spec, arm_mode=mode)
            if complete:
                meta.update(mode='task', skill=None)
                meta['task_metadata']['language_instruction'] = '将香蕉放入盒中并扣好盒盖'
                row.update(skill_id=None, task_text='将香蕉放入盒中并扣好盒盖')
                proof['episode_skills'][row['episode_id']] = 'complete_task'
            write_json(source / 'episode.json', meta)
            row['source_sha256'] = episode_source_digest(source)
            audited.update(spec, skill_id=row['skill_id'], task_text=row['task_text'])
        for split in ('train', 'test'):
            write_json(self.root / split / 'meta/info.json', {'codebase_version': 'v3.0',
                'features': {key: {'dtype': 'float32', 'shape': [spec['state_action_dim']],
                                  'names': spec['feature_names']} for key in ('action', 'observation.state', 'action_mask')}})
        write_json(self.manifest_path, manifest)
        write_json(self.audit_path, audit)
        proof.update(conversion_manifest_sha256=digest(self.manifest_path), source_audit_sha256=digest(self.audit_path))
        write_json(self.proof_path, proof)
        return spec

    def check(self):
        return check_dataset(self.root, self.proof_path, self.audit_path, require_normalization=False)

    def test_single_arm_and_complete_bimanual_gates_accept_explicit_effort(self):
        for complete, dim in ((False, 8), (True, 16)):
            self.prepare(complete=complete)
            evidence = self.check()
            self.assertEqual(evidence['state_action_dim'], dim)
            self.assertEqual(evidence['gripper_effort']['action_source'], 'follower_next_state_0x2A8')

    def test_actual_feature_mismatch_is_rejected(self):
        self.prepare()
        path = self.root / 'train/meta/info.json'
        data = json.loads(path.read_text())
        data['features']['action']['shape'] = [7]
        write_json(path, data)
        with self.assertRaisesRegex(ValueError, '实际 LeRobot'):
            self.check()

    def test_wrong_effort_source_in_independent_proof_is_rejected(self):
        self.prepare()
        proof = json.loads(self.proof_path.read_text())
        proof['gripper_effort']['action_source'] = 'slave_feedback_0x2A8'
        write_json(self.proof_path, proof)
        with self.assertRaisesRegex(ValueError, '力矩数据'):
            self.check()

    def test_checkpoint_serializer_mask_evidence_is_restored_only_after_numeric_equality(self):
        self.prepare()
        evidence=self.check()
        asset=self.root/'approved.json'
        document={'norm_stats':{key:{field:[value]*8 for field,value in
            (('mean',0.),('std',1.),('q01',-1.),('q99',1.))} for key in ('state','actions')},
            'masking':{'schema_version':'piper_action_mask/1','state_valid_counts':[100]*8,'action_valid_counts':[90]*8}}
        write_json(asset,document)
        evidence['normalization']={'path':str(asset),'sha256':digest(asset)}
        checkpoint=self.root/'checkpoint';saved=checkpoint/CHECKPOINT_NORMALIZATION
        saved.parent.mkdir(parents=True)
        write_json(saved,{'norm_stats':document['norm_stats']})
        bind_checkpoint_normalization(checkpoint,evidence)
        self.assertEqual(json.loads(saved.read_text())['masking'],document['masking'])
        changed=json.loads(saved.read_text());changed.pop('masking')
        changed['norm_stats']['actions']['mean'][0]=5.
        write_json(saved,changed)
        with self.assertRaisesRegex(ValueError,'统计'):
            bind_checkpoint_normalization(checkpoint,evidence)
        self.assertNotIn('masking',json.loads(saved.read_text()))

    def test_old_statistics_cannot_be_reused_and_new_provenance_binds_schema(self):
        spec = self.prepare()
        evidence = self.check()
        asset = self.root / 'stats.json'
        record = self.root / 'provenance.json'
        stats = {'norm_stats': {key: {field: [value] * 7 for field, value in
                  (('mean', 0.), ('std', 1.), ('q01', -1.), ('q99', 1.))} for key in ('state', 'actions')}}
        write_json(asset, stats)
        with self.assertRaisesRegex(ValueError, '8 维'):
            write_normalization_provenance(asset, evidence, 'effort-stats-v1', record)
        for row in stats['norm_stats'].values():
            for values in row.values():
                values.append(values[0])
        stats['masking'] = {'schema_version': 'piper_action_mask/1', 'state_valid_counts': [100]*8,
                            'action_valid_counts': [100]*8}
        write_json(asset, stats)
        write_normalization_provenance(asset, evidence, 'effort-stats-v1', record)
        saved = json.loads(record.read_text())
        for key, value in spec.items():
            self.assertEqual(saved[key], value)
        normalization_stats(asset, dim=8)


@unittest.skipUnless(importlib.util.find_spec('openpi'), '需要项目 OpenPI 环境')
class EffortOpenPiTests(unittest.TestCase):
    def test_masked_loss_and_gradients_ignore_unknown_targets_and_padding(self):
        from types import SimpleNamespace
        import jax
        import jax.numpy as jnp
        from piper_masked_training import MaskedPi0, MaskedObservation
        mask = jnp.zeros((1,16,32), bool).at[:,:,:15].set(True)
        observation = MaskedObservation(images={}, image_masks={}, state=jnp.zeros((1,32)), action_mask=mask)
        fake = SimpleNamespace(action_horizon=16,
            embed_prefix=lambda obs: (jnp.zeros((1,1,32)), jnp.ones((1,1),bool), jnp.zeros(1,bool)),
            embed_suffix=lambda obs,x,t: (x,jnp.ones((1,16),bool),jnp.zeros(16,bool),None),
            PaliGemma=SimpleNamespace(llm=lambda tokens,**kw: ((tokens[0],tokens[1]),None)))
        actions = jnp.ones((1,16,32))
        def loss(weights, labels):
            fake.action_out_proj = lambda values: values @ weights
            return MaskedPi0.compute_loss(fake,jax.random.key(4),observation,labels).mean()
        weights = jnp.eye(32)*.2
        with patch('piper_masked_training.model_api.preprocess_observation',side_effect=lambda rng,obs,**kw:obs):
            first,grad = jax.value_and_grad(loss)(weights,actions)
            changed = actions.at[:,:,15:].set(100000.)
            second,changed_grad = jax.value_and_grad(loss)(weights,changed)
        np.testing.assert_allclose(first,second)
        np.testing.assert_allclose(grad,changed_grad)
        np.testing.assert_array_equal(grad[:,15:],0.)
        self.assertGreater(float(jnp.abs(grad[:,14]).sum()),0.)

    def test_normalization_excludes_unknown_in_each_dimension(self):
        from piper_masked_training import MaskedStatistics
        stats = MaskedStatistics(2)
        stats.update(np.array([[1.,10000.],[3.,2.],[5.,4.]]),np.array([[1,0],[1,1],[1,1]]))
        result = stats.result()
        np.testing.assert_allclose(result.mean,[3.,3.])
        np.testing.assert_allclose(result.std,[np.sqrt(8/3),1.])
        np.testing.assert_array_equal(stats.counts,[3,2])
    def test_real_v3_batch_reaches_openpi_with_torque_channels(self):
        from importlib.metadata import version
        if version('lerobot') != '0.4.4':
            self.skipTest('需要在启动前选择 LeRobot v3 兼容环境')
        import lerobot.datasets.lerobot_dataset as dataset_module
        site = Path(dataset_module.__file__).resolve().parents[2]
        install_lerobot_v3_compat(site)
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            spec = control_spec('position_effort')
            features = {key: {'dtype': 'float32', 'shape': (16,), 'names': spec['feature_names']}
                        for key in ('observation.state', 'action', 'action_mask')}
            for camera in ('top_rgb', 'left_wrist_rgb', 'right_wrist_rgb'):
                features['observation.images.' + camera] = {'dtype': 'image', 'shape': (480, 640, 3),
                                                           'names': ['height', 'width', 'channel']}
            dataset = dataset_module.LeRobotDataset.create('local/effort_reader_train', fps=10,
                features=features, root=root / 'train', robot_type='piper', use_videos=False)
            for _ in range(16):
                state = np.zeros(16, np.float32)
                state[14:] = [-.2, -.3]
                action = np.zeros(16, np.float32)
                action[14:] = [1.2, .8]
                mask = np.ones(16, np.float32)
                if _ < 5:
                    mask[15] = 0
                    action[15] = 0
                dataset.add_frame({'observation.state': state, 'action': action, 'action_mask': mask, 'task': '轻拿香蕉',
                    **{'observation.images.' + n: np.zeros((480, 640, 3), np.uint8)
                       for n in ('top_rgb', 'left_wrist_rgb', 'right_wrist_rgb')}})
            dataset.save_episode()
            dataset.finalize()
            result = verify_openpi_v3_reader(root, root, 'BIMANUAL', control_mode='position_effort')
            self.assertEqual(result['action_shape'], [1, 16, 32])
            self.assertEqual(result['state_action_dim'], 16)
            np.testing.assert_allclose(result['gripper_effort_action_range_nm'], [.8, 1.2])
            self.assertEqual(result['action_mask_shape'],[1,16,32])
            # 使用同一个真实 LeRobot 数据集计算 train 统计，确认前五帧未知值没有拉低力矩均值。
            import os
            from piper_masked_training import compute_masked_norm_stats
            home = root/'lerobot'
            (home/'local').mkdir(parents=True)
            (home/'local/piper_train').symlink_to(root/'train',target_is_directory=True)
            config = build_config('local/piper_train',root,root,20,1,'BIMANUAL',control_mode='position_effort')
            with patch.dict(os.environ,{'HF_LEROBOT_HOME':str(home)}), patch.object(dataset_module,'HF_LEROBOT_HOME',home):
                compute_masked_norm_stats(config)
            stats = json.loads((config.assets_dirs/'local/piper_train/norm_stats.json').read_text())
            np.testing.assert_allclose(stats['norm_stats']['actions']['mean'][14:],[1.2,.8])
            counts = stats['masking']['action_valid_counts']
            self.assertLess(counts[15],counts[14])

    def test_full_and_lora_training_transforms_keep_torque_before_padding(self):
        from openpi import transforms
        for mode in ('full', 'lora'):
            with tempfile.TemporaryDirectory() as directory:
                root = Path(directory)
                config = build_config('local/effort', root, root, 20, 1, 'BIMANUAL',
                                      finetune_mode=mode, control_mode='position_effort')
                self.assertEqual(config.model.action_dim, 32)
                self.assertEqual(config.policy_metadata['state_action_dim'], 16)
                observation_spec,action_spec=config.model.inputs_spec()
                self.assertEqual(observation_spec.action_mask.shape,action_spec.shape)
                self.assertEqual(action_spec.shape,(1,16,32))
                data = config.data.create(config.assets_dirs, config.model)
                actions = np.zeros((16, 16), np.float32)
                actions[:, 14:] = [-1.2, -.8]
                sample = {'state': np.zeros(16, np.float32), 'actions': actions, 'action_mask': np.ones_like(actions), 'prompt': '抓取香蕉',
                          'images': {n: np.zeros((480, 640, 3), np.uint8)
                                     for n in ('top_rgb', 'left_wrist_rgb', 'right_wrist_rgb')}}
                adapted = data.data_transforms.inputs[0](sample)
                padded = transforms.PadStatesAndActions(32)(adapted)
                np.testing.assert_array_equal(padded['actions'][:, 14:16], actions[:, 14:16])
                self.assertEqual(padded['actions'].shape, (16, 32))
                np.testing.assert_array_equal(padded['actions'][:, 16:], 0.)


if __name__ == '__main__':
    unittest.main()
