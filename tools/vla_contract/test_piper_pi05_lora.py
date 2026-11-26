"""使用真实 OpenPI/NNX 核验 LoRA 参数可训练性；须在项目 OpenPI Python 3.11 环境运行。"""

import importlib.util
import json
from pathlib import Path
import tempfile
import unittest
from unittest import mock

from piper_pi05_lora import load_preset
from piper_pi05_openpi import (build_config, CONFIG_NAME, checkpoint_hashes, digest,
                              load_validated_policy, run_openpi_script)


@unittest.skipUnless(importlib.util.find_spec('openpi'), '需要已安装 OpenPI 的 Python 3.11 环境')
class PiperLoraTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)

    def config(self, mode='lora', arm='LEFT'):
        return build_config('local/piper_train', self.root / 'base', self.root / 'run',
                            2000, 16, arm, finetune_mode=mode)

    def test_same_pi05_variants_and_official_ranks(self):
        from openpi.models.gemma import get_config
        config = self.config()
        self.assertTrue(config.model.pi05)
        self.assertEqual(config.model.action_dim, 32)
        self.assertEqual(config.model.action_horizon, 16)
        self.assertEqual(config.model.dtype, 'bfloat16')
        self.assertEqual(config.model.paligemma_variant, 'gemma_2b_lora')
        self.assertEqual(config.model.action_expert_variant, 'gemma_300m_lora')
        for variant, rank in [(config.model.paligemma_variant, 16),
                              (config.model.action_expert_variant, 32)]:
            for lora in get_config(variant).lora_configs.values():
                self.assertEqual(lora.rank, rank)
                self.assertEqual(lora.alpha, float(rank))
        self.assertEqual(repr(config.freeze_filter), repr(config.model.get_freeze_filter()))

    def test_base_weights_frozen_and_both_lora_branches_trainable(self):
        import flax.nnx as nnx
        import jax.numpy as jnp
        config = self.config()
        value = nnx.Param(jnp.zeros((1,)))
        cases = [
            (('PaliGemma', 'llm', 'embedder', 'input_embedding'), True),
            (('PaliGemma', 'llm', 'layers', 'attn', 'q_einsum', 'w'), True),
            (('PaliGemma', 'llm', 'layers', 'attn', 'q_einsum_1', 'w'), True),
            (('PaliGemma', 'llm', 'layers', 'attn', 'q_einsum', 'lora_a'), False),
            (('PaliGemma', 'llm', 'layers', 'attn', 'q_einsum_1', 'lora_b'), False),
            (('PaliGemma', 'img', 'Transformer', 'kernel'), False),
            (('action_in_proj', 'kernel'), False),
            (('action_out_proj', 'bias'), False),
            (('time_mlp_in', 'kernel'), False),
        ]
        for path, frozen in cases:
            with self.subTest(path=path):
                self.assertEqual(config.freeze_filter(path, value), frozen)
                self.assertEqual(config.trainable_filter(path, value), not frozen)

    def test_lora_memory_and_optimizer_settings(self):
        config = self.config()
        self.assertIsNone(config.ema_decay)
        self.assertEqual(config.fsdp_devices, 1)
        self.assertEqual(config.batch_size, 16)
        self.assertEqual(config.num_workers, 0)
        self.assertEqual(config.lr_schedule.warmup_steps, 100)
        self.assertEqual(config.lr_schedule.peak_lr, 5e-5)
        self.assertEqual(config.lr_schedule.decay_steps, 2000)
        self.assertEqual(config.save_interval, 200)

    def test_full_mode_remains_compatible(self):
        import flax.nnx as nnx
        import jax.numpy as jnp
        config = self.config('full')
        self.assertEqual(config.name, CONFIG_NAME)
        self.assertEqual(config.model.paligemma_variant, 'gemma_2b')
        self.assertIsNotNone(config.ema_decay)
        self.assertFalse(config.freeze_filter(('PaliGemma', 'llm', 'kernel'), nnx.Param(jnp.zeros(1))))

    def test_preset_registration_and_right_arm(self):
        from openpi.training import config as registry
        config = self.config(arm='RIGHT')
        self.assertIs(registry.get_config(config.name), config)
        data = config.data.create(config.assets_dirs, config.model)
        inputs = data.repack_transforms.inputs[0]
        self.assertEqual(inputs.structure['images']['wrist_rgb'], 'observation.images.right_wrist_rgb')

    def test_mismatched_variants_rejected(self):
        preset = load_preset()
        preset['model']['action_expert_variant'] = 'gemma_300m'
        path = self.root / 'bad.json'
        path.write_text(json.dumps(preset))
        with mock.patch('piper_pi05_lora.PRESET_PATH', path), self.assertRaises(ValueError):
            self.config()

    def test_statistics_uses_selected_config_name(self):
        import types
        module = types.SimpleNamespace(main=mock.Mock())
        spec = types.SimpleNamespace(loader=types.SimpleNamespace(exec_module=mock.Mock()))
        config = self.config()
        with mock.patch('importlib.util.spec_from_file_location', return_value=spec), \
                mock.patch('importlib.util.module_from_spec', return_value=module):
            run_openpi_script(self.root, 'compute_norm_stats.py', config)
        module.main.assert_called_once_with(config.name)

    def test_policy_loading_restores_recorded_lora_mode(self):
        checkpoint = self.root / 'checkpoint'
        checkpoint.mkdir()
        (checkpoint / 'weights').write_bytes(b'synthetic checkpoint')
        record_path, evaluation_path = self.root / 'record.json', self.root / 'evaluation.json'
        record_path.write_text(json.dumps({'status': 'trained_unvalidated',
            'checkpoint_sha256': checkpoint_hashes(checkpoint), 'base_checkpoint': str(self.root / 'base'),
            'steps': 2000, 'batch_size': 4, 'arm_mode': 'LEFT', 'finetune_mode': 'lora'}))
        evaluation_path.write_text(json.dumps({'status': 'piper_offline_validated',
                                               'training_record_sha256': digest(record_path)}))
        with mock.patch('piper_pi05_openpi.verify_checkpoint_normalization'), \
                mock.patch('piper_pi05_openpi.check_openpi'), \
                mock.patch('piper_pi05_openpi.verify_base_checkpoint'), \
                mock.patch('piper_pi05_openpi.build_config') as builder, \
                mock.patch('openpi.policies.policy_config.create_trained_policy') as loader:
            result = load_validated_policy(self.root, checkpoint, record_path, evaluation_path)
        self.assertEqual(builder.call_args.kwargs['finetune_mode'], 'lora')
        self.assertIs(result, loader.return_value)


if __name__ == '__main__':
    unittest.main()
