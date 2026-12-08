"""续训必须保留来源指纹、32维参数布局以及明确的新增步数。"""
import importlib.util
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch
from continue_pi05_effort import configured_training,verify_source,conversion_source_verifier,progress_logger,train
from piper_pi05_openpi import digest


class ContinueSourceTests(unittest.TestCase):
    def test_progress_uses_synchronized_host_metrics_and_correct_global_step(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);calls=[]
            logger=progress_logger(lambda *a,**kw:calls.append((a,kw)),root,10000,10000)
            logger({'camera_views':[]},step=0)
            self.assertFalse((root/'progress.json').exists())
            logger({'loss':.25},step=10000)
            result=json.loads((root/'progress.json').read_text())
            self.assertEqual(result['global_step'],10001)
            self.assertEqual(result['new_updates'],1)
            self.assertEqual(result['loss'],.25)
            with self.assertRaises(ValueError):logger({'loss':float('nan')},step=10020)

    def test_cached_source_digest_requires_unchanged_files_since_conversion_audit(self):
        from piper_pi05_openpi import episode_source_digest
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);source=root/'source';(source/'bag').mkdir(parents=True)
            for name in ('episode.json','bag/metadata.yaml','bag/bag.db3'):(source/name).write_bytes(b'original')
            wanted=episode_source_digest(source)
            audit=root/'audit.json';audit.write_text(json.dumps({'sources':[{'episode_id':'id','eligible':True,'source_sha256':wanted}]}))
            dataset=root/'dataset';dataset.mkdir()
            (dataset/'conversion_manifest.json').write_text(json.dumps({'preflight_audit':{'sha256':digest(audit)},
                'episodes':[{'source':str(source),'source_episode_id':'id','source_sha256':wanted}]}))
            verifier=conversion_source_verifier(dataset,audit)
            with patch('continue_pi05_effort.episode_source_digest',wraps=episode_source_digest) as reread:
                self.assertEqual(verifier(source),wanted)
                reread.assert_not_called()
                (source/'bag/bag.db3').write_bytes(b'changed')
                self.assertNotEqual(verifier(source),wanted)
                reread.assert_called_once_with(source)

    def test_source_weights_are_verified_and_unexpected_files_or_changes_refused(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);source=root/'9999';(source/'params').mkdir(parents=True)
            weights=source/'params/weights';weights.write_bytes(b'known LoRA weights')
            profile={'checkpoint':str(source),'model':{'paligemma_variant':'gemma_2b_lora',
                'action_expert_variant':'gemma_300m_lora','action_dim':32,'action_horizon':16},
                'sha256':{'params/weights':digest(weights)}}
            path=root/'profile.json';path.write_text(json.dumps(profile))
            self.assertEqual(verify_source(path)[1],source)
            weights.write_bytes(b'changed')
            with self.assertRaisesRegex(ValueError,'摘要'):verify_source(path)
            weights.write_bytes(b'known LoRA weights');(source/'params/extra').write_bytes(b'unknown')
            with self.assertRaisesRegex(ValueError,'集合'):verify_source(path)


@unittest.skipUnless(importlib.util.find_spec('openpi'),'需要项目OpenPI环境')
class ContinueConfigTests(unittest.TestCase):
    def test_host_progress_logger_is_installed_after_tracking_initialization(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d)
            module=SimpleNamespace(_data_loader=SimpleNamespace(),init_train_state=lambda:None,
                                   wandb=SimpleNamespace(log=lambda *a,**kw:None))
            def tracking_init(*args,**kwargs):module.wandb.log=lambda *a,**kw:None
            module.init_wandb=tracking_init
            def main(cfg):
                module.init_wandb(cfg,enabled=False)
                module.wandb.log({'loss':.3},step=10000)
            module.main=main
            spec=SimpleNamespace(loader=SimpleNamespace(exec_module=lambda m:None))
            with patch('importlib.util.spec_from_file_location',return_value=spec), \
                 patch('importlib.util.module_from_spec',return_value=module):
                train(SimpleNamespace(),root,10000,root,{'new_optimizer_updates':10000})
            self.assertEqual(json.loads((root/'progress.json').read_text())['global_step'],10001)

    def test_additional_updates_use_source_params_and_new_optimizer_schedule(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d)
            cfg=configured_training(root/'9999',root/'run',10000,16,10000)
            self.assertEqual(cfg.num_train_steps,20000)
            self.assertEqual(cfg.batch_size,16)
            self.assertEqual(cfg.model.action_dim,32)
            self.assertEqual(cfg.policy_metadata['state_action_dim'],16)
            self.assertEqual(cfg.policy_metadata['effort_action_source'],'follower_next_state')
            self.assertEqual(cfg.weight_loader.params_path,str(root/'9999/params'))
            self.assertFalse(cfg.resume)
            self.assertEqual(cfg.lr_schedule.decay_steps,10000)
            self.assertEqual(cfg.lr_schedule.warmup_steps,100)
            self.assertIsNone(cfg.keep_period)
            self.assertEqual(cfg.save_interval,2000)

    def test_19999_source_adds_10000_updates_in_separate_experiment(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)
            cfg=configured_training(root/'19999',root/'run',10000,16,20000,
                config_name='pi05_piper_measured_effort_continue_19999',exp_name='banana_20261130')
            self.assertEqual(cfg.num_train_steps,30000)
            self.assertEqual(cfg.batch_size,16)
            self.assertEqual(cfg.weight_loader.params_path,str(root/'19999/params'))
            self.assertIn('continue_19999',str(cfg.checkpoint_dir))
            self.assertIn('banana_20261130',str(cfg.checkpoint_dir))


if __name__=='__main__':unittest.main()
