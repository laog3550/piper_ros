"""验证新训练的参数解冻范围及多相机版本来源隔离。"""
import copy
import json
from pathlib import Path
import tempfile
import unittest
from unittest import mock

from train_pi05_fresh import (freeze_path, initialize_bounded_checkpoints, training_stop_step,
    ContinuationDecaySchedule, restored_lr_schedule)
from train_pi05_fresh import (validate_repair_source, model_architecture,
    validate_continuation_source, verify_continuation_checkpoint)
from piper_pi05_openpi import digest, verified_calibration_versions


class FreshConfigTests(unittest.TestCase):
    def test_new_data_continuation_requires_matching_terminal_state_and_step(self):
        for previous_status,progress_status in (('trained_unvalidated','completed'),
                ('stopped_at_requested_step','stopped_at_requested_step')):
            previous={'status':previous_status,'completed_optimizer_updates':20500}
            progress={'status':progress_status,'global_step':20500}
            validate_continuation_source(previous,progress,20500)
            for bad in ({**progress,'global_step':20499},{**progress,'status':'training'},
                        {**progress,'status':'failed'}):
                with self.assertRaises(ValueError):validate_continuation_source(previous,bad,20500)
            with self.assertRaises(ValueError):validate_continuation_source(previous,progress,20000)
        with self.assertRaises(ValueError):
            validate_continuation_source({'status':'training','completed_optimizer_updates':20500},
                                         {'status':'completed','global_step':20500},20500)

    def test_new_data_continuation_verifies_complete_source_not_only_parameters(self):
        from piper_pi05_openpi import checkpoint_hashes
        with tempfile.TemporaryDirectory() as directory:
            cp=Path(directory)/'20499';(cp/'params').mkdir(parents=True);(cp/'train_state').mkdir()
            (cp/'params/value').write_bytes(b'weights');(cp/'train_state/value').write_bytes(b'Adam')
            previous={'final_checkpoint':str(cp),'checkpoint_sha256':checkpoint_hashes(cp)}
            verify_continuation_checkpoint(previous,cp)
            for change in ('adam','extra','missing','path'):
                with self.subTest(change=change):
                    if change=='adam':(cp/'train_state/value').write_bytes(b'changed')
                    elif change=='extra':(cp/'extra').write_bytes(b'extra')
                    elif change=='missing':(cp/'train_state/value').unlink()
                    else:previous['final_checkpoint']=str(cp.parent/'19999')
                    with self.assertRaises(ValueError):verify_continuation_checkpoint(previous,cp)
                    if change=='extra':(cp/'extra').unlink()
                    (cp/'train_state/value').write_bytes(b'Adam')

    def test_repair_requires_completed_source_and_identical_all_splits(self):
        hashes={k:k+'-value' for k in ('conversion_manifest_sha256','source_audit_sha256',
            'train_dataset_sha256','validation_dataset_sha256','test_dataset_sha256')}
        hashes['split_policy']={'train':[0],'validation':[1],'test':[2]}
        previous={**hashes,'status':'trained_unvalidated','completed_optimizer_updates':20000}
        progress={'status':'completed','global_step':20000}
        validate_repair_source(previous,progress,hashes,20000)
        for key in hashes:
            with self.subTest(changed=key):
                with self.assertRaisesRegex(ValueError,'禁止改变数据'):
                    validate_repair_source(previous,progress,{**hashes,key:'changed'},20000)
        with self.assertRaisesRegex(ValueError,'完整保存'):
            validate_repair_source(previous,{'status':'training','global_step':20000},hashes,20000)
        self.assertEqual(model_architecture({'action_dim':32,'first_action_loss_weight':8.}),
                         model_architecture({'action_dim':32}))

    def test_new_data_continuation_keeps_initial_lr_for_requested_update_budget(self):
        try:
            import dataclasses
            import numpy as np
            from openpi.training.optimizer import CosineDecaySchedule
        except ImportError:self.skipTest('需固定OpenPI环境')
        old=CosineDecaySchedule(warmup_steps=500,peak_lr=2e-5,decay_steps=13999,decay_lr=2e-6)
        initial=float(old.create()(9999))
        for updates in (8000,9000):
            schedule=ContinuationDecaySchedule(9999,initial,updates,2e-6)
            run=restored_lr_schedule(dataclasses.asdict(schedule)).create()
            self.assertAlmostEqual(float(run(9999)),initial,places=11)
            self.assertAlmostEqual(float(run(9999+updates)),2e-6,places=11)
            values=np.asarray([float(run(n)) for n in range(9999,10000+updates,1000)])
            self.assertTrue(np.all(np.diff(values)<=0))

    def test_requested_stop_preserves_schedule_and_uses_exact_update_count(self):
        from types import SimpleNamespace
        args=SimpleNamespace(start_step=10001,steps=15000,stop_at_step=11000)
        self.assertEqual(training_stop_step(args),11000)
        self.assertEqual(training_stop_step(args)-args.start_step,999)
        self.assertEqual(args.steps,15000)
        self.assertEqual(training_stop_step(SimpleNamespace(start_step=11000,steps=20000,stop_at_step=None))-11000,9000)
        for invalid in (10001,16000):
            args.stop_at_step=invalid
            with self.assertRaises(ValueError):training_stop_step(args)

    def test_bounded_checkpoint_roundtrip_includes_optimizer_and_weights(self):
        try:
            import jax.numpy as jnp
            import numpy as np
            import orbax.checkpoint
            import lerobot.datasets.lerobot_dataset as dataset_module
        except ImportError:
            self.skipTest('需在固定OpenPI环境运行检查点往返验证')
        from piper_pi05_openpi import install_lerobot_v3_compat
        install_lerobot_v3_compat(Path(dataset_module.__file__).resolve().parents[2])
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder)/'checkpoints'
            manager,resume=initialize_bounded_checkpoints(root,keep_period=1000,overwrite=False,resume=False,
                                                        verify_stream=True,chunk_bytes=256)
            self.assertFalse(resume)
            values={'params':{'weights':jnp.arange(391,dtype=jnp.float32).reshape(17,23),
                              'bf16':jnp.arange(391,dtype=jnp.bfloat16).reshape(17,23)}}
            rng=np.random.default_rng(42)
            state={'step':jnp.array(3),'opt_state':{'mu':jnp.asarray(rng.normal(size=(17,23)),dtype=jnp.float32),
                                                  'nu':jnp.asarray(rng.uniform(size=(17,23)),dtype=jnp.float32)}}
            def assets(directory):
                (directory/'probe.txt').write_text('保存测试')
            try:
                with mock.patch('orbax.checkpoint._src.serialization.replica_slices.transfer_arrays_to_host',
                                side_effect=AssertionError('禁止整树主机复制')):
                    manager.save(2,{'assets':assets,'params':values,'train_state':state})
                manager.wait_until_finished()
                metadata=json.loads((root/'2/_CHECKPOINT_METADATA').read_text())
                self.assertIsNotNone(metadata['commit_timestamp_nsecs'])
                restored=manager.restore(2,items={'params':values,'train_state':state})
                np.testing.assert_array_equal(restored['params']['params']['weights'],values['params']['weights'])
                np.testing.assert_array_equal(restored['params']['params']['bf16'],values['params']['bf16'])
                np.testing.assert_array_equal(restored['train_state']['opt_state']['mu'],state['opt_state']['mu'])
                np.testing.assert_array_equal(restored['train_state']['opt_state']['nu'],state['opt_state']['nu'])
                self.assertEqual(int(restored['train_state']['step']),3)
                self.assertTrue(all(h.max_host_block_bytes<=256 for h in manager.piper_stream_handlers))
                self.assertTrue(all(h.blocks_written>3 for h in manager.piper_stream_handlers))
                state['step']=jnp.array(4)
                manager.save(3,{'assets':assets,'params':values,'train_state':state})
                again=manager.restore(3,items={'params':values,'train_state':state})
                self.assertEqual(int(again['train_state']['step']),4)
            finally:manager.close()

    def test_nested_unfreezing_preserves_lora_and_vision(self):
        examples={'vision':'PaliGemma/img/Transformer/kernel',
            'lora':'PaliGemma/llm/layers/mlp/gating_einsum_lora_a',
            'action':'PaliGemma/llm/layers/mlp_1/gating_einsum',
            'attention':'PaliGemma/llm/layers/attn/q_einsum/w',
            'linear':'PaliGemma/llm/layers/mlp/linear',
            'gating':'PaliGemma/llm/layers/mlp/gating_einsum',
            'embedding':'PaliGemma/llm/embedder/input_embedding'}
        expected={'standard':{'action','attention','linear','gating','embedding'},
            'action_expert':{'attention','linear','gating','embedding'},
            'vlm_attention':{'linear','gating','embedding'},'vlm_linear':{'gating','embedding'},
            'vlm_embedding':{'gating'},'vlm_gating':{'linear','embedding'},'all_except_embedding':{'embedding'}}
        for mode,frozen in expected.items():
            self.assertEqual({key for key,value in examples.items() if freeze_path(tuple(value.split('/')),mode)},frozen)

    def test_mixed_calibration_requires_real_profile_binding_and_same_installation(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);episodes=[];audited={}
            for index in range(2):
                identifier=f'episode-{index}';version=f'camera-v{index}'
                path=root/f'profile{index}.json'
                profile={'status':'accepted_for_raw_rgb_joint_camera_source','calibration_version':version,
                    'installation_epoch_id':'installation-1','cameras':{role:{'serial':role,'rgb_topic':'/'+role}
                    for role in ('top','left_wrist','right_wrist')}}
                path.write_text(json.dumps(profile))
                episodes.append({'episode_id':identifier,'source_episode_id':identifier,'calibration_version':version})
                audited[identifier]={'camera_source_profile':{'path':str(path),'sha256':digest(path),
                    'scope':'raw_rgb_joint_camera_source_only','installation_epoch_id':'installation-1'}}
            mapping={r['episode_id']:r['calibration_version'] for r in episodes}
            proof={'calibration_version':mapping}
            self.assertEqual(verified_calibration_versions(episodes,audited,proof),mapping)
            with self.assertRaisesRegex(ValueError,'逐源 Episode'):
                verified_calibration_versions(episodes,audited,{'calibration_version':'camera-v0'})
            bad=copy.deepcopy(audited);bad['episode-1']['camera_source_profile']['sha256']='wrong'
            with self.assertRaisesRegex(ValueError,'SHA-256'):
                verified_calibration_versions(episodes,bad,proof)
            profile['cameras']['top']['serial']='another-camera';path.write_text(json.dumps(profile))
            audited['episode-1']['camera_source_profile']['sha256']=digest(path)
            with self.assertRaisesRegex(ValueError,'安装、设备或图像角色'):
                verified_calibration_versions(episodes,audited,proof)


if __name__=='__main__':unittest.main()
