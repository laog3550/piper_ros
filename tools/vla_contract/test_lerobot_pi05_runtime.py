"""离线核对新位置权重与既有raw/CAN坐标、相机顺序及固定指纹的边界。"""
import copy
import hashlib
import importlib.util
import json
import shlex
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from load_checkpoint17999_policy import load_policy,reset_policy_rng,runtime_control_spec
from load_lerobot_pi05_policy import (CAMERAS,FEATURES,REQUIRED_FILES,observation_batch,
                                     runtime_actions,training_state,verify_artifacts)
from pi05_chunk_guard import GRIPPERS,RAW_CLOSED,model_state_from_can_feedback,gripper_command_counts
from pi05_gripper_control import GripperControl,MeasuredEffortControl


class CoordinatesTests(unittest.TestCase):
    def test_once_capture_uses_profile_camera_source(self):
        from run_pi05_real_once import capture_command
        camera='/home/mips/piper_ros/config/camera_source_profile.pi05_runtime_20261208_v1.json'
        tokens=shlex.split(capture_command({'camera_source_profile':camera,'control_mode':'position'},Path('/tmp/output with spaces')))
        self.assertEqual(tokens[tokens.index('--camera-source-profile')+1],camera)
        self.assertEqual(tokens[tokens.index('--control-mode')+1],'position')
        self.assertEqual(tokens[tokens.index('--output-dir')+1],'/tmp/output with spaces')

    def test_can_opening_is_training_width_and_roundtrips_once(self):
        for opening in (0.,.001,.05,.071):
            can=np.arange(14,dtype=float)/100;can[GRIPPERS]=opening
            raw=model_state_from_can_feedback(can)
            model=training_state(raw)
            np.testing.assert_allclose(model[GRIPPERS],opening,atol=1e-8)
            np.testing.assert_allclose(model[np.setdiff1d(np.arange(14),GRIPPERS)],can[np.setdiff1d(np.arange(14),GRIPPERS)],atol=1e-7)
            actions=runtime_actions(np.tile(model,(16,1)))
            for side,column in enumerate(GRIPPERS):
                self.assertEqual(gripper_command_counts(actions[0,column],side),round(opening*1e6))
            np.testing.assert_allclose(actions[0],raw,atol=1e-7)

    def test_negative_width_is_preserved_without_abs_or_clip(self):
        raw=np.zeros(14);raw[GRIPPERS]=RAW_CLOSED-.0005
        before=raw.copy();width=training_state(raw)
        np.testing.assert_allclose(width[GRIPPERS],-.0005,atol=1e-9)
        np.testing.assert_array_equal(raw,before)
        actions=np.tile(width,(16,1));before=actions.copy()
        np.testing.assert_allclose(runtime_actions(actions)[0,GRIPPERS],RAW_CLOSED-.0005,atol=1e-9)
        np.testing.assert_array_equal(actions,before)

    def test_effort_dimensions_and_nonfinite_are_rejected(self):
        for state in (np.zeros(16),np.zeros(13),np.full(14,np.nan)):
            with self.assertRaises(ValueError):training_state(state)
        for actions in (np.zeros((16,16)),np.zeros((16,32)),np.zeros((15,14)),np.full((16,14),np.inf)):
            with self.assertRaises(ValueError):runtime_actions(actions)

    def test_camera_roles_rgb_channels_and_scale(self):
        images={role:np.zeros((480,640,3),np.uint8) for role in CAMERAS}
        for index,role in enumerate(CAMERAS):images[role][:,:,index]=255
        batch=observation_batch({'state':np.r_[np.zeros(6),RAW_CLOSED[0],np.zeros(6),RAW_CLOSED[1]],
                                 'images':images,'prompt':'抓香蕉'})
        np.testing.assert_allclose(batch['observation.state'],0,atol=1e-9)
        for index,key in enumerate(CAMERAS.values()):
            self.assertEqual(batch[key].shape,(3,480,640));self.assertEqual(batch[key].dtype,np.float32)
            self.assertTrue(np.all(batch[key][index]==1))
            self.assertTrue(np.all(np.delete(batch[key],index,axis=0)==0))
        self.assertEqual(batch['task'],['抓香蕉'])

    def test_bad_images_and_missing_camera_are_rejected(self):
        observation={'state':np.zeros(14),'images':{role:np.zeros((480,640,3),np.uint8) for role in CAMERAS},'prompt':'抓香蕉'}
        for image in (np.zeros((3,480,640),np.uint8),np.full((480,640,3),2.),np.full((480,640,3),np.nan)):
            bad=copy.copy(observation);bad['images']=dict(observation['images'],top_rgb=image)
            with self.assertRaises(ValueError):observation_batch(bad)
        bad=copy.deepcopy(observation);del bad['images']['right_wrist_rgb']
        with self.assertRaises(ValueError):observation_batch(bad)

    def test_position_control_accepts_fixed_cap_and_rejects_old_effort_mode(self):
        profile={'control_mode':'position'}
        self.assertEqual(runtime_control_spec(profile,GripperControl())['state_action_dim'],14)
        with self.assertRaises(ValueError):runtime_control_spec(profile,MeasuredEffortControl([1.,1.],[-1,-1]))

    @unittest.skipUnless(importlib.util.find_spec('lerobot'),'在固定LeRobot推理环境中运行此算子一致性检查')
    def test_graph_suffix_matches_pinned_upstream_operators(self):
        from types import SimpleNamespace
        import torch
        from lerobot.policies.pi05.modeling_pi05 import PI05Pytorch
        from load_lerobot_pi05_policy import graph_embed_suffix
        torch.manual_seed(123)
        model=SimpleNamespace(action_in_proj=torch.nn.Linear(32,8),time_mlp_in=torch.nn.Linear(8,8),
            time_mlp_out=torch.nn.Linear(8,8),config=SimpleNamespace(min_period=.004,max_period=4.,chunk_size=16),
            _apply_checkpoint=lambda fn,value:fn(value))
        actions=torch.randn(2,16,32);times=torch.tensor([.1,.9])
        original=PI05Pytorch.embed_suffix(model,actions,times)
        adapted=graph_embed_suffix(model,actions,times)
        for actual,expected in zip(adapted,original):torch.testing.assert_close(actual,expected,rtol=0,atol=0)

    @unittest.skipUnless(importlib.util.find_spec('lerobot'),'在固定GPU推理环境中运行此跨线程检查')
    def test_captured_denoiser_updates_kv_and_replays_from_worker(self):
        from concurrent.futures import ThreadPoolExecutor
        from types import SimpleNamespace
        import torch
        from load_lerobot_pi05_policy import CapturedDenoiser
        if not torch.cuda.is_available():self.skipTest('需要CUDA')
        def step(mask,cache,actions,times):
            return actions+times[:,None,None]+cache.key_cache[0].sum()+cache.value_cache[0].sum()+mask.sum()
        mask=torch.ones((1,8),dtype=torch.bool,device='cuda')
        actions=torch.zeros((1,16,32),device='cuda');times=torch.ones(1,device='cuda')
        def cache(value):
            return SimpleNamespace(_seen_tokens=8,key_cache=[torch.full((1,1,8,2),value,device='cuda')],
                                   value_cache=[torch.ones((1,1,8,2),device='cuda')])
        captured=CapturedDenoiser(step)
        with torch.inference_mode():first=captured(mask,cache(1.),actions,times).cpu().clone()
        new_cache=cache(2.)
        def run():
            with torch.inference_mode():return captured(mask,new_cache,actions+1,times+1).cpu().clone()
        with ThreadPoolExecutor(max_workers=1) as pool:actual=pool.submit(run).result(timeout=10)
        torch.testing.assert_close(actual,step(mask,new_cache,actions+1,times+1).cpu(),rtol=0,atol=0)
        self.assertTrue(captured.reference_checked)
        self.assertTrue(torch.all(first==41))


class ArtifactsTests(unittest.TestCase):
    def fixture(self,root):
        checkpoint=root/'checkpoint';checkpoint.mkdir()
        for name in REQUIRED_FILES:
            path=checkpoint/name;path.parent.mkdir(parents=True,exist_ok=True);path.write_bytes(b'fixture')
        config={'type':'pi05','chunk_size':16,'n_action_steps':16,'max_action_dim':32,'max_state_dim':32,
                'input_features':{**{key:{'shape':[3,480,640]} for key in CAMERAS.values()},'observation.state':{'shape':[14]}},
                'output_features':{'action':{'shape':[14]}},'normalization_mapping':{'VISUAL':'IDENTITY','STATE':'QUANTILES','ACTION':'QUANTILES'}}
        split={'feature_names':FEATURES,'camera_order':list(CAMERAS.values()),'gripper_space':'raw_minus_closed_reference_m',
               'physical_units':['rad']*6+['m']+['rad']*6+['m'],'fps':10}
        (checkpoint/'config.json').write_text(json.dumps(config));(checkpoint/'split.json').write_text(json.dumps(split))
        training={'update':8000,'stats_sha256':hashlib.sha256((checkpoint/'train_stats.json').read_bytes()).hexdigest(),
                  'split_sha256':hashlib.sha256((checkpoint/'split.json').read_bytes()).hexdigest()}
        (checkpoint/'training.json').write_text(json.dumps(training))
        return {'checkpoint':str(checkpoint),'artifact_root':str(root),'control_mode':'position','state_action_dim':14,
                'feature_names':FEATURES,'checkpoint_index':8000,'runtime_gripper_coordinate_schema':'piper_model_raw_can_opening/1',
                'training_closed_reference_m':[-.0018,-.0011],
                'sha256':{name:hashlib.sha256((checkpoint/name).read_bytes()).hexdigest() for name in REQUIRED_FILES}}

    def test_complete_contract_and_corruption_detection(self):
        with tempfile.TemporaryDirectory() as directory:
            profile=self.fixture(Path(directory));checkpoint=Path(profile['checkpoint'])
            self.assertEqual(verify_artifacts(profile),checkpoint)
            (checkpoint/'model.safetensors').write_bytes(b'changed')
            with self.assertRaisesRegex(ValueError,'参数摘要不匹配'):verify_artifacts(profile)

    def test_missing_fingerprint_and_wrong_zero_are_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            profile=self.fixture(Path(directory));bad=copy.deepcopy(profile)
            del bad['sha256']['tokenizer/tokenizer.json']
            with self.assertRaises(ValueError):verify_artifacts(bad)
            bad=copy.deepcopy(profile);bad['training_closed_reference_m']=[0.,0.]
            with self.assertRaisesRegex(ValueError,'闭合参考不一致'):verify_artifacts(bad)

    def test_symlink_outside_asset_root_is_rejected(self):
        with tempfile.TemporaryDirectory() as directory,tempfile.TemporaryDirectory() as external:
            profile=self.fixture(Path(directory));model=Path(profile['checkpoint'])/'model.safetensors'
            other=Path(external)/'weights';other.write_bytes(model.read_bytes());model.unlink();model.symlink_to(other)
            with self.assertRaisesRegex(ValueError,'超出显式资产根目录'):verify_artifacts(profile)

    def test_explicit_backend_dispatch_and_seed_reset(self):
        with tempfile.TemporaryDirectory() as directory:
            profile={'backend':'lerobot_pi05'};path=Path(directory)/'profile.json';path.write_text(json.dumps(profile))
            policy=object()
            with patch('load_lerobot_pi05_policy.load_lerobot_policy',return_value=policy) as loader:
                result,actual=load_policy(path)
            self.assertIs(result,policy);self.assertEqual(actual,profile);loader.assert_called_once()
            path.write_text(json.dumps({'backend':'unknown'}))
            with self.assertRaisesRegex(ValueError,'未知模型加载后端'):load_policy(path)
        class Policy:
            def reset_rng(self,value):self.seed=value
        policy=Policy();reset_policy_rng(policy,123);self.assertEqual(policy.seed,123)


class ReadonlyStreamTests(unittest.TestCase):
    def run_case(self,inference_seconds):
        from types import SimpleNamespace
        import run_pi05_real_timed as runner
        class Clock:
            value=100.
            def monotonic(self):return self.value
            def perf_counter(self):return self.value
            def monotonic_ns(self):return round(self.value*1e9)
            def time_ns(self):return 1_800_000_000_000_000_000+round(self.value*1e9)
            def sleep(self,seconds):self.value+=seconds
        clock=Clock()
        with tempfile.TemporaryDirectory() as directory:
            out=Path(directory);(out/'chunks').mkdir();stream=out/'live';frame=stream/'frame_0';frame.mkdir(parents=True)
            state=np.zeros(14,np.float32);state[GRIPPERS]=RAW_CLOSED
            with (frame/'observation.npz').open('wb') as handle:
                np.savez(handle,state=state,prompt=np.asarray('抓香蕉'),
                         **{role:np.zeros((1,1,3),np.uint8) for role in CAMERAS})
            (frame/'capture.json').write_text(json.dumps({'oldest_source_monotonic_ns':clock.monotonic_ns(),
                                                         'oldest_source_timestamp_ns':clock.time_ns()}))
            (stream/'latest.json').write_text(json.dumps({'sequence':0,'directory':str(frame),
                'observation_sha256':hashlib.sha256((frame/'observation.npz').read_bytes()).hexdigest()}))
            class Policy:
                def infer(self,observation):
                    clock.value+=inference_seconds
                    actions=np.tile(observation['state'],(16,1));actions[:,1]=np.deg2rad(-3.)
                    return {'actions':actions}
            with patch.object(runner,'time',clock),patch.object(runner.subprocess,'Popen',side_effect=AssertionError('只读检查不能启动控制器')):
                result=runner.infer_live_without_motion(out,Policy(),{'control_mode':'position','checkpoint':'fixture','checkpoint_index':8000},
                    stream,SimpleNamespace(poll=lambda:None),{'projection_margin_deg':3.,'gripper_projection_margin_mm':5.},.01)
            with np.load(result['samples'][0]['actions_path'],allow_pickle=False) as data:
                self.assertAlmostEqual(np.rad2deg(data['raw_actions'][0,1]),-3.,places=5)
                self.assertAlmostEqual(np.rad2deg(data['actions'][0,1]),-2.,places=5)
            self.assertEqual(result['robot_commands'],0)
            self.assertFalse(result['motion_request_submitted'])
            return result

    def test_stream_checks_original_projection_without_control_process(self):
        result=self.run_case(.05)
        self.assertTrue(result['passed']);self.assertEqual(result['fresh_chunks'],1)
        self.assertGreater(result['samples'][0]['raw_violation_count'],0)
        self.assertAlmostEqual(result['samples'][0]['max_joint_projection_deg'],1.,places=5)

    def test_stream_rejects_stale_prediction(self):
        result=self.run_case(.45)
        self.assertFalse(result['passed']);self.assertEqual(result['stale_chunks'],1)


if __name__=='__main__':unittest.main()
