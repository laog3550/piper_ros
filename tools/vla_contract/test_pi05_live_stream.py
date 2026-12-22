"""不连接硬件，验证观测缺失、参数拒绝和启动超时的可诊断性。"""
from collections import Counter,deque
import copy,hashlib,io,sys
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock,patch
import numpy as np

from capture_pi05_live import (ROLES,ROOT,DEFAULT_CAMERA_PROFILE,input_status,local_profile,
                               check_runtime_publishers,advance_stream_deadline,select_synchronized_input)
import run_pi05_real_timed as runner


class LiveStreamTests(unittest.TestCase):
    def synchronized_fixture(self):
        now=1_000_000_000;stamp=now-20_000_000
        buffers={role:deque([(stamp,np.zeros((1,1,3),np.uint8),{})]) for role in ROLES}
        for arm in ('left','right'):
            buffers[arm]=deque([(stamp,np.zeros(7,np.float32),{'source_can_stamps_ns':[stamp]*4})])
        efforts={'left':{stamp:-.4},'right':{stamp:-.7}}
        return buffers,efforts,now,stamp

    def test_selected_efforts_survive_cache_eviction_during_publisher_discovery(self):
        buffers,efforts,now,stamp=self.synchronized_fixture()
        selected=select_synchronized_input(buffers,efforts,now,'position_effort')
        efforts['left'].clear();efforts['right'].clear()
        self.assertEqual(selected[0],stamp)
        np.testing.assert_allclose(selected[3],[-.4,-.7])

    def test_missing_exact_2a8_effort_cannot_be_replaced_by_a_newer_sample(self):
        buffers,efforts,now,stamp=self.synchronized_fixture()
        efforts['left']={stamp+1:-.9}
        self.assertIsNone(select_synchronized_input(buffers,efforts,now,'position_effort'))
        self.assertIsNotNone(select_synchronized_input(buffers,efforts,now,'position'))

    def test_synchronized_snapshot_still_rejects_old_or_skewed_sources(self):
        buffers,efforts,now,stamp=self.synchronized_fixture()
        self.assertIsNone(select_synchronized_input(buffers,efforts,now+200_000_000,'position_effort'))
        buffers['left'][0][2]['source_can_stamps_ns'][0]=stamp-50_000_000
        self.assertIsNone(select_synchronized_input(buffers,efforts,now,'position_effort'))

    def test_capture_schedule_does_not_add_file_processing_time_to_period(self):
        scheduled = 0.
        for index in range(1, 101):
            scheduled = advance_stream_deadline(scheduled, scheduled+.023, .1)
            self.assertAlmostEqual(scheduled, index*.1)

    def test_capture_stall_skips_missed_ticks_without_backlog_or_burst(self):
        self.assertAlmostEqual(advance_stream_deadline(1., 1.35, .1), 1.4)
        self.assertAlmostEqual(advance_stream_deadline(1.4, 1.42, .1), 1.5)
        for previous, now, period in ((np.nan, 1., .1), (0., np.inf, .1), (0., 0., 0.)):
            with self.assertRaises(ValueError):advance_stream_deadline(previous, now, period)

    def test_observation_hash_and_decode_use_one_read_of_the_same_bytes(self):
        with TemporaryDirectory() as directory:
            path=Path(directory)/'observation.npz'
            arrays={'state':np.arange(16,dtype=np.float32),'prompt':np.asarray('测试任务'),
                    **{role:np.zeros((8,12,3),np.uint8) for role in ('top_rgb','left_wrist_rgb','right_wrist_rgb')}}
            np.savez(path,**arrays)
            content=path.read_bytes();digest=hashlib.sha256(content).hexdigest()
            with patch.object(Path,'read_bytes',return_value=content) as read:
                obs=runner.load_observation(path,digest)
            read.assert_called_once_with()
            np.testing.assert_array_equal(obs['state'],arrays['state'])
            self.assertEqual(obs['prompt'],'测试任务')
            for role,value in obs['images'].items():np.testing.assert_array_equal(value,arrays[role])
            with self.assertRaisesRegex(ValueError,'摘要不匹配'):runner.load_observation(path,'0'*64)

    def test_observation_freshness_can_expire_during_load_and_prefers_monotonic_time(self):
        captured={'oldest_source_timestamp_ns':100,'oldest_source_monotonic_ns':1_000_000_000}
        self.assertTrue(runner.observation_is_fresh(captured,now_ns=999_000_000_000,now_monotonic_ns=1_170_000_000))
        self.assertTrue(runner.observation_is_fresh(captured,now_ns=0,now_monotonic_ns=1_180_000_000))
        self.assertFalse(runner.observation_is_fresh(captured,now_ns=0,now_monotonic_ns=1_181_000_000))
        self.assertFalse(runner.observation_is_fresh(captured,now_ns=0,now_monotonic_ns=999_000_000))
        self.assertTrue(runner.observation_is_fresh({'oldest_source_timestamp_ns':100},now_ns=180_000_100,now_monotonic_ns=0))

    def test_fresh_grasp_progress_explains_deliberate_joint_hold(self):
        with TemporaryDirectory() as directory:
            path=Path(directory)/'progress.json'
            path.write_text(json.dumps({'phase':'acquiring','message':'双臂保持，夹爪控制仍在运行',
                'updated_monotonic_ns':1_000_000_000,'command_can_mm':40.,'feedback_effort_nm':-.6,
                'minimum_closure_seconds':4.2,'acquire_remaining_seconds':12.}))
            progress=runner.read_grasp_progress(path,1_200_000_000)
            self.assertFalse(progress['progress_stale'])
            self.assertEqual(progress['progress_age_ms'],200.)
            self.assertIn('仍在运行',progress['message'])
            self.assertEqual(progress['minimum_closure_seconds'],4.2)
            self.assertEqual(progress['feedback_effort_nm'],-.6)

    def test_stale_or_missing_progress_never_claims_control_is_still_running(self):
        with TemporaryDirectory() as directory:
            path=Path(directory)/'progress.json'
            self.assertIsNone(runner.read_grasp_progress(path))
            path.write_text(json.dumps({'phase':'acquiring','message':'控制仍在运行',
                                       'updated_monotonic_ns':1_000_000_000}))
            progress=runner.read_grasp_progress(path,3_000_000_000)
            self.assertTrue(progress['progress_stale'])
            self.assertNotIn('仍在运行',progress['message'])
            path.write_text('incomplete')
            self.assertIsNone(runner.read_grasp_progress(path))

    def test_release_commit_progress_reports_remaining_time_and_model_goal(self):
        with TemporaryDirectory() as directory:
            path=Path(directory)/'progress.json'
            path.write_text(json.dumps({'phase':'releasing','message':'夹爪保持开爪目标，其他关节跟随模型',
                'updated_monotonic_ns':1_000_000_000,'release_confirmed':True,
                'release_commit_remaining_seconds':.179123,'release_latched_can_mm':63.,
                'release_latched_effort_nm':0.,'release_required_seconds':.1}))
            progress=runner.read_grasp_progress(path,1_100_000_000)
            self.assertEqual(progress['phase'],'releasing')
            self.assertTrue(progress['release_confirmed'])
            self.assertEqual(progress['release_commit_remaining_seconds'],.179)
            self.assertEqual(progress['release_latched_can_mm'],63.)
            self.assertFalse(progress['progress_stale'])

    def test_missing_wrist_streams_are_reported_separately_from_healthy_can(self):
        now=1_000_000_000
        buffers={key:deque() for key in (*ROLES,'left','right')}
        for key in ('top','left','right'):buffers[key].append((now-10_000_000,None))
        result=input_status(buffers,{'top':{}},Counter(left=20,right=20,top=5),Counter(),now)
        self.assertEqual(set(result['missing_inputs']),
                         {'left_wrist','right_wrist','left_wrist_info','right_wrist_info'})
        self.assertEqual(result['stale_inputs'],[])

    def test_invalid_intrinsics_remain_visible_when_all_images_arrive(self):
        now=1_000_000_000
        buffers={key:deque([(now-10_000_000,None)]) for key in (*ROLES,'left','right')}
        reason='top_info:top：k 与固定相机参数不一致，须复核配置变化'
        result=input_status(buffers,{'left_wrist':{},'right_wrist':{}},Counter(),Counter({reason:12}),now)
        self.assertEqual(result['missing_inputs'],['top_info'])
        self.assertEqual(result['rejected'][reason],12)

    def test_stale_and_future_sources_are_distinguished_from_missing_sources(self):
        buffers={'top':deque([(800_000_000,None)]),
                 'left':deque([(1_010_000_000,None)]),'right':deque()}
        result=input_status(buffers,{r:{} for r in ROLES},Counter(),Counter(),1_000_000_000)
        self.assertEqual(result['missing_inputs'],['right'])
        self.assertEqual(result['stale_inputs'],['top','left'])

    def test_startup_timeout_includes_live_rejection_instead_of_generic_error(self):
        with TemporaryDirectory() as directory:
            stream=Path(directory);log=stream/'capture.log';log.write_text('')
            reason={'missing_inputs':['top_info'],'rejected':{'top_info:k 不一致':20}}
            (stream/'input_status.json').write_text(json.dumps(reason,ensure_ascii=False))
            with patch.object(runner.time,'monotonic',side_effect=[0.,11.]):
                with self.assertRaisesRegex(RuntimeError,'top_info:k 不一致'):
                    runner.wait_for_live_stream(SimpleNamespace(poll=lambda:None),stream,log)

    def test_early_collector_exit_preserves_original_error(self):
        with TemporaryDirectory() as directory:
            stream=Path(directory);log=stream/'capture.log';log.write_text('RuntimeError: 输入被拒绝')
            with self.assertRaisesRegex(RuntimeError,'输入被拒绝'):
                runner.wait_for_live_stream(SimpleNamespace(poll=lambda:1),stream,log)

    def test_ready_stream_returns_without_waiting(self):
        with TemporaryDirectory() as directory:
            stream=Path(directory);(stream/'latest.json').write_text('{}')
            process=Mock()
            runner.wait_for_live_stream(process,stream,stream/'capture.log')
            process.poll.assert_not_called()

    def test_single_frame_preflight_accepts_completed_capture(self):
        with TemporaryDirectory() as directory:
            stream=Path(directory);(stream/'capture.json').write_text('{}')
            process=Mock()
            runner.wait_for_live_stream(process,stream,stream/'capture.log',ready_name='capture.json')
            process.poll.assert_not_called()

    def test_missing_input_fails_before_model_loading_or_controller_start(self):
        profile=runner.ROOT/'config/pi05_checkpoint9999_runtime.json'
        with TemporaryDirectory(dir=runner.ROOT/'.offline') as directory:
            root=Path(directory);out=root/'run'
            (root/'.offline/real17999').mkdir(parents=True)
            process=Mock();process.poll.return_value=None
            with patch.object(runner,'ROOT',root),\
                 patch.object(sys,'argv',['program','--output-dir',str(out),'--profile',str(profile)]),\
                 patch.object(runner,'require_recorder_idle',return_value={'state':'idle'}),\
                 patch.object(runner,'inspect_gpu',return_value={'passed':True}),\
                 patch.object(runner,'start_live_capture',return_value=process) as capture,\
                 patch.object(runner,'wait_for_live_stream',side_effect=RuntimeError('缺少 right_wrist')),\
                 patch.object(runner,'load_policy') as load,\
                 patch.object(runner.subprocess,'Popen') as controller,\
                 patch('sys.stdout',new_callable=io.StringIO):
                self.assertEqual(runner.main(),1)
            capture.assert_called_once()
            self.assertEqual(capture.call_args.args[0],out/'input_preflight')
            load.assert_not_called();controller.assert_not_called()
            process.send_signal.assert_called_once()
            result=json.loads((out/'result.json').read_text())
            self.assertIn('right_wrist',result['error'])
            self.assertEqual(result['real_observation_inference_calls'],0)
            self.assertIsNone(result['controller'])

    def test_verified_input_preflight_finishes_before_model_loading(self):
        profile=runner.ROOT/'config/pi05_checkpoint9999_runtime.json'
        with TemporaryDirectory(dir=runner.ROOT/'.offline') as directory:
            root=Path(directory);out=root/'run'
            (root/'.offline/real17999').mkdir(parents=True)
            process=Mock();process.poll.return_value=0;process.wait.return_value=0
            def ready(_process,stream,_log,**kwargs):
                self.assertEqual(kwargs,{'ready_name':'capture.json'})
                stream.mkdir()
                (stream/'capture.json').write_text(json.dumps({'source_skew_ms':12.,
                    'oldest_source_age_ms':35.,'received':{'left_wrist':1},'rejected':{}}))
            def load(*_args,**_kwargs):
                process.wait.assert_called_once_with(timeout=3)
                self.assertTrue((out/'input_preflight/capture.json').exists())
                raise RuntimeError('测试到达模型加载阶段')
            with patch.object(runner,'ROOT',root),\
                 patch.object(sys,'argv',['program','--output-dir',str(out),'--profile',str(profile)]),\
                 patch.object(runner,'require_recorder_idle',return_value={'state':'idle'}),\
                 patch.object(runner,'inspect_gpu',return_value={'passed':True}),\
                 patch.object(runner,'start_live_capture',return_value=process),\
                 patch.object(runner,'wait_for_live_stream',side_effect=ready),\
                 patch.object(runner,'load_policy',side_effect=load) as model,\
                 patch.object(runner.subprocess,'Popen') as controller,\
                 patch('sys.stdout',new_callable=io.StringIO):
                self.assertEqual(runner.main(),1)
            model.assert_called_once();controller.assert_not_called()
            self.assertIn('测试到达模型加载阶段',json.loads((out/'result.json').read_text())['error'])

    def test_runtime_snapshot_is_exact_and_hash_bound_without_changing_training_profile(self):
        base=json.loads(DEFAULT_CAMERA_PROFILE.read_text())
        before=hashlib.sha256(DEFAULT_CAMERA_PROFILE.read_bytes()).hexdigest()
        snapshot=json.loads((ROOT/base['intrinsics']['path']).read_text())
        identity={'operator_installation_unchanged':True,'geometry_verified':False,
                  'cameras':{role:{'serial':base['cameras'][role]['serial'],
                                   'usb_serial':base['cameras'][role]['usb_serial'],
                                   'info':snapshot['cameras'][role]} for role in ROLES},
                  'publishers':{'/test_rgb':[{'gid':'1234'}]}}
        with TemporaryDirectory(dir=ROOT/'.offline') as directory:
            directory=Path(directory);identity_path=directory/'identity.json'
            identity_path.write_text(json.dumps(identity))
            profile=copy.deepcopy(base)
            profile.update(schema_version='piper_pi05_runtime_camera_source/1',
                           status='verified_for_pi05_raw_rgb_session',runtime_identity={
                               'path':str(identity_path),'sha256':hashlib.sha256(identity_path.read_bytes()).hexdigest()})
            path=directory/'profile.json';path.write_text(json.dumps(profile))
            actual=local_profile(path)
            self.assertEqual(actual['_runtime_publishers'],identity['publishers'])
            identity['cameras']['top']['info']['k'][0]+=1
            identity_path.write_text(json.dumps(identity))
            with self.assertRaisesRegex(ValueError,'摘要不匹配'):local_profile(path)
            profile['runtime_identity']['sha256']=hashlib.sha256(identity_path.read_bytes()).hexdigest()
            path.write_text(json.dumps(profile))
            with self.assertRaisesRegex(ValueError,'k 与固定相机参数不一致'):local_profile(path)
        self.assertEqual(hashlib.sha256(DEFAULT_CAMERA_PROFILE.read_bytes()).hexdigest(),before)

    def test_restarted_camera_is_rejected_even_when_node_name_is_unchanged(self):
        expected={'/test_rgb':[{'node_name':'camera','node_namespace':'/top','gid':'original'}]}
        profile={'_runtime_publishers':expected}
        check_runtime_publishers(profile,copy.deepcopy(expected))
        changed=copy.deepcopy(expected);changed['/test_rgb'][0]['gid']='restarted'
        with self.assertRaisesRegex(ValueError,'进程可能已重启'):check_runtime_publishers(profile,changed)


if __name__=='__main__':unittest.main()
