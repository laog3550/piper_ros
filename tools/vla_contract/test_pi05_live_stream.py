"""不连接硬件，验证观测缺失、参数拒绝和启动超时的可诊断性。"""
from collections import Counter,deque
import copy,hashlib
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock,patch

from capture_pi05_live import ROLES,ROOT,DEFAULT_CAMERA_PROFILE,input_status,local_profile,check_runtime_publishers
import run_pi05_real_timed as runner


class LiveStreamTests(unittest.TestCase):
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
