"""只用临时文件和进程桩验证相邻启动间隔，不重启实际相机。"""
import copy
import hashlib
import json
from pathlib import Path
import signal
import subprocess
import sys
import io
import time
import tempfile
import unittest
from unittest.mock import Mock, patch

from pi05_camera_startup import (DAY_NS, prepare_camera_startup, remember_camera_profile,
    camera_failure_reason, finalize_camera_startup)
import restart_inference_cameras as recovery


class StartupTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.addCleanup(self.temp.cleanup)
        self.root=Path(self.temp.name);(self.root/'config').mkdir()
        self.output=self.root/'.offline/real9999/timed_current'
        self.now=10*DAY_NS
        self.profile=self.profile_file('original.json')
        self.fresh=self.profile_file('fresh.json',gid='new')
        self.restart=Mock(return_value=Path(self.fresh['_path']))

    def profile_file(self,name,gid='old'):
        value={'camera_map':{'path':'config/map.json','sha256':'map'},
               'intrinsics':{'path':'config/info.json','sha256':'info'},'calibration_version':'fixed',
               'installation_epoch_id':'same_installation','rgb_spec':{'width':640,'height':480},
               'cameras':{role:{'serial':role,'usb_serial':role,'node':'/camera_'+role+'/camera',
                   'rgb_topic':'/'+role+'/rgb','info_topic':'/'+role+'/info'} for role in recovery.ROLES},'gid':gid}
        path=self.root/'config'/name;path.write_text(json.dumps(value));return self.load(path)

    def load(self,path):
        path=Path(path);value=json.loads(path.read_text())
        return {**value,'_path':str(path),'_sha256':hashlib.sha256(path.read_bytes()).hexdigest()}

    @property
    def state_path(self):return self.root/'.offline/real17999/camera_startup_state.json'

    def set_previous(self,stamp):
        self.state_path.parent.mkdir(parents=True,exist_ok=True)
        self.state_path.write_text(json.dumps({'schema_version':'piper_camera_startup/2','last_start_unix_ns':stamp}))

    def prepare(self,stamp=None,**kw):
        return prepare_camera_startup(self.root,self.profile,self.output,{},
            started_at_ns=self.now if stamp is None else stamp,restart=self.restart,loader=self.load,**kw)

    def test_only_strictly_more_than_24_hours_restarts(self):
        for gap,expected in [(DAY_NS-1,False),(DAY_NS,False),(DAY_NS+1,True)]:
            self.set_previous(self.now-gap);self.restart.reset_mock()
            selected,report=self.prepare()
            self.assertEqual(report['restarted'],expected)
            self.assertEqual(self.restart.call_count,int(expected))
            self.assertEqual(selected['_path'],self.fresh['_path'] if expected else self.profile['_path'])

    def test_repeated_23_hour_gaps_do_not_use_camera_uptime_or_last_restart_time(self):
        self.set_previous(DAY_NS)
        for hours in [23,46,69]:
            self.prepare(DAY_NS+hours*3600*1_000_000_000)
        self.restart.assert_not_called()
        self.prepare(DAY_NS+94*3600*1_000_000_000)
        self.restart.assert_called_once()
        selected,report=self.prepare(DAY_NS+95*3600*1_000_000_000)
        self.assertFalse(report['restarted']);self.assertEqual(selected['_path'],self.fresh['_path'])
        self.assertEqual(self.restart.call_count,1)

    def test_failed_camera_restart_is_excluded_and_next_entry_keeps_the_original_gap(self):
        previous=self.now-DAY_NS-1;self.set_previous(previous)
        self.restart.side_effect=RuntimeError('验收失败')
        with self.assertRaisesRegex(RuntimeError,'验收失败'):self.prepare()
        self.assertEqual(json.loads(self.state_path.read_text())['last_start_unix_ns'],previous)
        self.assertFalse(json.loads((self.output/'camera_startup.json').read_text())['counted'])
        self.restart.side_effect=None
        _,report=self.prepare(self.now+60*1_000_000_000)
        self.assertTrue(report['restarted']);self.assertEqual(self.restart.call_count,2)

    def test_history_migration_uses_latest_entry_even_if_that_entry_failed(self):
        previous=self.root/'.offline/real9999/timed_previous';previous.mkdir(parents=True)
        (previous/'status.json').write_text(json.dumps({'started_at_unix_ns':self.now-60*1_000_000_000,'phase':'stopped'}))
        self.output.mkdir(parents=True)
        (self.output/'status.json').write_text(json.dumps({'started_at_unix_ns':self.now}))
        _,report=self.prepare()
        self.assertEqual(report['gap_seconds'],60.);self.restart.assert_not_called()

    def test_camera_preflight_failure_rolls_back_but_model_or_can_failure_counts(self):
        previous=self.now-60*1_000_000_000;self.set_previous(previous)
        self.prepare()
        outcome=finalize_camera_startup(self.root,self.output,'相机停流')
        self.assertFalse(outcome['camera_start_counted'])
        self.assertEqual(json.loads(self.state_path.read_text())['last_start_unix_ns'],previous)
        _,report=self.prepare(self.now+10*1_000_000_000)
        self.assertEqual(report['gap_seconds'],70.)
        finalize_camera_startup(self.root,self.output)
        self.assertEqual(json.loads(self.state_path.read_text())['last_start_unix_ns'],self.now+10*1_000_000_000)

    def test_first_camera_failure_can_leave_no_previous_entry(self):
        self.prepare();finalize_camera_startup(self.root,self.output,'相机停流')
        self.assertIsNone(json.loads(self.state_path.read_text())['last_start_unix_ns'])
        _,report=self.prepare(self.now+DAY_NS+1)
        self.assertIsNone(report['gap_seconds']);self.restart.assert_not_called()

    def test_history_migration_skips_camera_failure_but_preserves_other_failure(self):
        for name,stamp,error in [('valid',self.now-DAY_NS-1,'CAN 预备检查失败'),
                                  ('camera',self.now-1,'相机停流：top 无 RGB 首帧')]:
            directory=self.root/'.offline/real9999'/('timed_'+name);directory.mkdir(parents=True)
            (directory/'status.json').write_text(json.dumps({'started_at_unix_ns':stamp,'phase':'stopped'}))
            (directory/'result.json').write_text(json.dumps({'passed':False,'error':error}))
        _,report=self.prepare()
        self.assertEqual(report['previous_start_unix_ns'],self.now-DAY_NS-1)
        self.restart.assert_called_once()

    def test_v1_counting_state_migrates_away_from_last_camera_failure(self):
        valid=self.root/'.offline/real9999/timed_valid';valid.mkdir(parents=True)
        (valid/'status.json').write_text(json.dumps({'started_at_unix_ns':self.now-DAY_NS-1}))
        failed=self.root/'.offline/real9999/timed_failed';failed.mkdir(parents=True)
        (failed/'status.json').write_text(json.dumps({'started_at_unix_ns':self.now-1}))
        (failed/'result.json').write_text(json.dumps({'passed':False,'error':'相机停流'}))
        self.set_previous(self.now-1)
        state=json.loads(self.state_path.read_text())
        state.update(schema_version='piper_camera_startup/1',last_output_dir=str(failed))
        self.state_path.write_text(json.dumps(state))
        _,report=self.prepare()
        self.assertTrue(report['restarted'])
        self.assertEqual(json.loads(self.state_path.read_text())['schema_version'],'piper_camera_startup/2')

    def test_runtime_camera_failure_preserves_fresh_source_and_earlier_start(self):
        previous=self.now-DAY_NS-1;self.set_previous(previous);self.prepare()
        finalize_camera_startup(self.root,self.output,'执行期间相机停流')
        state=json.loads(self.state_path.read_text())
        self.assertEqual(state['last_start_unix_ns'],previous)
        self.assertEqual(state['camera_profile']['path'],self.fresh['_path'])

    def test_finalization_never_rolls_back_a_different_entry(self):
        self.set_previous(self.now-1);self.prepare()
        other=self.root/'.offline/real9999/timed_other'
        prepare_camera_startup(self.root,self.profile,other,{},started_at_ns=self.now+1,
            restart=self.restart,loader=self.load)
        finalize_camera_startup(self.root,self.output,'相机停流')
        self.assertEqual(json.loads(self.state_path.read_text())['last_start_unix_ns'],self.now+1)

    def test_failure_classifier_uses_camera_evidence_and_does_not_exclude_can_only(self):
        live=self.output/'live';live.mkdir(parents=True)
        diagnostic=live/'input_status.json'
        diagnostic.write_text(json.dumps({'missing_inputs':['left'],'stale_inputs':[]}))
        self.assertIsNone(camera_failure_reason(self.output,'执行期间真机观测流退出'))
        diagnostic.write_text(json.dumps({'missing_inputs':['top_info'],'stale_inputs':[]}))
        self.assertIsNotNone(camera_failure_reason(self.output,'执行期间真机观测流退出'))
        self.assertIsNone(camera_failure_reason(self.output,'模型加载失败'))
        self.assertIsNotNone(camera_failure_reason(self.output,'RGB 发布者身份不符'))

    def test_failure_classifier_reads_camera_error_from_live_log(self):
        self.output.mkdir(parents=True)
        (self.output/'capture.log').write_text('ValueError: 相机发布者与本次推理来源记录不一致')
        self.assertIsNotNone(camera_failure_reason(self.output,'只读观测流提前退出'))

    def test_old_preflight_missing_frames_do_not_misclassify_later_can_failure(self):
        preflight=self.output/'input_preflight';preflight.mkdir(parents=True)
        (preflight/'input_status.json').write_text(json.dumps({'missing_inputs':['top','left','right']}))
        live=self.output/'live';live.mkdir()
        (live/'input_status.json').write_text(json.dumps({'missing_inputs':['left'],'stale_inputs':[]}))
        self.assertIsNone(camera_failure_reason(self.output,'执行期间真机观测流退出'))

    def test_legacy_history_recovers_start_from_updated_time_minus_elapsed(self):
        previous=self.root/'.offline/real9999/timed_previous';previous.mkdir(parents=True)
        (previous/'status.json').write_text(json.dumps({'updated_at':'1970-01-09T08:00:10+08:00','elapsed_seconds':10.}))
        _,report=self.prepare()
        self.assertEqual(report['previous_start_unix_ns'],8*DAY_NS)
        self.assertTrue(report['restarted'])

    def test_first_entry_and_clock_rollback_do_not_invent_a_long_gap(self):
        _,report=self.prepare();self.assertIsNone(report['gap_seconds']);self.restart.assert_not_called()
        self.set_previous(self.now+100)
        _,report=self.prepare();self.assertLess(report['gap_seconds'],0);self.restart.assert_not_called()

    def test_inference_only_uses_the_same_adjacent_entry_rule(self):
        self.set_previous(self.now-DAY_NS-1)
        self.prepare(inference_only=True)
        self.restart.assert_called_once()
        self.assertEqual(json.loads(self.state_path.read_text())['last_start_unix_ns'],self.now)

    def test_new_gid_profile_is_cached_but_explicit_profile_takes_priority(self):
        self.set_previous(self.now-DAY_NS-1);self.prepare()
        selected,_=self.prepare(self.now+1);self.assertEqual(selected['_path'],self.fresh['_path'])
        selected,_=self.prepare(self.now+2,explicit_profile=True)
        self.assertEqual(selected['_path'],self.profile['_path'])
        remember_camera_profile(self.root,self.profile)
        selected,_=self.prepare(self.now+3);self.assertEqual(selected['_path'],self.profile['_path'])

    def test_corrupt_state_or_cached_profile_never_triggers_unreviewed_recovery(self):
        self.set_previous('invalid')
        with self.assertRaisesRegex(ValueError,'记录损坏'):self.prepare()
        self.set_previous(self.now-DAY_NS-1);self.prepare()
        Path(self.fresh['_path']).write_text('{}')
        with self.assertRaisesRegex(ValueError,'摘要不符'):self.prepare(self.now+1)

    def test_restarted_profile_cannot_change_fixed_intrinsics_or_device_identity(self):
        self.set_previous(self.now-DAY_NS-1)
        bad=self.profile_file('changed.json');bad['intrinsics']['sha256']='changed'
        path=Path(bad['_path']);path.write_text(json.dumps(bad));self.restart.return_value=path
        with self.assertRaisesRegex(ValueError,'固定内参'):self.prepare()


def process(pid,argv,ppid=1,start=100):
    return {'pid':pid,'ppid':ppid,'start_ticks':start,'state':'S','argv':argv}


class RestartProcessTests(unittest.TestCase):
    def setUp(self):
        self.base={'camera_map':{'path':'config/camera_map.json'},'cameras':{
            role:{'node':'/camera_'+role+'/camera'} for role in recovery.ROLES}}
        self.argv=['/usr/bin/python3','/opt/ros/humble/bin/ros2','launch','piper','start_cameras.launch.py','camera:=left_wrist']

    def test_plan_excludes_can_recorder_and_other_launches(self):
        rows={10:process(10,self.argv),11:process(11,['orbbec_camera_node'],ppid=10),
              20:process(20,['piper_direct_can']),30:process(30,['episode_recorder.py'])}
        targets,commands=recovery.restart_plan(rows,self.base)
        self.assertEqual({r['pid'] for r in targets},{10,11});self.assertEqual(len(commands),3)
        self.assertEqual(commands[0],self.argv)

    def test_duplicate_unmanaged_or_mixed_control_nodes_refuse_before_signals(self):
        cases=[{10:process(10,self.argv),12:process(12,self.argv)},
               {11:process(11,['orbbec_camera_node','--ros-args','-r','__ns:=/camera_left_wrist'])},
               {10:process(10,self.argv),11:process(11,['piper_direct_can'],ppid=10)}]
        for rows in cases:
            with self.subTest(rows=rows),self.assertRaises(ValueError):recovery.restart_plan(rows,self.base)

    def test_stop_signals_only_verified_pid_instances_never_whole_terminal_group(self):
        rows={10:process(10,self.argv),11:process(11,['orbbec_camera_node'],ppid=10),20:process(20,['piper_direct_can'])}
        signals=[]
        def send(pid,sig):signals.append((pid,sig));rows.pop(pid)
        recovery.stop_records([rows[10],rows[11]],snapshot=lambda:copy.deepcopy(rows),send=send)
        self.assertEqual({pid for pid,_ in signals},{10,11})
        self.assertTrue(all(sig==signal.SIGINT for _,sig in signals));self.assertIn(20,rows)
        reused=process(10,self.argv,start=999);send=Mock()
        recovery.stop_records([process(10,self.argv)],snapshot=lambda:{10:reused},send=send)
        send.assert_not_called()

    def test_changed_command_is_not_signalled(self):
        send=Mock()
        with self.assertRaisesRegex(RuntimeError,'命令已改变'):
            recovery.stop_records([process(10,self.argv)],
                snapshot=lambda:{10:process(10,['another_service'])},send=send)
        send.assert_not_called()

    def test_unresponsive_old_process_stops_before_new_launch(self):
        class Clock:
            now=0.
            def monotonic(self):return self.now
            def sleep(self,seconds):self.now+=seconds
        row=process(10,self.argv);send=Mock()
        with self.assertRaisesRegex(RuntimeError,'旧进程未退出'):
            recovery.stop_records([row],snapshot=lambda:{10:row},send=send,clock=Clock())
        self.assertEqual([call.args[1] for call in send.call_args_list],[signal.SIGINT,signal.SIGTERM])

    def test_template_inherits_only_same_verified_rig_and_intrinsics(self):
        import camera_source_profile
        import capture_pi05_live
        base={'cameras':{'top':{'serial':'same'}},'intrinsics':{'sha256':'fixed'},
              'installation_epoch_id':'confirmed','_path':'/base','_sha256':'base'}
        template=copy.deepcopy(base);template.update(_path='/template',_sha256='template')
        with patch.object(camera_source_profile,'load_profile',return_value=base), \
             patch.object(capture_pi05_live,'local_profile',return_value=template):
            _,confirmation=recovery.validate_template(Path('/template'))
            self.assertEqual(confirmation['kind'],'inherited_from_verified_template')
            self.assertEqual(confirmation['sha256'],'template')
            template['intrinsics']['sha256']='changed'
            with self.assertRaisesRegex(ValueError,'固定内参'):recovery.validate_template(Path('/template'))


class RestartWorkerTests(unittest.TestCase):
    def worker(self,fail=False):
        import capture_pi05_live
        import pi05_recorder_gate
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);out=root/'.offline/restart';out.mkdir(parents=True)
            base={'camera_map':{'path':'config/camera_map.json'},'installation_epoch_id':'fixed',
                  'cameras':{role:{'serial':role,'usb_serial':role,'node':'/camera_'+role+'/camera'} for role in recovery.ROLES}}
            children=[Mock(pid=100+i) for i in range(3)]
            for child in children:child.poll.return_value=None
            running = {}
            def spawn(args,**kwargs):
                child=children[len(running)]
                running[child.pid]=process(child.pid,args)
                if fail=='reuse' and len(running)==3:running[100]=process(100,['unrelated_service'],start=999)
                return child
            def run(args,**kwargs):
                if '--inherit-installation-confirmation' not in args:
                    if fail is True:raise subprocess.CalledProcessError(1,args)
                    return Mock(returncode=0)
                if fail=='refresh':raise subprocess.CalledProcessError(1,args)
                evidence=Path(args[args.index('--evidence-dir')+1]);evidence.mkdir(parents=True)
                profile=Path(args[args.index('--output-profile')+1]);profile.parent.mkdir(parents=True);profile.write_text('{}')
                (evidence/'result.json').write_text(json.dumps({'frames':{r:120 for r in recovery.ROLES},'identity':str(evidence/'identity.json')}))
                return Mock(returncode=0)
            with patch.object(recovery,'ROOT',root), \
                 patch.object(pi05_recorder_gate,'require_recorder_idle') as idle, \
                 patch.object(recovery,'validate_template',return_value=(base,{'kind':'inherited'})), \
                 patch.object(recovery,'usb_serials',return_value=list(recovery.ROLES)), \
                 patch.object(recovery,'process_snapshot',side_effect=lambda:copy.deepcopy(running)), \
                 patch.object(recovery,'stop_records') as stop, \
                 patch.object(recovery.subprocess,'Popen',side_effect=spawn) as launch, \
                 patch.object(recovery.subprocess,'run',side_effect=run) as command, \
                 patch.object(recovery.time,'sleep'), \
                 patch.object(capture_pi05_live,'local_profile',return_value=base):
                if fail:
                    with self.assertRaises(RuntimeError if fail=='reuse' else subprocess.CalledProcessError):
                        recovery.execute(Path('/template'),out)
                    self.assertFalse((out/'result.json').exists());self.assertEqual(stop.call_count,2)
                    if fail=='refresh':self.assertEqual(command.call_count,2)
                    if fail=='reuse':
                        old=next(r for r in stop.call_args.args[0] if r['pid']==100)
                        self.assertEqual(old['start_ticks'],100)
                else:
                    recovery.execute(Path('/template'),out)
                    result=json.loads((out/'result.json').read_text())
                    self.assertTrue(result['passed']);self.assertFalse(result['usb_reset'])
                    self.assertEqual(result['can_frames_sent'],0);self.assertEqual(stop.call_count,1)
                    self.assertTrue(any('--inherit-installation-confirmation' in c.args[0] for c in command.call_args_list))
                idle.assert_called_once();self.assertEqual(launch.call_count,3)
                self.assertTrue(all(c.kwargs['start_new_session'] for c in launch.call_args_list))

    def test_verified_three_stream_restart_persists_new_source_and_keeps_launchers(self):self.worker()

    def test_missing_frames_cleans_new_launchers_and_never_reports_success(self):self.worker(fail=True)

    def test_invalid_refreshed_identity_cleans_new_launchers(self):self.worker(fail='refresh')

    def test_reused_new_launcher_pid_never_adopts_unrelated_process(self):self.worker(fail='reuse')

    def test_missing_usb_identity_prevents_stopping_any_process(self):
        import pi05_recorder_gate
        base={'cameras':{'top':{'usb_serial':'missing'}}}
        with patch.object(pi05_recorder_gate,'require_recorder_idle'), \
             patch.object(recovery,'validate_template',return_value=(base,{})), \
             patch.object(recovery,'usb_serials',return_value=[]), \
             patch.object(recovery,'stop_records') as stop, \
             patch.object(recovery.subprocess,'Popen') as launch:
            with self.assertRaisesRegex(RuntimeError,'未唯一在位'):
                recovery.execute(Path('/template'),Path('/unused'))
            stop.assert_not_called();launch.assert_not_called()


class ParentStartupTests(unittest.TestCase):
    def run_parent(self,fail=False,capture_error=None):
        import run_pi05_real_timed as parent
        import pi05_camera_startup as startup
        profile_path=parent.ROOT/'config/pi05_checkpoint9999_runtime.json'
        source_path=Path(json.loads(profile_path.read_text()).get('camera_source_profile',parent.DEFAULT_CAMERA_PROFILE))
        with tempfile.TemporaryDirectory(dir=parent.ROOT/'.offline') as directory:
            root=Path(directory);out=root/'run';state_path=root/'.offline/real17999/camera_startup_state.json'
            state_path.parent.mkdir(parents=True);state_path.write_text(json.dumps({
                'schema_version':'piper_camera_startup/1','last_start_unix_ns':time.time_ns()-DAY_NS-1_000_000_000}))
            fresh=root/'config/fresh_camera_profile.json';fresh.parent.mkdir()
            fresh.write_bytes(source_path.read_bytes())
            order=[];capture=Mock();capture.poll.return_value=0;capture.wait.return_value=0
            def restart(*_args):
                order.append('restart')
                if fail:raise RuntimeError('重启后无帧，未通过验收')
                return fresh
            def start(_directory,profile,*_args):
                order.append('capture');self.assertEqual(profile['_path'],str(fresh));return capture
            def ready(_capture,path,*_args,**_kwargs):
                if capture_error:raise RuntimeError(capture_error)
                path.mkdir();(path/'capture.json').write_text(json.dumps({
                    'source_skew_ms':1.,'oldest_source_age_ms':10.,'received':{},'rejected':{}}))
            with patch.object(parent,'ROOT',root), \
                 patch.object(sys,'argv',['program','--output-dir',str(out),'--profile',str(profile_path)]), \
                 patch.object(parent,'require_recorder_idle',return_value={'state':'idle'}), \
                 patch.object(parent,'inspect_gpu',return_value={'passed':True}), \
                 patch.object(startup,'restart_camera_streams',side_effect=restart) as action, \
                 patch.object(parent,'start_live_capture',side_effect=start) as start_capture, \
                 patch.object(parent,'wait_for_live_stream',side_effect=ready), \
                 patch.object(parent,'load_policy',side_effect=RuntimeError('测试到达模型边界，未加载模型')) as load, \
                 patch.object(parent.subprocess,'Popen') as controller, \
                 patch.object(parent.signal,'signal'),patch('sys.stdout',new_callable=io.StringIO):
                self.assertEqual(parent.main(),1)
            action.assert_called_once();controller.assert_not_called()
            result=json.loads((out/'result.json').read_text())
            if fail:
                start_capture.assert_not_called();load.assert_not_called()
                self.assertIn('未通过验收',result['error'])
            elif capture_error:
                load.assert_not_called()
                self.assertEqual(result['camera_failure'],'相机' in capture_error)
            else:
                self.assertEqual(order,['restart','capture']);load.assert_called_once()
                self.assertIn('未加载模型',result['error'])
                state=json.loads(state_path.read_text());self.assertEqual(state['camera_profile']['path'],str(fresh))
            state=json.loads(state_path.read_text())
            excluded=fail or (capture_error is not None and '相机' in capture_error)
            self.assertEqual(result['camera_start_counted'],not excluded)
            self.assertEqual(state['last_start_unix_ns']<time.time_ns()-DAY_NS,excluded)
            self.assertEqual(result['real_observation_inference_calls'],0)
            self.assertIsNone(result['controller'])

    def test_long_gap_restarts_and_uses_new_source_before_model_or_motion(self):self.run_parent()

    def test_failed_restart_prevents_capture_model_and_motion(self):self.run_parent(fail=True)

    def test_camera_preflight_failure_does_not_advance_entry_timer(self):
        self.run_parent(capture_error='相机停流：top 无 RGB 首帧')

    def test_can_only_preflight_failure_still_advances_entry_timer(self):
        self.run_parent(capture_error='未收到新鲜同步输入：left CAN 无反馈')


if __name__=='__main__':unittest.main()
