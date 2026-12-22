"""不连接GPU或机械臂，验证资源只记录、外部占用不拒绝启动。"""
import io
import json
from pathlib import Path
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from pi05_gpu_readiness import inspect_gpu, require_gpu_available


def query(processes='', *, utilization=11, own_pid=100, environ=None, labels=None):
    calls = []
    def runner(args, **kwargs):
        calls.append(args)
        data = (f'0, GPU-one, RTX 5880, {utilization}, 49140, 44\n'
                if args[1].startswith('--query-gpu=') else processes)
        return SimpleNamespace(stdout=data)
    result = inspect_gpu(runner=runner, own_pid=own_pid, environ={} if environ is None else environ,
                         labeler=lambda pid, path: (labels or {}).get(pid, Path(path).name))
    return result, calls


class GPUReadinessTests(unittest.TestCase):
    def test_idle_remote_desktop_context_is_allowed(self):
        result, _ = query('GPU-one, 42, /opt/uuyc/bin/uuyc_server, 424\n')
        self.assertTrue(result['passed'])
        self.assertEqual(result['foreign_compute_processes'][0]['pid'], 42)

    def test_other_training_is_recorded_without_refusal_or_signalling_it(self):
        result, calls = query('GPU-one, 4147501, /env/bin/python, 14680\n',
                              utilization=100, labels={4147501:'lerobot-train'})
        self.assertTrue(result['passed'])
        self.assertFalse(result['enforced_before_motion'])
        self.assertEqual(result['blocking_processes'], [])
        self.assertEqual(result['foreign_compute_processes'][0]['memory_mib'],14680)
        with patch('pi05_gpu_readiness.inspect_gpu', return_value=result):
            self.assertEqual(require_gpu_available(),result)
        self.assertTrue(all(args[0] == '/usr/bin/nvidia-smi' and any('--query-' in a for a in args) for args in calls))

    def test_explicit_training_is_also_observe_only_with_idle_sample(self):
        result, _ = query('GPU-one, 42, python, 256\n', utilization=0, labels={42:'train.py'})
        self.assertTrue(result['passed'])
        self.assertIsNone(result['foreign_compute_processes'][0]['blocking_reason'])

    def test_reported_service_large_or_unknown_memory_never_triggers_occupancy_refusal(self):
        for memory in ('6866','40000','N/A'):
            with self.subTest(memory=memory):
                result, _ = query(f'GPU-one, 2457116, python, {memory}\n', utilization=1)
                self.assertTrue(result['passed'])
                self.assertEqual(result['mode'],'observe_only')
                self.assertEqual(result['blocking_processes'],[])
                process=result['foreign_compute_processes'][0]
                self.assertEqual(process['pid'],2457116)
                self.assertEqual(process['memory_mib'],int(memory) if memory.isdigit() else None)
                self.assertIsNone(process['blocking_reason'])

    def test_own_warmup_and_small_remote_context_do_not_block_motion(self):
        result, _ = query('GPU-one, 100, python, 30000\nGPU-one, 42, uuyc_server, 424\n', utilization=100)
        self.assertTrue(result['passed'])

    def test_other_gpu_is_not_confused_with_selected_device(self):
        result, calls = query('GPU-other, 42, lerobot-train, 20000\n', environ={'CUDA_VISIBLE_DEVICES':'GPU-one'})
        self.assertTrue(result['passed'])
        self.assertIn('--id=GPU-one', calls[0])

    def test_query_failure_never_counts_as_available(self):
        def failed(*args, **kwargs):raise subprocess.TimeoutExpired('nvidia-smi', 3.)
        with self.assertRaisesRegex(RuntimeError, '无法核对GPU占用'):
            inspect_gpu(runner=failed, environ={})

    def test_no_visible_cuda_device_is_refused(self):
        with self.assertRaisesRegex(RuntimeError, '没有可见'):
            inspect_gpu(environ={'CUDA_VISIBLE_DEVICES':'-1'})

    def run_parent(self, readonly):
        import run_pi05_real_timed as parent
        blocked, _ = query('GPU-one, 42, python, 14680\n', labels={42:'lerobot-train'})
        # 历史格式的占用报告也不能重新触发父流程的旧拒绝分支。
        blocked.update(passed=False,blocking_processes=[{'pid':42,'label':'lerobot-train','memory_mib':14680}])
        profile = parent.ROOT / 'config/pi05_checkpoint9999_runtime.json'
        with tempfile.TemporaryDirectory(dir=parent.ROOT/'.offline') as directory:
            root = Path(directory);out = root/'run'
            (root/'.offline/real17999').mkdir(parents=True)
            argv = ['program','--output-dir',str(out),'--profile',str(profile)]
            if readonly:argv.append('--inference-only')
            with patch.object(parent,'ROOT',root), patch.object(sys,'argv',argv), \
                 patch.object(parent,'require_recorder_idle',return_value={'state':'idle'}), \
                 patch.object(parent,'inspect_gpu',return_value=blocked), \
                 patch.object(parent,'load_policy') as load, \
                 patch.object(parent,'start_live_capture',side_effect=RuntimeError('已进入输入检查边界，测试未连接设备')) as capture, \
                 patch.object(parent.subprocess,'Popen') as controller, \
                 patch.object(parent.signal,'signal'), patch('sys.stdout',new_callable=io.StringIO):
                self.assertEqual(parent.main(), 1)
            load.assert_not_called();controller.assert_not_called()
            capture.assert_called_once()
            result = json.loads((out/'result.json').read_text())
            self.assertEqual(result['submitted_chunks'], 0)
            report = json.loads((out/'gpu_startup.json').read_text())
            self.assertFalse(report['enforced_before_motion'])
            return result

    def test_foreign_occupancy_no_longer_stops_motion_mode_before_input_checks(self):
        result = self.run_parent(False)
        self.assertIn('已进入输入检查边界', result['error'])
        self.assertEqual(result['real_observation_inference_calls'], 0)

    def test_explicit_readonly_benchmark_can_measure_a_shared_gpu(self):
        result = self.run_parent(True)
        self.assertIn('已进入输入检查边界', result['error'])

    def test_before_motion_snapshot_does_not_reintroduce_foreign_occupancy_refusal(self):
        import numpy as np
        import run_pi05_real_timed as parent
        report,_=query('GPU-one, 2457116, python, 6866\n',utilization=1)
        report.update(passed=False,blocking_processes=[{'pid':2457116,'label':'python','memory_mib':6866}])
        profile_path=parent.ROOT/'config/pi05_checkpoint9999_runtime.json'
        capture=Mock();capture.wait.return_value=0;capture.poll.return_value=None
        policy=Mock();policy.infer.return_value={'actions':np.zeros((16,14),dtype=np.float32)}
        def start(directory,*args,**kwargs):
            directory.mkdir(parents=True,exist_ok=True)
            (directory/'capture.json').write_text(json.dumps({
                'source_skew_ms':0.,'oldest_source_age_ms':0.,'received':{},'rejected':{}}))
            return capture
        with tempfile.TemporaryDirectory(dir=parent.ROOT/'.offline') as directory:
            root=Path(directory);out=root/'run';(root/'.offline/real17999').mkdir(parents=True)
            argv=['program','--output-dir',str(out),'--profile',str(profile_path)]
            with patch.object(parent,'ROOT',root),patch.object(sys,'argv',argv), \
                 patch.object(parent,'require_recorder_idle',return_value={'state':'idle'}), \
                 patch.object(parent,'inspect_gpu',side_effect=lambda:dict(report)) as inspect, \
                 patch.object(parent,'start_live_capture',side_effect=start), \
                 patch.object(parent,'wait_for_live_stream'), \
                 patch.object(parent,'load_policy',return_value=(policy,{'checkpoint_index':9999,'checkpoint':'fake','control_mode':'position'})), \
                 patch.object(parent,'runtime_control_spec',return_value={'state_action_dim':14}), \
                 patch.object(parent,'reset_policy_rng'), \
                 patch.object(parent.subprocess,'Popen',side_effect=RuntimeError('到达执行器启动边界，测试未启动设备')) as launch, \
                 patch.object(parent.signal,'signal'),patch('sys.stdout',new_callable=io.StringIO):
                self.assertEqual(parent.main(),1)
            result=json.loads((out/'result.json').read_text())
            self.assertEqual(inspect.call_count,2,result.get('error'))
            launch.assert_called_once()
            policy.infer.assert_called_once()  # 仅合成数组桩，没有实际模型或GPU调用。
            saved=json.loads((out/'gpu_before_motion.json').read_text())
            self.assertFalse(saved['enforced_before_motion'])
            self.assertIn('到达执行器启动边界',result['error'])
            self.assertEqual(result['submitted_chunks'],0)


if __name__ == '__main__':
    unittest.main()
