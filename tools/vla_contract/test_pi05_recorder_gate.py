"""不连接 CAN，验证录制服务失联、忙碌及提前拒绝模型启动。"""
import io,json,socket,sys,tempfile,threading,unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock,patch

import pi05_recorder_gate as gate
import run_pi05_real_timed as runner


class RecorderGateTests(unittest.TestCase):
    def test_configured_real_unix_service_accepts_status_only(self):
        for explicit in (False,True):
            with self.subTest(explicit=explicit),tempfile.TemporaryDirectory() as directory:
                root=Path(directory);output=root/'episodes';output.mkdir()
                path=root/'custom.sock' if explicit else output/'recorder.sock'
                config={'output_dir':str(output)}
                if explicit:config['socket_path']=str(path)
                config_path=root/'recorder.json';config_path.write_text(json.dumps(config))
                requests=[];errors=[]
                with socket.socket(socket.AF_UNIX) as server:
                    server.bind(str(path));server.listen(1);server.settimeout(2)
                    def serve():
                        try:
                            connection,_=server.accept()
                            with connection:
                                connection.settimeout(2)
                                requests.append(json.loads(connection.recv(65536)))
                                connection.sendall(b'{"ok":true,"result":{"state":"idle"}}')
                        except Exception as exc:errors.append(str(exc))
                    thread=threading.Thread(target=serve,daemon=True);thread.start()
                    try:
                        with patch.object(gate,'RECORDER_CONFIG_PATH',config_path):
                            self.assertEqual(gate.require_recorder_idle(),{'state':'idle'})
                    finally:thread.join(timeout=3)
                self.assertFalse(thread.is_alive());self.assertEqual(errors,[])
                self.assertEqual(requests,[{'action':'status'}])

    def test_config_changes_are_resolved_at_check_time(self):
        with tempfile.TemporaryDirectory() as directory:
            config=Path(directory)/'recorder.json'
            with patch.object(gate,'RECORDER_CONFIG_PATH',config):
                for name in ('first','second'):
                    output=Path(directory)/name;config.write_text(json.dumps({'output_dir':str(output)}))
                    self.assertEqual(gate.recorder_socket_path(),output/'recorder.sock')

    def test_missing_or_invalid_config_fails_before_connecting(self):
        with tempfile.TemporaryDirectory() as directory:
            config=Path(directory)/'recorder.json'
            for contents in (None,'bad-json','[]','{}','{"socket_path":""}'):
                with self.subTest(contents=contents):
                    if contents is not None:config.write_text(contents)
                    with patch.object(gate,'RECORDER_CONFIG_PATH',config),patch.object(gate.socket,'socket') as connection:
                        with self.assertRaises(gate.RecorderStatusError):gate.require_recorder_idle()
                    connection.assert_not_called()

    def query(self,payload):
        connection=MagicMock()
        connection.__enter__.return_value=connection
        raw=payload if isinstance(payload,bytes) else json.dumps(payload).encode()
        connection.recv.side_effect=[raw[:5],raw[5:],b'']
        with patch.object(gate.socket,'socket',return_value=connection):
            result=gate.require_recorder_idle()
        connection.sendall.assert_called_once_with(b'{"action":"status"}')
        return result

    def test_only_explicit_idle_is_accepted_across_fragmented_response(self):
        self.assertEqual(self.query({'ok':True,'result':{'state':'idle','pending':[]}}),
                         {'state':'idle','pending':[]})

    def test_recording_and_other_states_remain_refused(self):
        for state in ('recording','stopped','interrupted',None):
            with self.subTest(state=state),self.assertRaisesRegex(gate.RecorderStatusError,'未确认 idle'):
                self.query({'ok':True,'result':{'state':state}})

    def test_failed_or_malformed_response_never_counts_as_idle(self):
        for response in (b'not-json',[],{'ok':False,'result':{'state':'idle'}},
                         {'ok':True,'result':None}):
            with self.subTest(response=response),self.assertRaises(gate.RecorderStatusError):self.query(response)

    def test_missing_socket_explains_service_dependency(self):
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'missing.sock'
            with self.assertRaisesRegex(gate.RecorderStatusError,'episode_recorder.py serve'):
                gate.require_recorder_idle(path)

    def test_stale_socket_is_not_accepted_as_a_running_service(self):
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'stale.sock'
            with socket.socket(socket.AF_UNIX) as server:server.bind(str(path))
            self.assertTrue(path.exists())
            with self.assertRaisesRegex(gate.RecorderStatusError,'ConnectionRefusedError'):
                gate.require_recorder_idle(path)

    def test_silent_service_timeout_is_reported(self):
        connection=MagicMock();connection.__enter__.return_value=connection
        connection.recv.side_effect=TimeoutError('未响应')
        with patch.object(gate.socket,'socket',return_value=connection):
            with self.assertRaisesRegex(gate.RecorderStatusError,'服务不可用'):gate.require_recorder_idle()

    def test_failure_stops_parent_before_weights_capture_and_can(self):
        profile=runner.ROOT/'config/pi05_checkpoint9999_runtime.json'
        with tempfile.TemporaryDirectory(dir=runner.ROOT/'.offline') as directory:
            root=Path(directory);out=root/'run'
            (root/'.offline/real17999').mkdir(parents=True)
            # 测试独占临时锁与 active_run，不能争用或覆盖其他推理/测试会话。
            with patch.object(runner,'ROOT',root),\
                 patch.object(sys,'argv',['program','--output-dir',str(out),'--profile',str(profile)]),\
                 patch.object(runner,'require_recorder_idle',side_effect=gate.RecorderStatusError('真实服务失联')),\
                 patch.object(runner,'load_policy') as load,patch.object(runner.subprocess,'Popen') as process,\
                 patch('sys.stdout',new_callable=io.StringIO):
                self.assertEqual(runner.main(),1)
            load.assert_not_called();process.assert_not_called()
            result=json.loads((out/'result.json').read_text())
            self.assertEqual(result['error'],'真实服务失联')
            self.assertIsNone(result['controller'])

    def test_can_wrapper_preserves_refused_exception(self):
        import piper_can_session as session
        with patch.object(session,'require_recorder_idle',side_effect=gate.RecorderStatusError('录制中')):
            with self.assertRaisesRegex(session.Refused,'录制中'):session.recorder_idle()


if __name__=='__main__':unittest.main()
