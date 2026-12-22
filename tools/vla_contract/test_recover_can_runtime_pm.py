"""离线验证单路运行时恢复的失败清理、范围限制和纯接收路径。"""
from contextlib import ExitStack
import fcntl
from pathlib import Path
import socket
import struct
import tempfile
import unittest
from unittest.mock import MagicMock, patch

import recover_can_runtime_pm as recovery


SNAPSHOT = {'usb_path': '/sys/bus/usb/devices/1-4',
            'device_path': '/sys/bus/usb/devices/1-4/1-4:1.0',
            'usb_port': '1-4:1.0', 'interface': 'can_right',
            'serial': '004C003B5443570F20393433',
            'power_control': 'on', 'autosuspend_delay_ms': '2000'}


class FakeOperations(recovery.Operations):
    def __init__(self, fail_suspend=False, identity_error=False):
        super().__init__()
        self.driver_bound = True
        self.fail_suspend = fail_suspend
        self.identity_error = identity_error

    def verify(self, snapshot):
        if self.identity_error:
            raise RuntimeError('序列号改变')

    def bound(self, snapshot):
        return self.driver_bound

    def write(self, path, value):
        self.steps.append({'write': str(path), 'value': value})
        if Path(path).name == 'unbind':
            self.driver_bound = False
        if Path(path).name == 'bind':
            self.driver_bound = True

    def ip(self, *args):
        self.steps.append({'ip': list(args)})

    def wait(self, path, expected):
        self.steps.append({'observed': str(path), 'value': expected})
        if expected == 'suspended' and self.fail_suspend:
            raise RuntimeError('挂起超时')


class RuntimeRecoveryTests(unittest.TestCase):
    @patch.object(recovery.time, 'sleep')
    def test_success_only_changes_one_interface_and_its_power_policy(self, sleep):
        ops = FakeOperations()
        result = recovery.suspend_resume(SNAPSHOT, ops)
        self.assertTrue(result['suspend_observed'])
        self.assertTrue(result['resume_observed'])
        self.assertEqual(result['errors'], [])
        self.assertTrue(ops.driver_bound)
        for step in ops.steps:
            if 'ip' in step:
                self.assertEqual(step['ip'][0], 'can_right')
            if 'write' in step:
                self.assertTrue(step['write'].startswith(SNAPSHOT['usb_path'] + '/power/')
                                or step['write'] in (str(recovery.DRIVER / 'unbind'),
                                                     str(recovery.DRIVER / 'bind')))
        self.assertEqual(ops.steps[-1], {'write': SNAPSHOT['usb_path'] + '/power/control', 'value': 'on'})

    def test_suspend_timeout_restores_binding_and_original_settings(self):
        ops = FakeOperations(fail_suspend=True)
        result = recovery.suspend_resume(SNAPSHOT, ops)
        self.assertFalse(result['suspend_observed'])
        self.assertFalse(result['resume_observed'])
        self.assertTrue(result['errors'])
        self.assertTrue(ops.driver_bound)
        self.assertIn({'write': SNAPSHOT['usb_path'] + '/power/autosuspend_delay_ms', 'value': '2000'}, ops.steps)
        self.assertIn({'ip': ['can_right', 'up']}, ops.steps)
        self.assertEqual(sum(s.get('value') == 'auto' for s in ops.steps), 1)

    def test_identity_failure_performs_no_mutation(self):
        ops = FakeOperations(identity_error=True)
        result = recovery.suspend_resume(SNAPSHOT, ops)
        self.assertTrue(result['errors'])
        self.assertEqual(ops.steps, [])

    def test_busy_control_lock_prevents_recovery(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'writer.lock'
            with path.open('a') as owner, ExitStack() as stack:
                fcntl.flock(owner, fcntl.LOCK_EX | fcntl.LOCK_NB)
                with self.assertRaises(BlockingIOError):
                    recovery.take_lock(path, stack)

    def test_passive_receive_does_not_send(self):
        receiver = MagicMock()
        receiver.__enter__.return_value = receiver
        receiver.recv.return_value = struct.pack('=IB3x8s', 0x2A5, 8, b'\0' * 8)
        with patch.object(recovery.socket, 'socket', return_value=receiver), \
                patch.object(recovery.time, 'monotonic', side_effect=(0, 0, .02)):
            result = recovery.receive('can_right', .01)
        self.assertEqual(result['received_frames'], 1)
        self.assertEqual(result['ids'], {'0x2A5': 1})
        receiver.send.assert_not_called()
        receiver.sendto.assert_not_called()
        receiver.bind.assert_called_once_with(('can_right',))


if __name__ == '__main__':
    unittest.main()
