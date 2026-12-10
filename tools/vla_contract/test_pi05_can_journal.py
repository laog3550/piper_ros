"""验证 CAN 日志后台写入、FIFO、失败传播与有限收尾。"""
import json
from pathlib import Path
import tempfile
import threading
import unittest
from unittest.mock import patch

from pi05_can_journal import CanFrameJournal


class BlockingStream:
    def __init__(self, stream, fail=False):
        self.stream = stream
        self.started = threading.Event()
        self.release = threading.Event()
        self.ident = None
        self.fail = fail

    def write(self, text):
        self.ident = threading.get_ident()
        self.started.set()
        if not self.release.wait(2.):
            raise OSError('测试写盘等待超时')
        if self.fail:
            raise OSError('模拟磁盘故障')
        return self.stream.write(text)

    def flush(self):return self.stream.flush()
    def fileno(self):return self.stream.fileno()
    def close(self):return self.stream.close()


class CanJournalTests(unittest.TestCase):
    def test_fifo_is_complete_and_durable_after_close(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'frames.jsonl'
            journal = CanFrameJournal(path)
            for index in range(2000):
                journal.append({'direction': 'rx', 'id': 0x2A5, 'sequence': index, '说明': '反馈'})
            result = journal.close()
            self.assertIsNone(result['error'])
            self.assertTrue(result['writer_finished'])
            self.assertEqual(result['submitted_events'], 2000)
            self.assertEqual(result['durable_events'], 2000)
            self.assertEqual(result['failed_events'], 0)
            rows = [json.loads(line) for line in path.read_text().splitlines()]
            self.assertEqual([row['sequence'] for row in rows], list(range(2000)))
            with self.assertRaisesRegex(RuntimeError, '已关闭'):journal.append({})

    def test_slow_disk_never_blocks_append_and_full_queue_is_reported(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'frames.jsonl'
            stream = BlockingStream(path.open('x'))
            with patch('pi05_can_journal.Path.open', return_value=stream):
                journal = CanFrameJournal(path, capacity=1)
            try:
                journal.append({'sequence': 0})
                self.assertTrue(stream.started.wait(1.))
                # 写盘仍被阻塞时，控制线程可以完成下一次入队。
                journal.append({'sequence': 1})
                self.assertFalse(stream.release.is_set())
                self.assertNotEqual(stream.ident, threading.get_ident())
                with self.assertRaisesRegex(RuntimeError, '队列已满'):journal.append({'sequence': 2})
            finally:
                stream.release.set()
                result = journal.close()
            self.assertEqual(result['failed_events'], 1)
            self.assertEqual(result['durable_events'], 2)
            self.assertIn('队列已满', result['error'])
            self.assertEqual([json.loads(line)['sequence'] for line in path.read_text().splitlines()], [0, 1])

    def test_writer_error_propagates_to_next_control_operation(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'frames.jsonl'
            stream = BlockingStream(path.open('x'), fail=True)
            with patch('pi05_can_journal.Path.open', return_value=stream):journal = CanFrameJournal(path)
            journal.append({'id': 0x2A5})
            stream.release.set()
            journal.thread.join(1.)
            with self.assertRaisesRegex(RuntimeError, '模拟磁盘故障'):journal.check()
            with self.assertRaisesRegex(RuntimeError, '模拟磁盘故障'):journal.append({})
            result = journal.close()
            self.assertEqual(result['written_events'], 0)
            self.assertEqual(result['durable_events'], 0)
            self.assertIn('模拟磁盘故障', result['error'])

    def test_close_timeout_reports_unfinished_writer_without_waiting_for_disk(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'frames.jsonl'
            stream = BlockingStream(path.open('x'))
            with patch('pi05_can_journal.Path.open', return_value=stream):journal = CanFrameJournal(path)
            try:
                journal.append({'id': 0x2A5})
                self.assertTrue(stream.started.wait(1.))
                result = journal.close(timeout=.01)
                self.assertFalse(result['writer_finished'])
                self.assertEqual(result['durable_events'], 0)
            finally:
                stream.release.set()
                result = journal.close()
            self.assertTrue(result['writer_finished'])
            self.assertEqual(result['durable_events'], 1)

    def test_fsync_failure_is_not_reported_as_durable_success(self):
        with tempfile.TemporaryDirectory() as directory, \
                patch('pi05_can_journal.os.fsync', side_effect=OSError('模拟同步失败')):
            journal = CanFrameJournal(Path(directory)/'frames.jsonl')
            journal.append({'id': 0x2A5})
            result = journal.close()
            self.assertTrue(result['writer_finished'])
            self.assertEqual(result['written_events'], 1)
            self.assertEqual(result['durable_events'], 0)
            self.assertIn('模拟同步失败', result['error'])


if __name__ == '__main__':unittest.main()
