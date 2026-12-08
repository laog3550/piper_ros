"""验证异步控制轨迹可在缺少最终汇总时读回，并拒绝中途损坏。"""
from pathlib import Path
import tempfile
import unittest
from pi05_trajectory_journal import TrajectoryJournal,read_journal


class JournalTests(unittest.TestCase):
    def test_all_cycles_are_written_in_order_and_fsynced(self):
        with tempfile.TemporaryDirectory() as d:
            path=Path(d)/'trajectory.jsonl';journal=TrajectoryJournal(path)
            for i in range(500):journal.append({'cycle':i,'gripper_command':[{'position_m':i/100000}]})
            result=journal.close();self.assertIsNone(result['error']);self.assertTrue(result['writer_finished'])
            self.assertEqual(result['durable_cycles'],500)
            rows,tail=read_journal(path)
            self.assertFalse(tail);self.assertEqual([r['cycle'] for r in rows],list(range(500)))
            with self.assertRaises(RuntimeError):journal.append({})

    def test_torn_tail_is_reported_but_middle_corruption_is_not_hidden(self):
        with tempfile.TemporaryDirectory() as d:
            path=Path(d)/'trajectory.jsonl';path.write_bytes(b'{"cycle":1}\n{"cy')
            self.assertEqual(read_journal(path),([{'cycle':1}],True))
            path.write_bytes(b'{"cycle":1}\nbroken\n{"cycle":3}\n')
            with self.assertRaises(ValueError):read_journal(path)


if __name__=='__main__':unittest.main()
