"""使用模拟 CAN 与时钟验证延迟归因字段及原有时效拒绝。"""
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import can

from execute_pi05_timed import ControlledArm
from piper_can_session import Session, GripperSession, Refused
from pi05_can_journal import CanFrameJournal
from pi05_can_diagnostics import CanReceiveDiagnostics
from pi05_control_diagnostics import ControlTiming


class Clock:
    def __init__(self):self.now = 10.;self.wall = 100.
    def monotonic(self):return self.now
    def time(self):return self.wall
    def advance(self, seconds):self.now += seconds;self.wall += seconds


def message(stamp, cid=0x700, **kwargs):
    return can.Message(arbitration_id=cid, data=bytes(8), timestamp=stamp, is_extended_id=False, **kwargs)


class ReceiveDiagnosticsTests(unittest.TestCase):
    def test_stale_frame_retains_payload_and_poll_gap_without_refreshing_feedback(self):
        clock = Clock()
        frames = iter([message(99.995), message(100.), message(100.082)])
        bus = SimpleNamespace(recv=lambda **_: next(frames))
        with tempfile.TemporaryDirectory() as directory, patch('piper_can_session.can.Bus', return_value=bus), \
                patch('piper_can_session.time', clock):
            session = Session('can_left', Path(directory))
            try:
                self.assertTrue(session.receive())
                source = session.last_frame_source_monotonic
                clock.advance(.083)
                with self.assertRaisesRegex(Refused, '0.083s.*can_left.*0x700'):session.receive()
                self.assertEqual(session.last_frame_source_monotonic, source)
                report = session.diagnostics()
                rejected = report['last_rejected_frame']
                self.assertEqual(rejected['id'], 0x700)
                self.assertEqual(rejected['data'], '00'*8)
                self.assertAlmostEqual(rejected['source_age_ms'], 83.)
                self.assertAlmostEqual(rejected['poll_gap_ms'], 83.)
                self.assertEqual(rejected['recv_call_ms'], 0.)
                self.assertEqual(rejected['receive_to_process_ms'], 0.)
                self.assertEqual(report['received_frames'], 2)
            finally:session.log.close()
            rows = [json.loads(line) for line in (Path(directory)/'frames.jsonl').read_text().splitlines()]
            self.assertEqual(len(rows), 2)
            self.assertFalse(rows[-1]['age_valid'])
            self.assertIn('processed_monotonic_ns', rows[-1])

    def test_recv_time_and_processing_time_are_distinguished(self):
        clock = Clock()
        def receive(**_):
            clock.advance(.012)
            return message(clock.wall-.005)
        with tempfile.TemporaryDirectory() as directory, \
                patch('piper_can_session.can.Bus', return_value=SimpleNamespace(recv=receive)), \
                patch('piper_can_session.time', clock):
            session = Session('can_right', Path(directory))
            original = session.process
            def delayed(frame):clock.advance(.03);return original(frame)
            session.process = delayed
            try:
                self.assertTrue(session.receive())
                event = session.diagnostics()['recent_frames'][-1]
                self.assertAlmostEqual(event['recv_call_ms'], 12.)
                self.assertAlmostEqual(event['receive_age_ms'], 5.)
                self.assertAlmostEqual(event['source_age_ms'], 35.)
                self.assertAlmostEqual(event['receive_to_process_ms'], 30.)
            finally:session.log.close()

    def test_future_and_nonfinite_timestamps_remain_rejected(self):
        for stamp in (100.006, float('nan'), float('inf')):
            with self.subTest(stamp=stamp), tempfile.TemporaryDirectory() as directory, \
                    patch('piper_can_session.can.Bus'), patch('piper_can_session.time', Clock()):
                session = Session('can_left', Path(directory))
                try:
                    with self.assertRaisesRegex(Refused, '原始 CAN 帧时间无效或过期'):session.process(message(stamp))
                    row = session.diagnostics()['last_rejected_frame']
                    self.assertFalse(row['age_valid'])
                    json.dumps(row, allow_nan=False)
                finally:session.log.close()

    def test_wall_clock_step_and_source_interarrival_are_recorded_separately(self):
        diag = CanReceiveDiagnostics('can_left')
        diag.record(message(99.99), 10., 100.)
        event = diag.record(message(100.), 10.01, 100.11)
        self.assertAlmostEqual(event['wall_clock_step_ms'], 100.)
        self.assertAlmostEqual(event['source_gap_ms'], 10.)
        self.assertAlmostEqual(event['processing_gap_ms'], 10.)
        self.assertFalse(event['age_valid'])

    def test_history_is_bounded_and_direct_process_does_not_invent_recv_timing(self):
        diag = CanReceiveDiagnostics('can_left')
        for index in range(100):diag.record(message(100.+index*.001), 10.+index*.001, 100.01+index*.001)
        report = diag.snapshot()
        self.assertEqual(report['received_frames'], 100)
        self.assertEqual(len(report['recent_frames']), 32)
        self.assertFalse(report['recent_frames'][-1]['receive_timing_available'])
        self.assertNotIn('receive_to_process_ms', report['recent_frames'][-1])

    def test_timed_arm_uses_async_log_and_records_rejected_frame_on_close(self):
        with tempfile.TemporaryDirectory() as directory, patch('piper_can_session.can.Bus'), \
                patch('piper_can_session.time', Clock()):
            arm = ControlledArm('can_left', Path(directory))
            self.assertIsInstance(arm.log, CanFrameJournal)
            try:
                with self.assertRaisesRegex(Refused, '0.083s'):arm.process(message(99.917))
            finally:result = arm.log.close()
            self.assertEqual(result['durable_events'], 1)
            row = json.loads((Path(directory)/'frames.jsonl').read_text())
            self.assertFalse(row['age_valid'])
            self.assertEqual(row['port'], 'can_left')

    def test_error_frames_and_other_command_sources_are_still_rejected(self):
        with tempfile.TemporaryDirectory() as directory, patch('piper_can_session.can.Bus'), \
                patch('piper_can_session.time', Clock()):
            session = Session('can_left', Path(directory))
            try:
                with self.assertRaisesRegex(Refused, 'CAN 错误帧'):session.process(message(100., is_error_frame=True))
                with self.assertRaisesRegex(Refused, '其他指令源'):session.process(message(100., cid=0x151))
                self.assertEqual(session.errors, 1)
            finally:session.log.close()

    def test_send_duration_is_preserved_with_the_transmitted_payload(self):
        clock = Clock()
        def send(*_, **__):clock.advance(.012)
        with tempfile.TemporaryDirectory() as directory, \
                patch('piper_can_session.can.Bus', return_value=SimpleNamespace(send=send)), \
                patch('piper_can_session.time', clock):
            session = Session('can_left', Path(directory))
            try:
                session.send(0x159, bytes.fromhex('0000000003e80100'))
                self.assertAlmostEqual(session.diagnostics()['max_send_call_ms'], 12.)
            finally:session.log.close()
            event = json.loads((Path(directory)/'frames.jsonl').read_text())
            self.assertEqual(event['data'], '0000000003e80100')
            self.assertAlmostEqual(event['send_call_ms'], 12.)

    def test_log_creation_failure_closes_the_bus_before_session_is_returned(self):
        with tempfile.TemporaryDirectory() as directory, patch('piper_can_session.can.Bus') as bus, \
                patch('piper_can_session.CanFrameJournal', side_effect=OSError('无法创建日志')):
            with self.assertRaisesRegex(OSError, '无法创建日志'):ControlledArm('can_left', Path(directory))
            bus.return_value.shutdown.assert_called_once_with()

    def test_async_log_failure_is_checked_before_sending_another_target(self):
        with tempfile.TemporaryDirectory() as directory, patch('piper_can_session.can.Bus') as bus:
            arm = ControlledArm('can_left', Path(directory))
            try:
                arm.log.error = '模拟后台日志故障'
                with self.assertRaisesRegex(Refused, '模拟后台日志故障'):arm.target({joint:0. for joint in range(1,7)})
                bus.return_value.send.assert_not_called()
            finally:arm.log.close()


class ControlTimingTests(unittest.TestCase):
    def test_failure_keeps_active_phase_and_incomplete_cycle_duration(self):
        clock = Clock();timing = ControlTiming(clock)
        timing.mark('preparing');clock.advance(1.)
        timing.begin_cycle();clock.advance(.002);timing.mark('can_send')
        clock.advance(.003);timing.mark('feedback_pump');clock.advance(.083)
        report = timing.snapshot()
        self.assertEqual(report['active_phase'], 'feedback_pump')
        self.assertAlmostEqual(report['active_phase_elapsed_ms'], 83.)
        self.assertAlmostEqual(report['cycle_elapsed_ms'], 88.)
        self.assertAlmostEqual(report['current_cycle_ms']['can_send'], 3.)
        self.assertAlmostEqual(report['completed_phases']['request_read']['max_ms'], 2.)

    def test_final_feedback_and_cleanup_do_not_inflate_motion_cycle_maximum(self):
        clock = Clock();timing = ControlTiming(clock)
        timing.begin_cycle();clock.advance(.02);timing.begin_cycle();clock.advance(.021)
        timing.end_cycle();timing.mark('final_feedback');clock.advance(.2)
        report = timing.snapshot()
        self.assertIsNone(report['cycle_elapsed_ms'])
        self.assertAlmostEqual(report['max_cycle_elapsed_ms'], 21.)
        self.assertAlmostEqual(report['active_phase_elapsed_ms'], 200.)


if __name__ == '__main__':unittest.main()
