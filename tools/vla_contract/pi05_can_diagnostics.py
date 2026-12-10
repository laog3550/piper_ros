"""CAN 来源年龄、接收调用及处理间隔诊断；不改变时效门禁。"""
from collections import deque
import math


class CanReceiveDiagnostics:
    def __init__(self, port):
        self.port = port
        self.last_receive_end = None
        self.last_processing = None
        self.last_clock_pair = None
        self.sources = {}
        self.frames = 0
        self.maxima = {}
        self.recent = deque(maxlen=32)
        self.slow = deque(maxlen=16)
        self.last_rejected = None
        self.last_poll = None

    def poll(self, started, finished, wall):
        gap = None if self.last_receive_end is None else max(0., started-self.last_receive_end)*1000
        self.last_receive_end = finished
        self.last_poll = {'receive_started_monotonic_ns': round(started*1e9),
                          'received_monotonic_ns': round(finished*1e9),
                          'received_wall_timestamp_ns': round(wall*1e9),
                          'poll_gap_ms': gap, 'recv_call_ms': (finished-started)*1000}
        for key in ('poll_gap_ms', 'recv_call_ms'):
            if self.last_poll[key] is not None:
                self.maxima[key] = max(self.maxima.get(key, 0.), self.last_poll[key])
        return self.last_poll

    def record(self, frame, now, wall, *, receive=None):
        stamp = float(frame.timestamp)
        valid_stamp = math.isfinite(stamp)
        age = wall-stamp if valid_stamp else None
        previous = self.sources.get(frame.arbitration_id)
        step = None
        if self.last_clock_pair is not None:
            old_mono, old_wall = self.last_clock_pair
            step = ((wall-old_wall)-(now-old_mono))*1000
        event = {'port': self.port, 'processed_monotonic_ns': round(now*1e9),
                 'processed_wall_timestamp_ns': round(wall*1e9),
                 'source_timestamp_ns': round(stamp*1e9) if valid_stamp else None,
                 'source_age_ms': None if age is None else age*1000,
                 'processing_gap_ms': None if self.last_processing is None else (now-self.last_processing)*1000,
                 'source_gap_ms': None if previous is None or not valid_stamp else (stamp-previous)*1000,
                 'wall_clock_step_ms': step, 'receive_timing_available': receive is not None,
                 'age_valid': age is not None and -.005 <= age <= .08}
        if receive is not None:
            event.update(receive)
            event['receive_age_ms'] = None if age is None else (receive['received_wall_timestamp_ns']/1e9-stamp)*1000
            event['receive_to_process_ms'] = (round(now*1e9)-receive['received_monotonic_ns'])/1e6
        self.frames += 1
        self.last_processing = now
        self.last_clock_pair = (now, wall)
        if valid_stamp:
            self.sources[frame.arbitration_id] = stamp
        for key in ('source_age_ms', 'processing_gap_ms', 'receive_age_ms', 'receive_to_process_ms'):
            value = event.get(key)
            if value is not None:
                self.maxima[key] = max(self.maxima.get(key, 0.), value)
        if step is not None:
            self.maxima['abs_wall_clock_step_ms'] = max(self.maxima.get('abs_wall_clock_step_ms', 0.), abs(step))
        event.update(id=frame.arbitration_id, data=bytes(frame.data).hex(), error=frame.is_error_frame,
                     extended=frame.is_extended_id, remote=frame.is_remote_frame)
        self.recent.append(event)
        if (not event['age_valid'] or (event['source_age_ms'] or 0.) >= 40.
                or (event.get('poll_gap_ms') or 0.) >= 20. or (event.get('recv_call_ms') or 0.) >= 20.
                or (event.get('receive_to_process_ms') or 0.) >= 20.):
            self.slow.append(event)
        if not event['age_valid']:
            self.last_rejected = event
        return event

    def snapshot(self):
        return {'port': self.port, 'received_frames': self.frames, 'max_ms': dict(self.maxima),
                'last_poll': self.last_poll, 'last_rejected_frame': self.last_rejected,
                'recent_frames': list(self.recent), 'slow_frames': list(self.slow),
                '说明': '来源时间是 SocketCAN 帧时间戳；年龄包含排队与调度延迟，不能单独解释为总线传输时间。'}
