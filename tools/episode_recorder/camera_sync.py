"""按真实 Header 监测因果 RGB 图像组；保留原始时间戳，不解码图像像素。"""

from bisect import bisect_right
from collections import Counter, deque
import math


class HeaderRateStats:
    """Measure each received source clock independently of the training grid."""

    def __init__(self):
        self.frames = 0
        self.first_ns = self.last_ns = None
        self.min_gap_ns = self.max_gap_ns = None

    def observe(self, stamp):
        if type(stamp) is not int or stamp <= 0 or (self.last_ns is not None and stamp <= self.last_ns):
            raise ValueError('帧率统计要求正数、严格递增的真实 Header')
        if self.last_ns is not None:
            gap = stamp - self.last_ns
            self.min_gap_ns = min(self.min_gap_ns, gap) if self.min_gap_ns is not None else gap
            self.max_gap_ns = max(self.max_gap_ns, gap) if self.max_gap_ns is not None else gap
        else:
            self.first_ns = stamp
        self.last_ns = stamp
        self.frames += 1

    def summary(self):
        return {'observed_frames': self.frames, 'first_header_ns': self.first_ns,
                'last_header_ns': self.last_ns,
                'observed_fps': (round((self.frames - 1) * 1e9 / (self.last_ns - self.first_ns), 6)
                                 if self.frames >= 2 else None),
                'min_header_interval_ms': self.min_gap_ns / 1e6 if self.min_gap_ns is not None else None,
                'max_header_interval_ms': self.max_gap_ns / 1e6 if self.max_gap_ns is not None else None}


def header_rate_stats(stamps):
    stats = HeaderRateStats()
    for stamp in stamps:
        stats.observe(stamp)
    return stats.summary()


def rgb_subscription_qos(node, topic, depth=32):
    """Use reliable delivery when all publishers offer it, without incompatibility."""
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    offers = node.get_publishers_info_by_topic(topic)
    reliability = (ReliabilityPolicy.RELIABLE if offers and all(
        info.qos_profile.reliability == ReliabilityPolicy.RELIABLE for info in offers)
        else ReliabilityPolicy.BEST_EFFORT)
    return QoSProfile(depth=depth, reliability=reliability)


def causal_rgb_candidates(indexes, topics, timestamp, limit_ns):
    """Share the converter's causal reference search with the live monitor."""
    references = set()
    for topic in topics:
        times = indexes[topic]
        begin = bisect_right(times, timestamp - limit_ns - 1)
        end = bisect_right(times, timestamp)
        references.update(times[begin:end])
    for reference in sorted(references, reverse=True):
        selection = {topic: bisect_right(indexes[topic], reference) - 1 for topic in topics}
        if any(index < 0 for index in selection.values()):
            continue
        selected = {topic: indexes[topic][index] for topic, index in selection.items()}
        if any(timestamp - stamp > limit_ns for stamp in selected.values()):
            continue
        yield reference, selection, selected


class CameraSyncMonitor:
    """Bounded, single-executor RGB-only early warning, not export approval."""

    def __init__(self, topics, *, max_skew_ms=40, startup_sec=5.0):
        if (not math.isfinite(startup_sec) or not 0.1 <= startup_sec <= 10
                or not math.isfinite(max_skew_ms) or not 0 < max_skew_ms <= 100):
            raise ValueError('相机同步检查窗口须为 0.1～10 秒，偏差阈值须为 0～100 ms 的正数')
        self.topics = tuple(dict.fromkeys(topics))
        self.max_skew_ns = round(max_skew_ms * 1e6)
        self.startup_samples = math.ceil(startup_sec * 10)
        self.buffers = {topic: deque(maxlen=2048) for topic in self.topics}
        self.enabled = len(self.topics) >= 2
        self.subscription_reliability = {}
        self.period_ns = 100_000_000
        self.max_age_ns = 100_000_000
        # Arrival delay does not change the grid or permit future camera Headers.
        self.delivery_grace_ns = 200_000_000
        self.begin(None)

    def begin(self, start_ns):
        """Reset the sampling grid and evidence, retaining pre-roll Headers."""
        self.start_ns = start_ns
        self.next_grid_ns = start_ns
        self.checked = self.rejected = self.input_errors = 0
        self.reasons = Counter()
        self.recent = deque(maxlen=self.startup_samples)
        self.intervals = []
        self.truncated_intervals = 0
        self.last_reference_ns = None
        self.last_checked_ns = None
        self.last_skew_ns = self.max_observed_skew_ns = None
        self.last_reason = ''
        self._open_interval = False
        self.source_header_stats = {topic: HeaderRateStats() for topic in self.topics}

    def observe(self, topic, stamp):
        if topic not in self.buffers:
            return
        values = self.buffers[topic]
        if type(stamp) is not int or stamp <= 0 or (values and stamp <= values[-1]):
            self.input_errors += 1
            self.recent.clear()
            return
        values.append(stamp)
        if self.start_ns is None or stamp >= self.start_ns:
            self.source_header_stats[topic].observe(stamp)

    def advance(self, wall_ns):
        if not self.enabled:
            return
        if self.next_grid_ns is None:
            if not all(self.buffers.values()):
                return
            self.next_grid_ns = max(values[0] for values in self.buffers.values()) + self.max_age_ns
        cutoff = wall_ns - self.delivery_grace_ns
        # Lists support cheap bisect and slicing; buffers never contain pixels.
        indexes = {topic: list(values) for topic, values in self.buffers.items()}
        while self.next_grid_ns <= cutoff:
            timestamp = self.next_grid_ns
            self.next_grid_ns += self.period_ns
            best_skew = None
            accepted = None
            reason = '缺少 100 ms 内的因果图像组'
            for reference, _, selected in causal_rgb_candidates(
                    indexes, self.topics, timestamp, self.max_age_ns):
                skew = max(selected.values()) - min(selected.values())
                best_skew = skew if best_skew is None else min(best_skew, skew)
                if skew >= self.max_skew_ns:
                    reason = 'RGB Header 偏差达到或超过同步阈值'
                    continue
                if self.last_reference_ns is not None and reference <= self.last_reference_ns:
                    reason = 'RGB 图像组重复或参考时刻未前进'
                    continue
                accepted = (reference, skew)
                break
            self.checked += 1
            self.last_checked_ns = timestamp
            self.last_skew_ns = accepted[1] if accepted else best_skew
            if self.last_skew_ns is not None:
                self.max_observed_skew_ns = max(self.max_observed_skew_ns or 0, self.last_skew_ns)
            self.recent.append(accepted is not None)
            if accepted:
                self.last_reference_ns = accepted[0]
                self.last_reason = ''
                self._open_interval = False
                continue
            self.rejected += 1
            self.reasons[reason] += 1
            self.last_reason = reason
            if self._open_interval:
                interval = self.intervals[-1]
            else:
                interval = {'first_unix_ns': timestamp, 'last_unix_ns': timestamp,
                            'rejected_samples': 0, 'reason': reason, 'max_minimum_skew_ms': None}
                self.intervals.append(interval)
                if len(self.intervals) > 256:
                    self.intervals.pop(0)
                    self.truncated_intervals += 1
                self._open_interval = True
            interval['last_unix_ns'] = timestamp
            interval['rejected_samples'] += 1
            if best_skew is not None:
                interval['max_minimum_skew_ms'] = max(
                    interval['max_minimum_skew_ms'] or 0, round(best_skew / 1e6, 3))

    def ready(self):
        return not self.enabled or (len(self.recent) == self.startup_samples and all(self.recent))

    def summary(self):
        def ms(value):
            return round(value / 1e6, 3) if value is not None else None
        return {
            'policy': 'live_causal_rgb_headers_v1', 'scope': 'live_rgb_headers_only',
            'status': ('disabled' if not self.enabled else 'warning' if self.rejected or self.input_errors
                       else 'ok' if self.checked else 'waiting'),
            'topics': list(self.topics), 'fps': 10, 'max_age_ms': 100,
            'subscription_reliability': dict(self.subscription_reliability),
            'source_header_stats': {topic: stats.summary()
                                    for topic, stats in self.source_header_stats.items()},
            'source_fps_policy': 'independent_sources',
            'max_camera_skew_ms': ms(self.max_skew_ns),
            'delivery_grace_ms': ms(self.delivery_grace_ns),
            'checked_samples': self.checked, 'rejected_samples': self.rejected,
            'input_errors': self.input_errors, 'last_reason': self.last_reason,
            'last_skew_ms': ms(self.last_skew_ns),
            'max_observed_skew_ms': ms(self.max_observed_skew_ns),
            'monitored_until_unix_ns': self.last_checked_ns,
            'reasons': dict(self.reasons), 'intervals': [dict(row) for row in self.intervals],
            'truncated_intervals': self.truncated_intervals,
            'note': '实时 RGB Header 预警不授予训练资格；ROS 监测接收与 bag 可能不同，最终以离线审核为准',
        }
