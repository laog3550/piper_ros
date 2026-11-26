"""验证真实 Header 因果选组、启动窗口、录制中失步和恢复后的异常留痕。"""

from copy import deepcopy
from types import SimpleNamespace

import pytest

from camera_sync import CameraSyncMonitor, causal_rgb_candidates, rgb_subscription_qos, header_rate_stats

BASE = 1_800_000_000_000_000_000
TOPICS = ('top', 'left', 'right')


def feed(monitor, first, last, phases=(0, 5, 10), missing=()):
    for frame in range(first, last):
        moment = BASE + round(frame * 1e9 / 15)
        for topic, phase in zip(TOPICS, phases):
            if topic not in missing:
                monitor.observe(topic, moment + phase * 1_000_000)
        monitor.advance(moment + 15_000_000)


def test_equal_fps_with_bad_phases_cannot_establish_readiness():
    monitor = CameraSyncMonitor(TOPICS, startup_sec=.5)
    feed(monitor, 0, 30, phases=(0, 22, 44))
    assert not monitor.ready()
    report = monitor.summary()
    assert report['rejected_samples'] > 0
    assert report['max_observed_skew_ms'] > 40
    assert '同步阈值' in report['last_reason']


def test_coherent_headers_need_a_complete_startup_window():
    monitor = CameraSyncMonitor(TOPICS, startup_sec=.5)
    feed(monitor, 0, 6)
    assert not monitor.ready()
    feed(monitor, 6, 18)
    assert monitor.ready()
    report = monitor.summary()
    assert report['rejected_samples'] == 0
    assert report['max_observed_skew_ms'] < 40


def test_candidate_search_never_uses_future_or_overage_images():
    indexes = {'top': [100, 200, 300], 'left': [110, 210, 310], 'right': [120, 220, 320]}
    rows = list(causal_rgb_candidates(indexes, TOPICS, 215, 100))
    assert rows
    for reference, _, selected in rows:
        assert max(selected.values()) == reference <= 215
        assert all(0 <= 215 - stamp <= 100 for stamp in selected.values())


def test_late_delivery_has_grace_but_does_not_retime_the_images():
    monitor = CameraSyncMonitor(TOPICS, startup_sec=.1)
    monitor.begin(BASE)
    monitor.advance(BASE + 150_000_000)
    assert monitor.checked == 0
    for topic in TOPICS:
        monitor.observe(topic, BASE)
        monitor.observe(topic, BASE + 100_000_000)
    monitor.advance(BASE + 200_000_000)
    assert monitor.checked == 1 and monitor.rejected == 0
    assert monitor.last_reference_ns == BASE


def test_recording_outage_is_retained_after_recovery_without_mutating_old_summary():
    monitor = CameraSyncMonitor(TOPICS, startup_sec=.5)
    feed(monitor, 0, 18)
    assert monitor.ready()
    startup = deepcopy(monitor.summary())
    monitor.begin(BASE + 1_200_000_000)
    feed(monitor, 18, 30, missing=('right',))
    failed = monitor.summary()
    assert failed['rejected_samples'] > 0
    assert failed['intervals'][0]['first_unix_ns'] >= BASE + 1_200_000_000
    feed(monitor, 30, 60)
    recovered = monitor.summary()
    assert monitor.ready() and recovered['status'] == 'warning'
    assert not recovered['last_reason']
    assert recovered['intervals'] and recovered['rejected_samples'] >= failed['rejected_samples']
    assert startup['rejected_samples'] == 0


def test_repeated_header_is_an_input_fault_and_cannot_count_as_new_capture():
    monitor = CameraSyncMonitor(TOPICS, startup_sec=.5)
    feed(monitor, 0, 18)
    monitor.observe('right', monitor.buffers['right'][-1])
    assert monitor.input_errors == 1 and not monitor.ready()
    assert monitor.summary()['status'] == 'warning'


def test_exact_threshold_is_rejected_for_complete_task_sync():
    monitor = CameraSyncMonitor(TOPICS, startup_sec=.1)
    monitor.begin(BASE + 100_000_000)
    for topic, stamp in zip(TOPICS, (BASE + 60_000_000, BASE + 80_000_000, BASE + 100_000_000)):
        monitor.observe(topic, stamp)
    monitor.advance(BASE + 300_000_000)
    assert monitor.rejected == 1
    assert monitor.summary()['last_skew_ms'] == 40


def test_many_short_faults_keep_bounded_intervals_and_complete_counts():
    monitor = CameraSyncMonitor(TOPICS, startup_sec=.1)
    monitor.begin(BASE)
    for index in range(600):
        stamp = BASE + index * 100_000_000
        if index % 2 == 0:
            for topic in TOPICS:
                monitor.observe(topic, stamp)
        monitor.advance(stamp + 200_000_000)
    report = monitor.summary()
    assert report['checked_samples'] == 600 and report['rejected_samples'] == 300
    assert len(report['intervals']) == 256 and report['truncated_intervals'] == 44


@pytest.mark.parametrize('window', [float('nan'), 0, -1, 20])
def test_invalid_startup_window_is_rejected(window):
    with pytest.raises(ValueError):
        CameraSyncMonitor(TOPICS, startup_sec=window)


@pytest.mark.parametrize('offered,expected', [
    (['RELIABLE'], 'RELIABLE'), (['RELIABLE', 'RELIABLE'], 'RELIABLE'),
    (['BEST_EFFORT'], 'BEST_EFFORT'), (['RELIABLE', 'BEST_EFFORT'], 'BEST_EFFORT'),
    ([], 'BEST_EFFORT')])
def test_monitor_uses_best_compatible_delivery(offered, expected):
    qos = pytest.importorskip('rclpy.qos')
    node = SimpleNamespace(get_publishers_info_by_topic=lambda topic: [
        SimpleNamespace(qos_profile=SimpleNamespace(reliability=getattr(qos.ReliabilityPolicy, name)))
        for name in offered])
    profile = rgb_subscription_qos(node, 'image')
    assert profile.reliability == getattr(qos.ReliabilityPolicy, expected)
    assert profile.depth == 32


@pytest.mark.parametrize('fps', [10, 15, 30])
def test_header_rate_statistics_measure_source_cadence(fps):
    stamps = [BASE + round(i * 1e9 / fps) for i in range(fps + 1)]
    report = header_rate_stats(stamps)
    assert report['observed_frames'] == fps + 1
    assert report['observed_fps'] == pytest.approx(fps)
    assert report['max_header_interval_ms'] == pytest.approx(1000 / fps)


def test_mixed_source_rates_keep_a_single_10hz_monitor_grid():
    monitor = CameraSyncMonitor(TOPICS, startup_sec=.5)
    monitor.begin(BASE)
    rates = dict(zip(TOPICS, (30, 15, 10)))
    for stamp, topic in sorted((BASE + round(i * 1e9 / fps), topic)
                              for topic, fps in rates.items() for i in range(4 * fps + 1)):
        monitor.observe(topic, stamp)
        monitor.advance(stamp)
    monitor.advance(BASE + 4_200_000_000)
    report = monitor.summary()
    assert monitor.ready() and report['rejected_samples'] == 0
    assert report['fps'] == 10 and report['checked_samples'] == 41
    assert {t: row['observed_fps'] for t, row in report['source_header_stats'].items()} == rates
    before = deepcopy(report)
    monitor.begin(BASE + 4_000_000_001)
    assert all(row['observed_frames'] == 0 for row in monitor.summary()['source_header_stats'].values())
    assert before['source_header_stats']['top']['observed_frames'] == 121
