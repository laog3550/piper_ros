"""混合原始帧率到固定训练网格的合成 bag 验证，不提高现场相机帧率。"""

import json

import numpy as np
import pytest
from rosbags.rosbag2 import Writer

import to_lerobot as converter
from completion_validation import validate_completion

BASE = 1_800_000_100_000_000_000
RATES = {'top_rgb': 30, 'left_wrist_rgb': 15, 'right_wrist_rgb': 10}


def mixed_episode(root, name, *, rates=None, delay=False, outage=False, transport_fault=False, camera_offsets=None):
    rates = rates or RATES
    path = root / name
    path.mkdir()
    store = converter.TYPESTORE
    Time = store.types['builtin_interfaces/msg/Time']
    Header = store.types['std_msgs/msg/Header']
    Image = store.types['sensor_msgs/msg/Image']
    Vector = store.types[converter.VECTOR_TYPE]
    topics = {topic: 'sensor_msgs/msg/Image' for topic in converter.CAMERAS.values()}
    topics.update({topic: converter.VECTOR_TYPE for topic in converter.CAN_STATES.values()})
    if transport_fault:
        topics['/piper_direct/left/diagnostics'] = 'std_msgs/msg/String'
    complete = BASE + 3_400_000_000
    metadata = {
        'schema_version': 2, 'state': 'saved', 'mode': 'task', 'episode_id': name,
        'task': '混合帧率合成测试', 'outcome': 'success',
        'started_at_unix_ns': BASE - 1_000_000_000, 'ready_at_unix_ns': BASE,
        'stopped_at_unix_ns': BASE + 4_200_000_000, 'saved_at_unix_ns': BASE + 4_300_000_000,
        'topics': list(topics), 'frame_topics': list(converter.CAMERAS.values()),
        'expected_fps': {converter.CAMERAS[role]: fps for role, fps in rates.items()},
        'task_metadata': {'arm_mode': 'BIMANUAL', 'time_domain': 'unix_ns',
            'language_instruction': '先将物体放入盒中，再翻盖并扣好盒盖',
            'action_space': 'absolute_joint_position_7', 'action_source': 'follower_next_state',
            'action_provenance': 'teleoperation_follower_next_state',
            'calibration_version': 'synthetic-calibration',
            'data_convention_version': 'synthetic-data-convention',
            'normalization_version': 'synthetic-normalization',
            'initial_conditions': {'perturbation_id': 'synthetic-scene'}},
        'annotations': [{'kind': 'task_complete', 'value': 'success',
            'source_topic': converter.CAMERAS['top_rgb'], 'header_stamp_ns': complete,
            'recorded_at_unix_ns': complete + 1},
            {'kind': 'outcome', 'value': 'success', 'annotation_origin': 'save_selection',
             'reviewed_at_unix_ns': BASE + 4_200_000_001}]}
    (path / 'episode.json').write_text(json.dumps(metadata))
    def stamp(ns):
        return Time(ns // 10**9, ns % 10**9)
    events = []
    camera_stamps = {}
    for camera_index, (role, fps) in enumerate(rates.items()):
        topic = converter.CAMERAS[role]
        camera_stamps[topic] = []
        for index in range(4 * fps + 1):
            ns = BASE + round(index * 1e9 / fps) + (camera_offsets or {}).get(role, 0)
            if outage and role == 'left_wrist_rgb' and BASE + 1_400_000_000 <= ns <= BASE + 1_800_000_000:
                continue
            camera_stamps[topic].append(ns)
            message = Image(Header(stamp(ns), role), 480, 640, 'rgb8', 0, 1920,
                            np.full(480 * 640 * 3, 50 + index % 120, dtype=np.uint8))
            received = ns + ((camera_index + 1) * 40_000_000 if delay else 1000)
            events.append((received, topic, message))
    for index in range(211):
        ns = BASE + index * 20_000_000
        for side, topic in converter.CAN_STATES.items():
            message = Vector(Header(stamp(ns), 'can_' + side), f'/piper_direct/{side}/slave_feedback',
                converter.JOINTS, np.array([index / 100 + (1 if side == 'right' else 0)] * 6 + [.02]),
                np.array(converter.CAN_IDS['slave_feedback'], dtype=np.uint32),
                [stamp(ns - gap * 1_000_000) for gap in (3, 2, 1, 0)],
                np.zeros(4, dtype=np.bool_), np.zeros(4, dtype=np.bool_), False, True, True)
            events.append((ns + 1000, topic, message))
    if transport_fault:
        counters = {'overflow': 0, 'publish_errors': 0, 'shutdown_discarded': 0}
        data = {'schema_version': 'piper_direct_can_diagnostics/1', 'stamp_ns': BASE + 2_000_000_000,
                'channel': 'can_left', 'capture_failed': False,
                'streams': {'master_target': dict(counters),
                            'slave_feedback': {**counters, 'overflow': 1}}}
        events.append((BASE + 2_000_000_000, '/piper_direct/left/diagnostics',
                       store.types['std_msgs/msg/String'](json.dumps(data))))
    with Writer(path / 'bag', version=Writer.VERSION_LATEST) as writer:
        connections = {topic: writer.add_connection(topic, msgtype, typestore=store)
                       for topic, msgtype in topics.items()}
        for received, topic, message in sorted(events, key=lambda row: row[0]):
            writer.write(connections[topic], received, store.serialize_cdr(message, topics[topic]))
    return path, metadata, camera_stamps


def read(path):
    return converter.read_episode(path, ['left', 'right'], 10, 100_000_000, 2_000_000,
        input_format='can-vector', max_camera_skew_ns=40_000_000, max_source_skew_ns=40_000_000,
        action_source='follower_next_state', purpose='complete_task', gripper_space='raw')


def select(meta, frames):
    label, reasons = converter.complete_task_label(meta)
    assert not reasons
    return converter.select_complete_task_frames(meta, frames, label, ['left', 'right'], 'can-vector')


@pytest.mark.parametrize('rates', [RATES, {'top_rgb': 15, 'left_wrist_rgb': 10, 'right_wrist_rgb': 15}])
def test_independent_source_rates_export_real_causal_10hz_task(tmp_path, rates):
    path, original, stamps = mixed_episode(tmp_path, 'episode', rates=rates)
    before = converter.source_digest(path)
    meta, frames = read(path)
    selected, coverage = select(meta, frames)
    assert len(selected) >= 31 and coverage['window_count'] >= 16
    assert meta['_quality']['resample_fps'] == 10
    assert not meta['_quality']['rejected_frames']
    assert {t: row['observed_fps'] for t, row in meta['_quality']['camera_header_stats'].items()} == {
        converter.CAMERAS[role]: fps for role, fps in rates.items()}
    assert all(b['__target_timestamp_ns__'] - a['__target_timestamp_ns__'] == 100_000_000
               for a, b in zip(frames, frames[1:]))
    for frame in frames:
        grid = frame['__target_timestamp_ns__']
        reference = frame['__alignment__']['reference_timestamp_ns']
        assert reference <= grid
        assert all(0 <= grid - value <= 100_000_000 for value in frame['__source_header_ns__'].values())
        for topic in stamps:
            assert frame['__source_header_ns__'][topic] in stamps[topic]
        for index, side in enumerate(('left', 'right')):
            ns = frame['__source_header_ns__'][converter.CAN_STATES[side]]
            future = frame['__action_source_header_ns__'][converter.CAN_STATES[side]]
            assert future > ns
            assert frame['observation.state'][7 * index] == pytest.approx((ns - BASE) / 20_000_000 / 100 + index)
            assert frame['action'][7 * index] == pytest.approx((future - BASE) / 20_000_000 / 100 + index)
    assert converter.source_digest(path) == before
    marker = original['annotations'][0]
    proof = validate_completion(path, {**original, 'state': 'stopped'}, marker['source_topic'],
        marker['header_stamp_ns'], exact_ns=marker['header_stamp_ns'], max_camera_skew_ms=40,
        max_source_skew_ms=40, deserialize=converter.TYPESTORE.deserialize_cdr)
    assert proof['contiguous_frames'] == coverage['annotated_frames']


def test_receive_delay_does_not_replace_image_headers(tmp_path):
    path, _, _ = mixed_episode(tmp_path, 'ordinary')
    delayed, _, _ = mixed_episode(tmp_path, 'delayed', delay=True)
    _, frames = read(path)
    _, delayed_frames = read(delayed)
    assert [f['__source_header_ns__'] for f in frames] == [f['__source_header_ns__'] for f in delayed_frames]
    assert all(np.array_equal(a['action'], b['action']) for a, b in zip(frames, delayed_frames))


def test_exact_40ms_candidate_uses_earlier_strictly_valid_real_bundle(tmp_path):
    path, _, _ = mixed_episode(tmp_path, 'strict_boundary',
        rates={'top_rgb':30,'left_wrist_rgb':15,'right_wrist_rgb':30},
        camera_offsets={'left_wrist_rgb':-6_666_667})
    meta, frames = read(path)
    selected, coverage = select(meta, frames)
    frame = next(f for f in selected if f['__target_timestamp_ns__']==BASE+100_000_000)
    assert frame['__alignment__']['reference_timestamp_ns']==BASE+66_666_667
    assert meta['_quality']['max_selected_camera_skew_ns']<40_000_000
    assert meta['_quality']['max_selected_source_skew_ns']<40_000_000
    assert coverage['window_count']>=16


def test_mixed_rates_do_not_stitch_across_an_image_outage(tmp_path):
    path, _, _ = mixed_episode(tmp_path, 'outage', outage=True)
    meta, frames = read(path)
    assert len(meta['_quality']['segments']) >= 2
    assert meta['_quality']['rejected_frames']
    with pytest.raises(ValueError, match='完整任务|连续'):
        select(meta, frames)


def test_mixed_rates_still_reject_can_transport_loss(tmp_path):
    path, _, _ = mixed_episode(tmp_path, 'can_fault', transport_fault=True)
    with pytest.raises(ValueError, match='拒绝不完整来源'):
        read(path)


def test_bag_inspection_reports_each_configured_and_received_rate(tmp_path):
    from test_recorder_annotations import load_recorder_module
    recorder = load_recorder_module()
    path, metadata, _ = mixed_episode(tmp_path, 'inspection')
    report = recorder.inspect_bag(path / 'bag', metadata['topics'], metadata['frame_topics'],
                                  metadata['expected_fps'])
    for role, fps in RATES.items():
        row = report['frame_stats_by_header_stamp'][converter.CAMERAS[role]]
        assert row['configured_fps'] == fps
        assert row['observed_fps'] == pytest.approx(fps)
        assert row['estimated_missing_frames'] == 0
