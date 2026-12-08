"""用真实 rosbag/LeRobot 验证从臂实测力矩标签、反馈观测和兼容性。"""
import json
from types import SimpleNamespace

import numpy as np
import pytest

import to_lerobot as converter
from collection_contract import ARM_TOPICS, complete_task_metadata, control_spec
from test_recorder_annotations import load_recorder_module
from test_to_lerobot import vector_fixture


def effort_fixture(root, name='episode_000001', *, corrupt=None, declared=True, action_source='master_target', complete=False,
                   period_ns=100_000_000, effort_action_source="follower_next_state"):
    def transform(topic, index, message):
        if topic.startswith('/piper_vector/'):
            message.position[6] = .02 + index * .001
        elif topic.startswith('/piper_direct/'):
            kind = topic.rsplit('/', 1)[-1]
            right = '/right/' in topic
            command = kind == 'master_target'
            message.can_id = 0x159 if command else 0x2A8
            counts = 20000 + index * 1000
            effort = (500 + index * 10 + int(right) * 200) if command else (-100 - index * 5)
            status = 1 if command else 0x40
            payload = counts.to_bytes(4, 'big', signed=True) + effort.to_bytes(2, 'big', signed=not command) + bytes((status, 0))
            message.raw_data = np.frombuffer(payload, dtype=np.uint8).copy()
            message.gripper_position_m = counts * 1e-6
            message.gripper_effort_nm = effort / 1000
            message.gripper_status = status
        return corrupt(topic, index, message) if corrupt else message
    path = vector_fixture(root, name, frame_count=40 if complete else 18, period_ns=period_ns, transform=transform)
    metadata = json.loads((path / 'episode.json').read_text())
    fields = metadata['task_metadata']
    fields.update(action_source=action_source, action_provenance=converter.ACTION_PROVENANCE[action_source])
    if declared:
        fields.update(control_spec('position_effort', effort_action_source=effort_action_source))
    if complete:
        base = 1_800_000_100_000_000_000
        completion = base + 3_400_000_000
        metadata.update(schema_version=2, mode='task', outcome='success', ready_at_unix_ns=base,
            saved_at_unix_ns=metadata['stopped_at_unix_ns'] + 2, frame_topics=list(converter.CAMERAS.values()),
            annotations=[{'kind': 'task_complete', 'value': 'success',
                          'source_topic': converter.CAMERAS['top_rgb'], 'header_stamp_ns': completion,
                          'recorded_at_unix_ns': completion + 1},
                         {'kind': 'outcome', 'value': 'success', 'annotation_origin': 'save_selection',
                          'reviewed_at_unix_ns': metadata['stopped_at_unix_ns'] + 1}])
        fields['initial_conditions'] = {'perturbation_id': name}
    (path / 'episode.json').write_text(json.dumps(metadata))
    return path


def read(path, **kwargs):
    if kwargs.get('action_source') == 'follower_next_state':
        kwargs['extract_valid_segments'] = True
    return converter.read_episode(path, ['left', 'right'], 10, 100_000_000, 2_000_000,
        input_format='can-vector', gripper_space='raw', max_source_skew_ns=40_000_000, **kwargs)


def test_recording_defaults_to_actual_follower_effort_without_requiring_master_command():
    topics = [topic for pair in ARM_TOPICS.values() for topic in pair.values()] + [
        f'/piper_direct/{arm}/{kind}' for arm in ('left', 'right')
        for kind in ('master_target', 'slave_feedback')]
    config = {'topics': topics, 'control_mode': 'position_effort', 'action_source': 'follower_next_state',
              'teleoperation': {'source': 'master_slave_teleoperation', 'mapping_verified': True,
                               'gripper_mapping_verified': True, 'arms': ARM_TOPICS}}
    fields = complete_task_metadata(config, {})
    assert fields['state_action_dim'] == 16
    assert fields['gripper_effort']['action_source'] == 'follower_next_state_0x2A8'
    required = load_recorder_module().required_topics_for_episode(topics, 'task', fields)
    assert '/piper_direct/left/master_target' not in required
    assert '/piper_direct/left/slave_feedback' in required
    assert '/piper_vector/left/master_target' not in required
    config['topics'] = [t for t in topics if t != '/piper_direct/right/master_target']
    complete_task_metadata(config, {})
    config['effort_action_source']='command'
    with pytest.raises(ValueError, match='原始指令'):
        complete_task_metadata(config, {})


@pytest.mark.parametrize('action_source', ['master_target', 'follower_next_state'])
def test_command_labels_and_signed_feedback_keep_position_indices(tmp_path, action_source):
    path = effort_fixture(tmp_path, action_source=action_source, effort_action_source='command')
    original = (path / 'episode.json').read_bytes()
    metadata, frames = read(path, action_source=action_source)
    assert frames[0]['action'].shape == frames[0]['observation.state'].shape == (16,)
    np.testing.assert_allclose(frames[0]['observation.state'][-2:], [-.1, -.1])
    np.testing.assert_allclose(frames[0]['action'][-2:], [.51, .71] if action_source == 'follower_next_state' else [.5, .7])
    assert frames[0]['observation.state'][6] == pytest.approx(.02)
    assert frames[0]['action'][13] == pytest.approx(.021 if action_source == 'follower_next_state' else .02)
    assert metadata['_quality']['gripper_effort']['left']['action_constant'] is False
    assert (path / 'episode.json').read_bytes() == original
    for row in frames:
        ref = row['__alignment__']['reference_timestamp_ns']
        assert row['__effort_provenance__']['left']['observation_feedback_stamp_ns'] <= ref
        assert row['action_mask'].shape == (16,)


def test_old_bags_require_explicit_effort_export_and_missing_labels_are_not_zero_filled(tmp_path):
    path = effort_fixture(tmp_path, declared=False)
    assert read(path)[1][0]['action'].shape == (14,)
    assert read(path, control_mode='position_effort')[1][0]['action'].shape == (16,)
    other = tmp_path / 'other'
    other.mkdir()
    path = effort_fixture(other, effort_action_source='command', corrupt=lambda t, i, m: None if t == '/piper_direct/left/master_target' else m)
    _, frames = read(path)
    assert all(row['action_mask'][14] == 0 and row['action'][14] == 0 for row in frames)
    assert len(frames) == 18


def test_force_uses_vector_source_frame_even_when_a_newer_raw_frame_exists(tmp_path):
    def lag_vector(topic, index, message):
        if topic.startswith('/piper_vector/') and index:
            stamp = message.source_stamps[3]
            timestamp = stamp.sec * 10**9 + stamp.nanosec - 20_000_000
            stamp.sec, stamp.nanosec = divmod(timestamp, 10**9)
            message.source_stamps[2] = type(stamp)(message.header.stamp.sec, message.header.stamp.nanosec)
            message.position[6] -= .001
        return message
    path = effort_fixture(tmp_path, corrupt=lag_vector, period_ns=20_000_000, effort_action_source='command')
    _, frames = read(path)
    np.testing.assert_allclose(frames[1]['action'][-2:], [.54, .74])
    np.testing.assert_allclose(frames[1]['observation.state'][-2:], [-.12, -.12])


@pytest.mark.parametrize('kind', ['raw', 'future', 'disabled', 'range'])
def test_bad_effort_provenance_is_rejected(tmp_path, kind):
    def corrupt(topic, index, message):
        if topic != '/piper_direct/left/master_target':
            return message
        if kind == 'raw':
            message.gripper_effort_nm += .1
        elif kind == 'future':
            stamp = message.header.stamp
            message.header.stamp = type(stamp)(stamp.sec+1, stamp.nanosec)
        elif kind == 'disabled':
            message.gripper_status = 0
            message.raw_data[6] = 0
        else:
            message.gripper_effort_nm = 5.001
            message.raw_data[4:6] = np.array([0x13, 0x89], dtype=np.uint8)
        return message
    path = effort_fixture(tmp_path, corrupt=corrupt, effort_action_source='command')
    if kind == 'raw':
        with pytest.raises(ValueError):
            read(path)
    else:
        _, frames = read(path)
        assert all(row['action_mask'][14] == 0 for row in frames[:10])
        assert all(row['action_mask'][:14].all() for row in frames)


def test_real_lerobot_roundtrip_has_sixteen_named_features(tmp_path):
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    source = tmp_path / 'source'
    source.mkdir()
    for index in (1, 2):
        effort_fixture(source, f'episode_{index:06d}', complete=True, action_source='follower_next_state')
    args = SimpleNamespace(input_dir=source, output_dir=tmp_path / 'dataset', repo_id='local/effort',
        arm_mode='BIMANUAL', input_format='can-vector', fps=10, max_age_ms=100, jitter_ms=2,
        max_can_skew_ms=30, max_camera_skew_ms=40, max_source_skew_ms=40, test_percent=50,
        action_source='follower_next_state', gripper_space='raw', purpose='complete_task')
    from audit_real_data import audit_native
    audit_path=tmp_path/'preflight.json'
    audited=[audit_native(p,action_source='follower_next_state',purpose='complete_task',
                          max_source_skew_ms=40,max_camera_skew_ms=40) for p in sorted(source.iterdir())]
    audit_path.write_text(json.dumps({'schema_version':'piper_real_data_audit_v2','sources':audited}))
    args.audited_preflight=audit_path
    args.image_writer_threads=2
    converter.convert(args)
    manifest = json.loads((args.output_dir / 'conversion_manifest.json').read_text())
    assert manifest['state_action_dim'] == 16
    assert manifest['feature_names'][-2:] == ['left.gripper_effort', 'right.gripper_effort']
    for split in ('train', 'test'):
        dataset = LeRobotDataset(f'local/effort_{split}', root=args.output_dir / split)
        sample = dataset[0]
        assert sample['action'].shape == sample['observation.state'].shape == (16,)
        np.testing.assert_allclose(sample['action'][-2:], [-.105, -.105])
        np.testing.assert_allclose(sample['observation.state'][-2:], [-.1, -.1])
        assert dataset.meta.features['action']['names'] == manifest['feature_names']
    audited[0]['source_sha256']='0'*64
    audit_path.write_text(json.dumps({'schema_version':'piper_real_data_audit_v2','sources':audited}))
    args.output_dir=tmp_path/'stale_audit_dataset'
    with pytest.raises(ValueError,match='来源摘要'):
        converter.convert(args)
    assert not args.output_dir.exists()


def test_real_three_split_roundtrip_keeps_sixteen_dimensions_and_same_scene(tmp_path):
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    from audit_real_data import audit_native
    from piper_episode_splits import plan_episode_splits
    source=tmp_path/'source';source.mkdir()
    for index in (1,2,3):
        path=effort_fixture(source,f'episode_{index:06d}',complete=True,action_source='follower_next_state')
        meta=json.loads((path/'episode.json').read_text())
        meta['task_metadata']['initial_conditions']['perturbation_id']='scene_01'
        (path/'episode.json').write_text(json.dumps(meta))
    audited=[audit_native(path,action_source='follower_next_state',purpose='complete_task',
        max_source_skew_ms=40,max_camera_skew_ms=40,allow_confirmed_last_frame=True) for path in sorted(source.iterdir())]
    assert all(row['eligible'] for row in audited)
    plan=plan_episode_splits([row['episode_id'] for row in audited],20261130,1,1)
    audit_path=tmp_path/'audit.json'
    audit_path.write_text(json.dumps({'schema_version':'piper_real_data_audit_v2','sources':audited,'split_policy':plan}))
    args=SimpleNamespace(input_dir=source,output_dir=tmp_path/'dataset',repo_id='local/three_split_effort',
        arm_mode='BIMANUAL',input_format='can-vector',fps=10,max_age_ms=100,jitter_ms=2,
        max_can_skew_ms=30,max_camera_skew_ms=40,max_source_skew_ms=40,test_percent=20,
        action_source='follower_next_state',gripper_space='raw',purpose='complete_task',
        split_by_episode=True,split_seed=20261130,validation_count=1,test_count=1,
        allow_confirmed_last_frame=True,audited_preflight=audit_path,image_writer_threads=2)
    converter.convert(args)
    manifest=json.loads((args.output_dir/'conversion_manifest.json').read_text())
    assert manifest['split_policy']==plan
    assert {r['split'] for r in manifest['episodes']}=={'train','validation','test'}
    assert {r['group_id'] for r in manifest['episodes']}=={'scene_01'}
    assert len({r['source_episode_id'] for r in manifest['episodes']})==3
    for split in ('train','validation','test'):
        data=LeRobotDataset(f'local/three_split_effort_{split}',root=args.output_dir/split)
        sample=data[0]
        assert sample['action'].shape==sample['action_mask'].shape==sample['observation.state'].shape==(16,)
        assert sample['action_mask'].all()
        np.testing.assert_allclose(sample['action'][-2:],[-.105,-.105])


def test_full_task_review_and_independent_audit_validate_raw_effort(tmp_path):
    from audit_real_data import audit_native
    from completion_validation import validate_completion
    path = effort_fixture(tmp_path, complete=True, action_source='follower_next_state')
    metadata = json.loads((path / 'episode.json').read_text())
    marker = metadata['annotations'][0]
    proof = validate_completion(path, metadata, marker['source_topic'], marker['header_stamp_ns'],
        exact_ns=marker['header_stamp_ns'], max_camera_skew_ms=40, max_source_skew_ms=40,
        deserialize=converter.TYPESTORE.deserialize_cdr)
    assert proof['contiguous_frames'] == 34
    audit = audit_native(path, action_source='follower_next_state', purpose='complete_task',
                         max_source_skew_ms=40, max_camera_skew_ms=40)
    assert audit['eligible'], audit['reasons']
    assert audit['state_action_dim'] == 16
    assert audit['gripper_effort']['state_source'] == 'slave_feedback_0x2A8'


def test_actual_torque_labels_use_next_follower_frame_and_ignore_master_availability(tmp_path):
    path=effort_fixture(tmp_path,action_source='follower_next_state',
                        corrupt=lambda t,i,m: None if t.endswith('/master_target') else m)
    metadata,frames=read(path,action_source='follower_next_state')
    assert len(frames)==17
    for i,row in enumerate(frames):
        np.testing.assert_allclose(row['observation.state'][-2:],[-.1-i*.005]*2)
        np.testing.assert_allclose(row['action'][-2:],[-.105-i*.005]*2)
        assert row['action_mask'].all()
        for arm in ('left','right'):
            proof=row['__effort_provenance__'][arm]
            target=row['__action_source_can_stamps_ns__'][f'/piper_vector/{arm}/slave_feedback'][3]
            assert proof['target_feedback_stamp_ns']==target
            assert proof['target_feedback_stamp_ns']>proof['observation_feedback_stamp_ns']
    assert metadata['_quality']['gripper_effort']['left']['unknown_frames']==0


def test_unhealthy_future_torque_is_masked_without_fragmenting_pose_sequence(tmp_path):
    def corrupt(topic,index,msg):
        if topic=='/piper_direct/left/slave_feedback' and index==5:
            msg.raw_data[6]=0
            msg.gripper_status=0
        return msg
    path=effort_fixture(tmp_path,action_source='follower_next_state',corrupt=corrupt)
    metadata,frames=read(path,action_source='follower_next_state')
    assert len(frames)==17
    assert len(metadata['_quality']['segments'])==1
    assert frames[4]['action_mask'][14]==0
    assert frames[4]['action'][14]==0
    assert frames[4]['action_mask'][15]==1
    assert metadata['_quality']['gripper_effort']['left']['unknown_frames']==1
