"""完整任务独立门禁、裁尾及真实 LeRobot 回读验收。"""

import json
from types import SimpleNamespace

import numpy as np
import pytest

import to_lerobot as converter
from audit_real_data import audit_native
from collection_contract import ARM_TOPICS, complete_task_metadata
from test_to_lerobot import vector_fixture


def task_fixture(root, name, *, group="scene_1", completion_index=34, frame_count=40,
                 action_source="master_target", corrupt=None, stationary=False, top_offset_ns=0):
    def transform(topic, index, message):
        if topic == converter.CAMERAS['top_rgb'] and top_offset_ns:
            stamp = message.header.stamp
            total = int(stamp.sec) * 10**9 + int(stamp.nanosec) + top_offset_ns
            sec, nanosec = divmod(total, 10**9)
            message.header.stamp = type(stamp)(sec, nanosec)
        if topic.startswith("/piper_vector/"):
            message.position[:6] = (0 if stationary else index) / 100
            if corrupt and corrupt(topic, index):
                message.valid = False
                message.stale[:] = True
        return message
    episode = vector_fixture(root, name, frame_count=frame_count, period_ns=100_000_000,
                             transform=transform)
    path = episode / "episode.json"
    meta = json.loads(path.read_text())
    base = 1_800_000_100_000_000_000
    complete = base + completion_index * 100_000_000
    stop = meta["stopped_at_unix_ns"]
    meta.update(schema_version=2, mode="task", outcome="success", frame_topics=list(converter.CAMERAS.values()),
                ready_at_unix_ns=base, saved_at_unix_ns=stop + 2,
                annotations=[{"kind": "task_complete", "value": "success",
                              "source_topic": converter.CAMERAS["top_rgb"], "header_stamp_ns": complete,
                              "recorded_at_unix_ns": complete + 1},
                             {"kind": "outcome", "value": "success", "annotation_origin": "save_selection",
                              "reviewed_at_unix_ns": stop + 1}])
    meta["task_metadata"].update(language_instruction="先将香蕉放入盒中，再翻盖并扣好盒盖",
        initial_conditions={"perturbation_id": group}, action_source=action_source,
        action_provenance=converter.ACTION_PROVENANCE[action_source])
    path.write_text(json.dumps(meta))
    return episode, meta


def read_task(episode, action_source="master_target"):
    meta, frames = converter.read_episode(episode, ["left", "right"], 10, 100_000_000, 2_000_000,
        input_format="can-vector", max_camera_skew_ns=40_000_000, max_source_skew_ns=40_000_000,
        action_source=action_source, purpose="complete_task", gripper_space="raw")
    label, reasons = converter.complete_task_label(meta)
    assert not reasons
    return meta, *converter.select_complete_task_frames(meta, frames, label, ["left", "right"], "can-vector")


def test_complete_task_metadata_declares_both_arms_without_training_approval():
    config = {"topics": [t for values in ARM_TOPICS.values() for t in values.values()],
              "action_source": "follower_next_state",
              "teleoperation": {"source": "master_slave_teleoperation", "mapping_verified": True,
                  "gripper_mapping_verified": True, "arms": ARM_TOPICS}}
    fields = complete_task_metadata(config, {})
    assert fields["arm_mode"] == "BIMANUAL" and fields["time_domain"] == "unix_ns"
    assert fields["action_source"] == "follower_next_state"
    assert fields["action_provenance"] == "teleoperation_follower_next_state"
    assert fields["calibration_version"] and fields["data_convention_version"]
    assert not fields["training_eligibility"]["eligible"]
    with pytest.raises(ValueError, match="BIMANUAL"):
        complete_task_metadata(config, {"arm_mode": "LEFT"})
    missing = complete_task_metadata({}, {"action_provenance": "human_demonstration"})
    assert "action_provenance" not in missing


@pytest.mark.parametrize("action_source", ["master_target", "follower_next_state"])
def test_complete_task_uses_task_marker_and_retains_all_phases(tmp_path, action_source):
    episode, original = task_fixture(tmp_path, "episode_000001", action_source=action_source,
        corrupt=lambda topic, index: index >= 36)
    meta, frames, coverage = read_task(episode, action_source)
    assert converter.sft_label(original)[0] is None
    assert len(frames) == (34 if action_source == "follower_next_state" else 35)
    assert coverage["window_count"] >= 16
    assert frames[0]["observation.state"].shape == frames[0]["action"].shape == (14,)
    assert all(f"observation.images.{camera}" in frames[0] for camera in converter.CAMERAS)
    assert max(f["__target_timestamp_ns__"] for f in frames) <= original["annotations"][0]["header_stamp_ns"]
    assert json.loads((episode / "episode.json").read_text()) == original
    row = audit_native(episode, max_source_skew_ms=40, max_camera_skew_ms=40,
                       action_source=action_source, purpose="complete_task")
    assert row["eligible"] and row["eligibility_scope"] == "complete_task"
    assert not row["training_ready"]


@pytest.mark.parametrize("action_source", ["master_target", "follower_next_state"])
def test_completion_review_and_export_use_the_same_ready_grid(tmp_path, monkeypatch, action_source):
    from completion_validation import validate_completion
    episode, original = task_fixture(tmp_path, "episode_000001", action_source=action_source)
    original["ready_at_unix_ns"] += 35_000_000
    (episode / "episode.json").write_text(json.dumps(original))
    before = converter.source_digest(episode)
    exported, export_frames, coverage = read_task(episode, action_source)
    complete = original["annotations"][0]
    observed = {}
    reader = converter.read_episode
    def capture(*args, **kwargs):
        meta, frames = reader(*args, **kwargs)
        observed.update(meta=meta, frames=frames)
        return meta, frames
    monkeypatch.setattr(converter, "read_episode", capture)
    proof = validate_completion(
        episode, {**original, "state": "stopped"}, complete["source_topic"],
        complete["header_stamp_ns"], exact_ns=complete["header_stamp_ns"],
        max_camera_skew_ms=40, max_source_skew_ms=40,
        deserialize=converter.TYPESTORE.deserialize_cdr)
    reviewed = observed["frames"][:len(export_frames)]
    assert [f["__target_timestamp_ns__"] for f in reviewed] == [
        f["__target_timestamp_ns__"] for f in export_frames]
    assert [f["__source_header_ns__"] for f in reviewed] == [
        f["__source_header_ns__"] for f in export_frames]
    assert proof["contiguous_frames"] == coverage["annotated_frames"]
    assert proof["window_count"] == coverage["window_count"]
    assert observed["meta"]["started_at_unix_ns"] == original["started_at_unix_ns"]
    assert exported["_task_start_ns"] == observed["meta"]["_task_start_ns"] == original["ready_at_unix_ns"]
    assert converter.source_digest(episode) == before


def test_ready_grid_review_cannot_bypass_export_contract(tmp_path):
    episode, metadata = task_fixture(tmp_path, "episode_000001")
    with pytest.raises(ValueError, match="只读任务检查"):
        converter.read_episode(episode, ["left", "right"], 10, 100_000_000, 2_000_000,
                               _task_start_at_ready=True)
    with pytest.raises(ValueError, match="不授予导出资格"):
        converter.read_episode(episode, ["left", "right"], 10, 100_000_000, 2_000_000,
                               _metadata_override=metadata, _task_start_at_ready=True)


@pytest.mark.parametrize("mutation,match", [
    (lambda m: m["annotations"].pop(0), "task_complete"),
    (lambda m: m["annotations"].append(m["annotations"][0]), "唯一 task_complete"),
    (lambda m: m.update(outcome="failure"), "outcome"),
    (lambda m: m["task_metadata"].update(arm_mode="LEFT"), "BIMANUAL"),
    (lambda m: m["task_metadata"]["initial_conditions"].clear(), "perturbation_id"),
    (lambda m: m["task_metadata"].pop("language_instruction"), "language_instruction"),
    (lambda m: m["task_metadata"].update(language_instruction="  "), "language_instruction"),
])
def test_complete_task_does_not_borrow_skill_or_result_labels(tmp_path, mutation, match):
    # Metadata-only negatives reuse no camera payload.
    meta = {"schema_version": 2, "mode": "task", "state": "saved", "outcome": "success",
        "started_at_unix_ns": 10, "stopped_at_unix_ns": 30, "saved_at_unix_ns": 40,
        "frame_topics": list(converter.CAMERAS.values()),
        "task_metadata": {"arm_mode": "BIMANUAL", "language_instruction": "固定指令",
                          "initial_conditions": {"perturbation_id": "scene"}},
        "annotations": [{"kind": "task_complete", "value": "success", "recorded_at_unix_ns": 20,
                         "source_topic": converter.CAMERAS["top_rgb"], "header_stamp_ns": 20},
                        {"kind": "outcome", "value": "success", "recorded_at_unix_ns": 25}]}
    mutation(meta)
    label, reasons = converter.complete_task_label(meta)
    assert label is None and match in "；".join(reasons)


@pytest.mark.parametrize("kwargs,match", [
    ({"completion_index": 29}, "31 帧"),
    ({"stationary": True}, "静止尾"),
    ({"corrupt": lambda topic, i: topic == converter.CAN_STATES["right"] and i == 10}, "来源中断"),
])
def test_complete_task_rejects_short_static_or_interrupted_tasks(tmp_path, kwargs, match):
    episode, _ = task_fixture(tmp_path, "episode_000001", **kwargs)
    with pytest.raises(ValueError, match=match):
        read_task(episode)


@pytest.mark.parametrize('reviewed,enabled,all_static,accepted',[
    (True,True,False,True),(False,True,False,False),
    (True,False,False,False),(True,True,True,False)])
def test_reviewed_terminal_hold_trim_preserves_motion_and_rejects_unreviewed_or_static(reviewed,enabled,all_static,accepted):
    start=1_800_000_000_000_000_000
    stamps=[start+i*100_000_000 for i in range(60)]
    meta={'mode':'task','started_at_unix_ns':start,'stopped_at_unix_ns':stamps[-1],
          '_camera_header_stamps':{converter.CAMERAS['top_rgb']:stamps}}
    marker={'source_topic':converter.CAMERAS['top_rgb'],'header_stamp_ns':stamps[-1],
            'annotation_origin':'post_collection_backfill' if reviewed else 'manual',
            'completion_basis':'user_confirmed_last_recorded_top_frame'}
    frames=[{'__target_timestamp_ns__':stamp,'action':np.full(14,0 if all_static else min(i,40),dtype=float)}
            for i,stamp in enumerate(stamps)]
    if not accepted:
        with pytest.raises(ValueError,match='静止尾'):
            converter.trim_reviewed_terminal_hold(meta,frames,marker,['left','right'],enabled)
    else:
        kept,proof=converter.trim_reviewed_terminal_hold(meta,frames,marker,['left','right'],enabled)
        assert len(kept)==50 and kept[:41]==frames[:41]
        assert proof['trimmed_terminal_hold_frames']==10
        assert proof['stationary_tail_ns']==900_000_000
        assert marker['header_stamp_ns']==stamps[-1]


def test_complete_task_real_lerobot_roundtrip(tmp_path):
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    source = tmp_path / "source"
    source.mkdir()
    for index in (1, 2):
        task_fixture(source, f"episode_{index:06d}", group=f"scene_{index}",
                     action_source="follower_next_state")
    args = SimpleNamespace(input_dir=source, output_dir=tmp_path / "dataset", repo_id="local/full_task",
        arm_mode="BIMANUAL", input_format="can-vector", fps=10, max_age_ms=100, jitter_ms=2,
        max_can_skew_ms=30, max_camera_skew_ms=40, max_source_skew_ms=40, test_percent=50,
        action_source="follower_next_state", gripper_space="raw", purpose="complete_task")
    converter.convert(args)
    manifest = json.loads((args.output_dir / "conversion_manifest.json").read_text())
    assert manifest["purpose"] == manifest["eligibility_scope"] == "complete_task"
    assert not manifest["training_ready"] and len(manifest["joint_names"]) == 14
    assert {row["split"] for row in manifest["episodes"]} == {"train", "test"}
    for split in ("train", "test"):
        data = LeRobotDataset(f"local/full_task_{split}", root=args.output_dir / split)
        sample = data[0]
        assert len(data) == 34
        assert sample["observation.state"].shape == sample["action"].shape == (14,)
        assert all(sample[f"observation.images.{camera}"].shape == (3, 480, 640) for camera in converter.CAMERAS)
        assert sample["task"] == "先将香蕉放入盒中，再翻盖并扣好盒盖"


def test_complete_task_requires_explicit_matching_action_source(tmp_path):
    episode, meta = task_fixture(tmp_path, "episode_000001")
    meta["task_metadata"].pop("action_source")
    (episode / "episode.json").write_text(json.dumps(meta))
    with pytest.raises(ValueError, match="action_source"):
        read_task(episode)


def test_top_frame_binding_preserves_asynchronous_bundle_and_training_cutoff(tmp_path):
    from completion_validation import validate_completion
    episode, metadata = task_fixture(tmp_path, 'async_top', action_source='follower_next_state',
                                     top_offset_ns=-20_000_000)
    marker = metadata['annotations'][0]
    reference = marker['header_stamp_ns']
    marker['source_topic'] = converter.CAMERAS['left_wrist_rgb']
    path = episode / 'episode.json'
    path.write_text(json.dumps(metadata))
    old_meta, old_frames, old_coverage = read_task(episode, 'follower_next_state')
    marker.update(source_topic=converter.CAMERAS['top_rgb'], header_stamp_ns=reference - 20_000_000,
                  alignment_reference_timestamp_ns=reference)
    path.write_text(json.dumps(metadata))
    meta, frames, coverage = read_task(episode, 'follower_next_state')
    assert len(frames) == len(old_frames) and coverage['window_count'] == old_coverage['window_count']
    for left, right in zip(old_frames, frames):
        assert left['__target_timestamp_ns__'] == right['__target_timestamp_ns__']
        assert left['__source_header_ns__'] == right['__source_header_ns__']
        np.testing.assert_array_equal(left['observation.state'], right['observation.state'])
        np.testing.assert_array_equal(left['action'], right['action'])
    proof = validate_completion(episode, metadata, marker['source_topic'], reference,
        exact_ns=marker['header_stamp_ns'], max_camera_skew_ms=40, max_source_skew_ms=40,
        deserialize=converter.TYPESTORE.deserialize_cdr)
    assert proof['header_stamp_ns'] == reference - 20_000_000
    assert proof['alignment_reference_timestamp_ns'] == reference
    assert proof['camera_bundle']['reference_timestamp_ns'] == reference
    assert proof['contiguous_frames'] == coverage['annotated_frames']
    marker.pop('alignment_reference_timestamp_ns')
    path.write_text(json.dumps(metadata))
    with pytest.raises(ValueError, match='片段|完成帧'):
        read_task(episode, 'follower_next_state')


def test_top_binding_rejects_reference_shift_beyond_sync_limit():
    with pytest.raises(ValueError, match='40 ms'):
        converter.completion_reference_ns({'source_topic': converter.CAMERAS['top_rgb'],
            'header_stamp_ns': 1_000_000_000, 'alignment_reference_timestamp_ns': 1_041_000_000})


def test_post_collection_backfill_preserves_original_save_time_and_actual_review_time(tmp_path):
    _, metadata = task_fixture(tmp_path, 'backfill_review')
    original_saved = metadata['saved_at_unix_ns']
    reviewed = original_saved + 1_000_000_000
    marker = metadata['annotations'][0]
    marker.pop('recorded_at_unix_ns')
    marker.update(annotation_origin='post_collection_backfill', reviewed_at_unix_ns=reviewed)
    metadata['annotations_updated_at_unix_ns'] = reviewed + 1
    _, reasons = converter.complete_task_label(metadata)
    assert not reasons and metadata['saved_at_unix_ns'] == original_saved
    metadata.pop('annotations_updated_at_unix_ns')
    _, reasons = converter.complete_task_label(metadata)
    assert any('复核时间' in reason for reason in reasons)
    metadata['annotations_updated_at_unix_ns'] = reviewed + 1
    marker['annotation_origin'] = 'post_recording_review'
    _, reasons = converter.complete_task_label(metadata)
    assert any('复核时间' in reason for reason in reasons)
