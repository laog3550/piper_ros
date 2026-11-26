"""验证离线 Episode 审核的三类结论、关键失败项与只读性。"""

import json
from pathlib import Path
import sys

import numpy as np
import pytest
from rosbags.rosbag2 import Writer

sys.path.insert(0, str(Path(__file__).parent))
import episode_audit
import to_lerobot as converter

BASE = 1_800_000_100_000_000_000


def make_episode(tmp_path, *, frames=176, image=None, invalid=None, stale=None,
                 drop_wrist=False, transport_fault=None, bad_can_ids=None,
                 follower=False, omit_master=False):
    """Build a saved LEFT-arm episode: two cameras, master target and slave feedback."""
    path = tmp_path / "episode_000001"
    path.mkdir()
    meta = {
        "schema_version": 2, "state": "saved", "mode": "skill", "episode_id": "audit-test",
        "task": "香蕉入盒", "skill": converter.SKILLS[0], "outcome": "success",
        "started_at_unix_ns": BASE - 20_000_000, "ready_at_unix_ns": BASE,
        "stopped_at_unix_ns": BASE + frames * 20_000_000 + 100_000_000,
        "task_metadata": {"arm_mode": "LEFT", "time_domain": "unix_ns",
                          "language_instruction": "用左臂抓起香蕉并放入盒中",
                          "action_space": "absolute_joint_position_7",
                          "action_provenance": "human_demonstration",
                          "calibration_version": "synthetic-calibration",
                          "data_convention_version": "synthetic-data-convention"}}
    if follower:
        meta["task_metadata"].update(action_source="follower_next_state",
            action_provenance="teleoperation_follower_next_state")
    store = converter.TYPESTORE
    Time = store.types["builtin_interfaces/msg/Time"]
    Header = store.types["std_msgs/msg/Header"]
    Vector = store.types[converter.VECTOR_TYPE]
    Image = store.types["sensor_msgs/msg/Image"]

    def stamp(ns):
        return Time(ns // 1_000_000_000, ns % 1_000_000_000)

    topics = {converter.CAN_ACTIONS["left"]: converter.VECTOR_TYPE,
              converter.CAN_STATES["left"]: converter.VECTOR_TYPE,
              converter.CAMERAS["top_rgb"]: "sensor_msgs/msg/Image"}
    if omit_master:
        topics.pop(converter.CAN_ACTIONS["left"])
    cameras = [converter.CAMERAS["top_rgb"]]
    if not drop_wrist:
        topics[converter.CAMERAS["left_wrist_rgb"]] = "sensor_msgs/msg/Image"
        cameras.append(converter.CAMERAS["left_wrist_rgb"])
    if transport_fault is not None:
        topics["/piper_direct/left/diagnostics"] = "std_msgs/msg/String"
    meta["topics"] = list(topics)
    meta["frame_topics"] = cameras
    meta["required_topics"] = list(topics)
    (path / "episode.json").write_text(json.dumps(meta), encoding="utf-8")
    events = []
    if transport_fault is not None:
        counters = {"overflow": 0, "publish_errors": 0, "shutdown_discarded": 0}
        target = dict(counters)
        target[transport_fault] = 1
        data = {"schema_version": "piper_direct_can_diagnostics/1",
                "stamp_ns": BASE + 1_000_000_000, "channel": "can_left",
                "capture_failed": transport_fault == "capture_failed",
                "streams": {"master_target": target, "slave_feedback": counters}}
        events.append((BASE + 1_000_000_000, "/piper_direct/left/diagnostics",
                       store.types["std_msgs/msg/String"](json.dumps(data))))
    for index in range(frames):
        moment = BASE + index * 20_000_000
        for topic in (converter.CAN_ACTIONS["left"], converter.CAN_STATES["left"]):
            if topic not in topics:
                continue
            kind = topic.rsplit("/", 1)[-1]
            bad = bool(invalid and kind == "master_target" and invalid(index))
            stale_flag = bool(stale and kind == "master_target" and stale(index))
            can_ids = (np.array([can + 1 for can in converter.CAN_IDS[kind]], dtype=np.uint32)
                       if bad_can_ids and kind == "master_target" and bad_can_ids(index)
                       else np.array(converter.CAN_IDS[kind], dtype=np.uint32))
            message = Vector(Header(stamp(moment), "can_left"),
                             f"/piper_direct/left/{kind}", converter.JOINTS,
                             np.array([(moment - BASE) / 1e9] * 6 + [0.02]),
                             can_ids,
                             [stamp(moment - offset * 1_000_000) for offset in (3, 2, 1, 0)],
                             np.zeros(4, dtype=np.bool_), np.full(4, stale_flag, dtype=np.bool_),
                             False, not (bad or stale_flag), True)
            events.append((moment, topic, message))
    for camera_index, topic in enumerate(cameras):
        phase = 25_000_000 if camera_index == 0 else 0
        for index in range(round(frames * 20_000_000 / (1_000_000_000 / 15))):
            moment = BASE + phase + round(index * 1_000_000_000 / 15)
            if image is None:
                value = 60 + (index * 7) % 120
                pixels = np.full((480, 640, 3), value, dtype=np.uint8)
            else:
                pixels = image(index)
            message = Image(Header(stamp(moment), "synthetic_camera"), 480, 640, "rgb8", 0,
                            1920, np.asarray(pixels, dtype=np.uint8).reshape(-1))
            events.append((moment, topic, message))
    with Writer(path / "bag", version=Writer.VERSION_LATEST) as writer:
        connections = {topic: writer.add_connection(topic, msgtype, typestore=store)
                       for topic, msgtype in topics.items()}
        for moment, topic, message in sorted(events, key=lambda row: row[0]):
            writer.write(connections[topic], moment + 1000, store.serialize_cdr(message, topics[topic]))
    return path


def audit(path):
    return episode_audit.audit_episode(path, arm_mode="LEFT")


def check(report, key):
    return next(item for item in report["checks"] if item["key"] == key)


def test_clean_episode_passes_and_stays_read_only(tmp_path):
    path = make_episode(tmp_path, frames=140)
    before = converter.source_digest(path)
    report = audit(path)
    assert report["verdict"] == "pass", report["summary"]
    assert report["verdict_text"] == "合格"
    assert report["segments"] and report["segments"][0]["frames"] >= 16
    assert report["data_requirements"]["state_action_dim"] == 7
    assert check(report, "data_contract")["status"] == "pass"
    assert check(report, "sequence")["status"] == "pass"
    assert check(report, "camera_source")["status"] == "warn"
    assert converter.source_digest(path) == before


@pytest.mark.parametrize("omit_master", [False, True])
def test_follower_audit_reports_unused_master_as_reference(tmp_path, omit_master):
    path = make_episode(tmp_path, frames=180, follower=True, omit_master=omit_master,
                        stale=lambda _: True)
    before = converter.source_digest(path)
    report = audit(path)
    assert report["verdict"] == "pass", report["summary"]
    assert check(report, "joint_data")["status"] == "pass"
    assert check(report, "reference_master")["status"] == "warn"
    assert check(report, "sequence")["status"] == "pass"
    assert converter.source_digest(path) == before


def test_follower_audit_still_rejects_transport_capture_fault(tmp_path):
    path = make_episode(tmp_path, frames=180, follower=True, transport_fault="overflow")
    report = audit(path)
    assert report["verdict"] == "fail"
    assert check(report, "sequence")["status"] == "fail"


def test_black_images_fail_the_episode(tmp_path):
    path = make_episode(tmp_path, frames=140,
                        image=lambda _: np.zeros((480, 640, 3), dtype=np.uint8))
    report = audit(path)
    assert report["verdict"] == "fail"
    assert check(report, "image_quality")["status"] == "fail"
    assert "黑屏" in check(report, "image_quality")["detail"]


def test_frozen_images_fail_the_episode(tmp_path):
    frozen = np.full((480, 640, 3), 90, dtype=np.uint8)
    path = make_episode(tmp_path, frames=140, image=lambda _: frozen)
    report = audit(path)
    assert report["verdict"] == "fail"
    assert check(report, "image_quality")["status"] == "fail"
    assert "冻结" in check(report, "image_quality")["detail"]


def test_source_gap_makes_episode_partially_usable(tmp_path):
    path = make_episode(tmp_path, frames=240, invalid=lambda index: 120 <= index < 140)
    report = audit(path)
    assert report["verdict"] == "partial"
    assert report["verdict_text"] == "仅分段可用"
    usable = [segment for segment in report["segments"] if segment["usable"]]
    assert len(usable) == 2
    assert check(report, "sequence")["status"] == "warn"


def test_missing_wrist_camera_fails_the_episode(tmp_path):
    path = make_episode(tmp_path, frames=140, drop_wrist=True)
    report = audit(path)
    assert report["verdict"] == "fail"
    assert check(report, "alignment")["status"] == "fail"
    assert check(report, "sequence")["status"] == "fail"


def test_transport_overflow_fails_the_episode(tmp_path):
    path = make_episode(tmp_path, frames=140, transport_fault="overflow")
    report = audit(path)
    assert report["verdict"] == "fail"
    assert check(report, "sequence")["status"] == "fail"


def test_wrong_can_ids_fail_traceability(tmp_path):
    path = make_episode(tmp_path, frames=140, bad_can_ids=lambda index: index < 5)
    report = audit(path)
    assert report["verdict"] == "fail"
    assert check(report, "can_provenance")["status"] == "fail"


def test_stale_middle_is_a_hole_not_a_whole_failure(tmp_path):
    path = make_episode(tmp_path, frames=240, stale=lambda index: 120 <= index < 140)
    report = audit(path)
    assert report["verdict"] == "partial"
    assert check(report, "joint_data")["status"] == "warn"
    assert len([segment for segment in report["segments"] if segment["usable"]]) == 2


def test_bad_calibration_path_returns_failure_report(tmp_path):
    path = make_episode(tmp_path, frames=140)
    report = episode_audit.audit_saved_episode(path, tmp_path / "missing-calibration.json")
    assert report["verdict"] == "fail"
    assert report["verdict_text"] == "不合格"
    assert "无法完成离线审核" in report["summary"]


def test_native_ros_backend_matches_rosbags(tmp_path):
    pytest.importorskip("rclpy")
    from completion_validation import RosSqliteReader, native_deserializer
    path = make_episode(tmp_path, frames=140)
    native = episode_audit.audit_episode(
        path, arm_mode="LEFT", reader_factory=RosSqliteReader,
        deserialize=native_deserializer())
    assert native["verdict"] == "pass", native["summary"]
    assert native["segments"] == audit(path)["segments"]


if __name__ == "__main__":
    sys.exit(pytest.main([__file__, "-v"]))
