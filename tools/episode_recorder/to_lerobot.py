#!/usr/bin/env python3
"""把已保存的 rosbag2 Episode 转为本地 LeRobot v3。成功 SFT 示例：python to_lerobot.py INPUT OUTPUT --repo-id local/piper --arm-mode LEFT --input-format can-vector --fps 10 --max-age-ms 100 --max-camera-skew-ms 40 --max-source-skew-ms 40 --success-sft；阈值须按现场证据指定。"""

import argparse
from bisect import bisect_right
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
import sys
import tempfile

import numpy as np
from camera_source_profile import episode_profile_acceptance
from camera_sync import causal_rgb_candidates, header_rate_stats
from collection_contract import CONTROL_MODES, EFFORT_SOURCES, control_spec, recorded_effort_source
from gripper_effort_labels import EffortLabels
from piper_episode_splits import plan_episode_splits,describe_episode_split,extend_episode_splits
from piper_control_schema import CONFIRMED_LAST_FRAME_POLICY

try:
    from rosbags.rosbag2 import Reader
    from rosbags.typesys import Stores, get_typestore, get_types_from_msg
except ModuleNotFoundError as error:
    if error.name != "rosbags":
        raise
    Reader = None

JOINTS = [f"joint{i}" for i in range(1, 7)] + ["gripper"]
CAMERAS = {
    "top_rgb": "/camera_top/D455/color/image_raw",
    "left_wrist_rgb": "/camera_wrist_left/color/image_raw",
    "right_wrist_rgb": "/camera_wrist_right/color/image_raw",
}
STATES = {arm: f"/joint_{arm}" for arm in ("left", "right")}
ACTIONS = {arm: f"/demonstration/action_{arm}" for arm in ("left", "right")}
CAN_STATES = {arm: f"/piper_vector/{arm}/slave_feedback" for arm in ("left", "right")}
CAN_ACTIONS = {arm: f"/piper_vector/{arm}/master_target" for arm in ("left", "right")}
CAN_IDS = {"master_target": [0x155, 0x156, 0x157, 0x159],
           "slave_feedback": [0x2A5, 0x2A6, 0x2A7, 0x2A8]}
VECTOR_TYPE = "piper_msgs/msg/PiperArmVector"
DIRECT_TYPE = 'piper_msgs/msg/PiperDirectCanFrame'
DIRECT_MSG = '''std_msgs/Header header
uint32 can_id
uint8[8] raw_data
uint8 joint_index
float64[2] joint_position_rad
float64 gripper_position_m
float64 gripper_effort_nm
uint8 gripper_status
uint8 gripper_set_zero
'''
SKILLS = ("pick_and_place_banana_in_box", "flip_box_lid_bimanual", "latch_box_lid_bimanual")
ACTION_HORIZON = 16
VECTOR_MSG = """std_msgs/Header header
string source_topic
string[7] joint_names
float64[7] position
uint32[4] source_can_ids
builtin_interfaces/Time[4] source_stamps
bool[4] missing
bool[4] stale
bool time_inconsistent
bool valid
bool gripper_mapping_verified
"""
TYPES = {**{topic: "sensor_msgs/msg/Image" for topic in CAMERAS.values()},
         **{topic: "sensor_msgs/msg/JointState" for topic in (*STATES.values(), *ACTIONS.values())},
         **{topic: VECTOR_TYPE for topic in (*CAN_STATES.values(), *CAN_ACTIONS.values())}}
TYPESTORE = None
if Reader is not None:
    TYPESTORE = get_typestore(Stores.ROS2_HUMBLE)
    TYPESTORE.register(get_types_from_msg(VECTOR_MSG, VECTOR_TYPE))
    TYPESTORE.register(get_types_from_msg(DIRECT_MSG, DIRECT_TYPE))
ALIGNMENT_POLICY = "causal_rgb_bundle_v1"
FOLLOWER_ALIGNMENT_POLICY = "causal_follower_next_state_v1"
ACTION_PROVENANCE = {"master_target": "human_demonstration",
                     "follower_next_state": "teleoperation_follower_next_state"}


def fail(message):
    raise ValueError(message)


def episode_language_instruction(meta):
    """Use the recorded instruction for model conditioning, never the display name."""
    fields = meta.get("task_metadata")
    instruction = fields.get("language_instruction") if isinstance(fields, dict) else None
    if not isinstance(instruction, str) or not instruction.strip():
        fail("缺少非空 task_metadata.language_instruction，不能用任务名代替语言指令")
    return instruction.strip()


class InvalidFrame(ValueError):
    """A quality failure may terminate a segment, but never becomes a valid frame."""


SOURCE_DECLARATION_CHECKS = frozenset(("time_domain", "teleoperation_mapping", "action_space",
                                       "action_provenance", "data_convention"))
SOURCE_EVIDENCE_CHECKS = SOURCE_DECLARATION_CHECKS | {"calibration"}
DOWNSTREAM_TRAINING_CHECKS = frozenset(("training_normalization", "independent_audit"))


def source_check_pending(key, check, accepted_checks):
    if not isinstance(check, dict) or not isinstance(check.get("status"), str):
        return True
    if key in DOWNSTREAM_TRAINING_CHECKS:
        return False
    if key in accepted_checks or check["status"] in ("verified", "passed", "accepted"):
        return False
    # These declarations still undergo Header, CAN provenance and vector checks
    # in read_episode. Camera acceptance cannot be inferred from pixel shape.
    return not (key in SOURCE_DECLARATION_CHECKS and check["status"] == "declared_pending_audit")


def training_contract_reasons(meta, expected_mode, accepted_checks=(), action_source="master_target"):
    """Check source export evidence; train statistics are a later dataset asset."""
    fields = meta.get("task_metadata") or {}
    reasons = []
    if not isinstance(fields, dict):
        return ["task_metadata 必须为对象"]
    if expected_mode not in ("LEFT", "RIGHT", "BIMANUAL"):
        reasons.append("arm_mode 无效")
    if action_source not in ACTION_PROVENANCE:
        return [f"未知 action_source={action_source}"]
    for key, expected in (("arm_mode", expected_mode), ("time_domain", "unix_ns"),
                          ("action_space", control_spec(fields.get('control_mode', 'position'))['action_space'])):
        if fields.get(key) != expected:
            reasons.append(f"缺少显式 {key}={expected} 元数据")
    if fields.get('control_mode') == 'position_effort' and expected_mode in ('LEFT', 'RIGHT', 'BIMANUAL'):
        spec = control_spec('position_effort', ('left', 'right') if expected_mode == 'BIMANUAL'
                            else (expected_mode.lower(),), recorded_effort_source(fields))
        legacy = fields.get('gripper_effort', {}).get('schema_version') == 'piper_gripper_effort/1'
        expected_gripper = dict(spec['gripper_effort'])
        if legacy and 'semantics' not in fields.get('gripper_effort', {}):
            expected_gripper.pop('semantics')
        checks = {**spec, 'gripper_effort': expected_gripper}
        if any(fields.get(key) != value for key, value in checks.items()
               if key not in ('action_mask','effort_action_source') or key in fields):
            reasons.append('位置/力矩字段契约的顺序、维度、单位或原始来源声明不一致')
    expected_provenance = ACTION_PROVENANCE[action_source]
    if fields.get("action_provenance") != expected_provenance:
        if "action_provenance" not in accepted_checks:
            reasons.append(f"缺少显式 action_provenance={expected_provenance} 元数据")
    if action_source != "master_target":
        declared_source = fields.get("action_source")
        if declared_source is not None and declared_source != action_source:
            reasons.append(f"action_source={declared_source} 与请求的 {action_source} 不一致")
        elif declared_source is None and "action_provenance" not in accepted_checks:
            reasons.append(f"缺少显式 action_source={action_source} 元数据")
    for key in ("calibration_version", "data_convention_version"):
        if not isinstance(fields.get(key), str) or not fields[key].strip():
            reasons.append(f"缺少 {key} 标识")
    if fields.get("normalization_version") is not None and (
            not isinstance(fields["normalization_version"], str) or not fields["normalization_version"].strip()):
        reasons.append("normalization_version 若提供则必须为非空版本号；未知训练统计请省略字段或设为 null")
    if isinstance(fields.get("normalization_version"), str) and fields["normalization_version"] and (
            fields["normalization_version"] == fields.get("data_convention_version")
            or fields["normalization_version"].startswith("piper_raw_")):
        reasons.append("原始字段约定不能用作训练 normalization_version")
    status = str(fields.get("collection_contract_status", ""))
    if status != "metadata_ready_pending_data_audit" and any(
            word in status for word in ("provisional", "not_ready", "unverified", "pending")):
        reasons.append("采集契约尚未达到源导出条件")
    checks = fields.get("collection_contract_checks") or {}
    if not isinstance(checks, dict):
        reasons.append("collection_contract_checks 必须为对象")
        checks = {}
    for key, check in checks.items():
        if source_check_pending(key, check, accepted_checks):
            reasons.append(f"{key} 尚未验收")
    blockers = fields.get("collection_contract_blockers") or []
    if not isinstance(blockers, list) or any(not isinstance(item, str) for item in blockers):
        reasons.append("collection_contract_blockers 必须为字符串数组")
    else:
        for blocker in blockers:
            owners = [key for key, check in checks.items()
                      if isinstance(check, dict) and check.get("detail") == blocker]
            # Unstructured/unknown blockers stay blocking; only exact details of
            # resolved source checks or deferred training checks can be removed.
            if not owners or any(source_check_pending(key, checks[key], accepted_checks) for key in owners):
                reasons.append(f"采集契约仍有未验收项：{blocker}")
    if meta.get("clock_adjustments"):
        reasons.append("录制期间检测到系统时钟跳变")
    for topic, stats in (meta.get("bag_validation") or {}).get("frame_stats_by_header_stamp", {}).items():
        if stats.get("non_increasing_stamps", 0):
            reasons.append(f"{topic} 的 Header 时间戳不单调")
    return reasons


def normalization_status(fields):
    return {"status": "source_declared_unverified" if fields.get("normalization_version") else "not_computed",
            "verified": False, "required_source_split": "train", "checkpoint_bound": False}


def load_source_acceptance(path):
    raw = path.read_bytes()
    data = json.loads(raw)
    if (not isinstance(data, dict) or data.get("schema_version") != "piper_source_export_acceptance/1"
            or not isinstance(data.get("episodes"), dict)):
        fail("源导出验收文件格式无效")
    return {"path": str(path.resolve()), "sha256": hashlib.sha256(raw).hexdigest(),
            "episodes": data["episodes"]}


def source_acceptance_for_episode(path, meta, acceptance):
    if acceptance is None:
        return None
    record = acceptance["episodes"].get(meta.get("episode_id"))
    if record is None:
        return None
    fields = meta.get("task_metadata") or {}
    if (not isinstance(record, dict) or not isinstance(fields, dict)
            or record.get("source_sha256") != source_digest(path)
            or any(record.get(key) != fields.get(key) or not isinstance(record.get(key), str)
                   for key in ("arm_mode", "calibration_version", "data_convention_version"))
            or not isinstance(record.get("reviewed_by"), str) or not record["reviewed_by"].strip()
            or type(record.get("reviewed_at_unix_ns")) is not int or record["reviewed_at_unix_ns"] <= 0
            or type(meta.get("stopped_at_unix_ns")) is not int
            or record["reviewed_at_unix_ns"] < meta.get("stopped_at_unix_ns", 0)
            or not isinstance(record.get("checks"), dict) or not record["checks"]
            or not set(record["checks"]).issubset(SOURCE_EVIDENCE_CHECKS)):
        fail("源导出验收未绑定当前 Episode 摘要、版本、执行臂及独立复核人")
    for key, check in record["checks"].items():
        if (not isinstance(check, dict) or check.get("status") != "verified"
                or not isinstance(check.get("evidence"), list) or not check["evidence"]):
            fail(f"{key} 源导出验收缺少 verified 状态或独立证据")
        for evidence in check["evidence"]:
            if (not isinstance(evidence, dict) or not isinstance(evidence.get("path"), str)
                    or not isinstance(evidence.get("sha256"), str) or len(evidence["sha256"]) != 64):
                fail(f"{key} 源导出验收证据路径或 SHA-256 无效")
            evidence_path = Path(evidence["path"])
            if not evidence_path.is_absolute():
                evidence_path = Path(acceptance["path"]).parent / evidence_path
            digest = hashlib.sha256()
            with evidence_path.open("rb") as stream:
                for block in iter(lambda: stream.read(1024 * 1024), b""):
                    digest.update(block)
            if digest.hexdigest() != evidence["sha256"]:
                fail(f"{key} 源导出验收证据 SHA-256 不匹配")
    return {"path": acceptance["path"], "sha256": acceptance["sha256"], "record": record}


def stamp(message):
    value = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
    if value <= 0 or message.header.stamp.nanosec >= 1_000_000_000:
        fail("Header 时间戳无效或非 Unix 纳秒")
    return value


def stamp_value(value):
    timestamp = value.sec * 1_000_000_000 + value.nanosec
    if timestamp <= 0 or not 0 <= value.nanosec < 1_000_000_000:
        fail("CAN 来源时间戳无效")
    return timestamp


def vector(message, topic, allow_negative_gripper=False):
    names = list(message.joint_names if topic in CAN_STATES.values() or topic in CAN_ACTIONS.values()
                 else message.name)
    if len(names) != len(set(names)) or set(names) != set(JOINTS) or len(message.position) != len(names):
        fail(f"{topic}: 必须恰有 joint1..joint6、gripper 和对应的 7 个 position")
    by_name = dict(zip(names, message.position))
    values = np.array([by_name[name] for name in JOINTS], dtype=np.float32)
    if not np.isfinite(values).all() or (values[6] < 0 and not allow_negative_gripper):
        fail(f"{topic}: 位置非有限数或夹爪开口为负")
    return values


def can_vector(message, topic, max_can_skew_ns, gripper_calibration=None, *, raw_signed_gripper=False,
               gripper_space="zero-corrected"):
    if gripper_space not in ("raw", "zero-corrected"):
        fail("gripper_space 必须为 raw 或 zero-corrected")
    arm, kind = topic.split("/")[2:]
    if (message.source_topic != f"/piper_direct/{arm}/{kind}"
            or message.header.frame_id != f"can_{arm}"
            or list(message.source_can_ids) != CAN_IDS[kind]):
        fail(f"{topic}: CAN 来源话题、接口或 ID 不符")
    values = vector(message, topic, allow_negative_gripper=(gripper_calibration is not None
                                                           or raw_signed_gripper or gripper_space == "raw"))
    flags = []
    if any(message.missing):
        flags.append("missing")
    if any(message.stale):
        flags.append("stale")
    if message.time_inconsistent:
        flags.append("time_inconsistent")
    if not message.gripper_mapping_verified and gripper_calibration is None:
        flags.append("夹爪映射未核实")
    # The explicit mapping correction only explains valid=false when the original
    # publisher also declared its gripper mapping unverified. Keep both raw flags.
    if not message.valid and (message.gripper_mapping_verified or gripper_calibration is None):
        flags.append("valid=false")
    if flags:
        raise InvalidFrame(f"{topic}: {','.join(flags)}")
    timestamps = [stamp_value(value) for value in message.source_stamps]
    if max(timestamps) != stamp(message) or max(timestamps) - min(timestamps) > max_can_skew_ns:
        raise InvalidFrame(f"{topic}: Header 与四帧来源时间不一致或超窗")
    if gripper_calibration is not None and gripper_space == "zero-corrected":
        setting = gripper_calibration["streams"][topic]
        corrected = float(values[6]) - setting["closed_reference"]
        if abs(corrected) < 1e-6:
            corrected = 0.0
        bounds = gripper_calibration["valid_range"]
        values[6] = min(bounds["max"], max(bounds["min"], corrected))
    return values, timestamps


def load_gripper_calibration(path):
    data = json.loads(path.read_text(encoding="utf-8"))
    if (data.get("schema_version") != 1 or data.get("unit") != "m"
            or data.get("direction") != "opening_increases_value"
            or data.get("valid_range") != {"min": 0.0, "max": 0.1}
            or data.get("arm_mapping") != {
                arm: {"master_target": CAN_ACTIONS[arm], "slave_feedback": CAN_STATES[arm]}
                for arm in ("left", "right")}
            or set(data.get("streams", {})) != set((*CAN_STATES.values(), *CAN_ACTIONS.values()))):
        fail("采集映射配置的左右主从话题、夹爪单位、范围或四路话题无效")
    for setting in data["streams"].values():
        if (not isinstance(setting, dict)
                or not math.isfinite(setting.get("closed_reference", float("nan")))
                or not math.isfinite(setting.get("observed_open", float("nan")))
                or setting["observed_open"] <= setting["closed_reference"]):
            fail("夹爪采集标定端点无效")
    return data


def image(message, topic, materialize, spool_dir=None):
    if (message.encoding != "rgb8" or message.width != 640 or message.height != 480
            or message.is_bigendian or message.step != 640 * 3
            or len(message.data) != 480 * 640 * 3 or not message.header.frame_id):
        fail(f"{topic}: 需要带 frame_id 的 640×480 连续 rgb8 图像")
    if spool_dir is not None:
        path = spool_dir / f"{hashlib.sha256(topic.encode()).hexdigest()[:12]}_{stamp(message)}.rgb"
        path.write_bytes(message.data.tobytes())
        return path
    return np.frombuffer(message.data, dtype=np.uint8).reshape(480, 640, 3).copy() if materialize else None


def normalize_hold_segments(meta):
    """Read explicit operator hold records; never infer hold from source silence."""
    policy = meta.get("hold_policy") or {}
    if not isinstance(policy, dict):
        fail("hold_policy 必须为对象")
    try:
        max_hold_ns = int(float(policy.get("max_hold_sec", 10.0)) * 1_000_000_000)
        anchor_gap_ns = int(float(policy.get("anchor_max_gap_sec", 2.0)) * 1_000_000_000)
    except (TypeError, ValueError) as error:
        fail(f"hold_policy 时间参数无效：{error}")
    if max_hold_ns <= 0 or anchor_gap_ns <= 0:
        fail("hold_policy 时间参数必须为正")
    segments = []
    for item in meta.get("hold_segments") or []:
        if not isinstance(item, dict):
            fail("hold_segments 项必须为对象")
        start_ns, end_ns = item.get("start_unix_ns"), item.get("end_unix_ns")
        if type(start_ns) is not int or type(end_ns) is not int or end_ns <= start_ns:
            fail("保持段缺少有效起止时间")
        if item.get("source") != "operator_annotation":
            fail("保持段来源必须为 operator_annotation")
        if not isinstance(item.get("hold_id"), str) or not item["hold_id"]:
            fail("保持段缺少 hold_id")
        segments.append({"hold_id": item["hold_id"], "start_ns": start_ns, "end_ns": end_ns,
                         "source": item["source"], "skill": item.get("skill"),
                         "intent": item.get("intent"), "end_reason": item.get("end_reason")})
    segments.sort(key=lambda item: item["start_ns"])
    for left, right in zip(segments, segments[1:]):
        if right["start_ns"] < left["end_ns"]:
            fail("保持段互相重叠")
    return segments, max_hold_ns, anchor_gap_ns


def merge_intervals(intervals):
    merged = []
    for begin, end in sorted(intervals):
        if merged and begin <= merged[-1][1] + 1:
            merged[-1] = (merged[-1][0], max(merged[-1][1], end))
        else:
            merged.append((begin, end))
    return merged


def completion_reference_ns(marker):
    """Keep the image identity separate from its asynchronous causal bundle reference."""
    header = marker.get("header_stamp_ns")
    reference = marker.get("alignment_reference_timestamp_ns",
                           (marker.get("source_validation") or {}).get("alignment_reference_timestamp_ns", header))
    if (type(header) is not int or type(reference) is not int or reference < header
            or reference - header > 40_000_000
            or (reference != header and marker.get("source_topic") != CAMERAS["top_rgb"])):
        fail("顶部完成帧与同步组参考时刻须为真实时间戳，偏差不得超过 40 ms")
    return reference


def read_episode(path, arms, fps, max_age_ns, jitter_ns, materialize=False, spool_dir=None,
                 input_format="joint-state", max_can_skew_ns=30_000_000,
                 max_camera_gap_ns=100_000_000, max_camera_skew_ns=30_000_000,
                 extra_frame_topics=(), max_source_skew_ns=None, gripper_calibration=None,
                 extract_valid_segments=False, require_training_contract=True, source_acceptance=None,
                 action_source="master_target",
                 _metadata_override=None, _reader_factory=None, _deserialize=None,
                 _raw_signed_gripper=False, completion_header_range=None,
                 gripper_space="zero-corrected", purpose="legacy_unlabeled",
                 _task_start_at_ready=False, control_mode=None, effort_action_source=None):
    if gripper_space not in ("raw", "zero-corrected"):
        fail("gripper_space 必须为 raw 或 zero-corrected")
    if gripper_space == "raw" and input_format != "can-vector":
        fail("原始有符号夹爪导出必须使用 can-vector 来源")
    if action_source not in ACTION_PROVENANCE:
        fail(f"action_source 无效：{action_source}")
    if _raw_signed_gripper and (_metadata_override is None or require_training_contract
                               or materialize or spool_dir is not None or source_acceptance is not None):
        fail("有符号夹爪原值仅可用于不授予导出资格的只读完成帧检查")
    metadata_path = path / "episode.json"
    if not metadata_path.is_file() or not (path / "bag" / "metadata.yaml").is_file():
        fail(f"{path}: 缺少 episode.json 或 bag/metadata.yaml")
    meta = json.loads(metadata_path.read_text(encoding="utf-8"))
    if _metadata_override is not None:
        if require_training_contract or materialize or spool_dir is not None or source_acceptance is not None:
            fail("停止后元数据覆盖仅可用于不授予导出资格的只读完成帧检查")
        meta = dict(_metadata_override)
    declared_mode = (meta.get('task_metadata') or {}).get('control_mode', 'position')
    control_mode = declared_mode if control_mode is None else control_mode
    fields = meta.get('task_metadata') or {}
    effort_action_source = recorded_effort_source(fields) if effort_action_source is None else effort_action_source
    spec = control_spec(control_mode, arms, effort_action_source)
    if declared_mode == 'position_effort' and control_mode != declared_mode:
        fail('位置/力矩 Episode 不可隐式降级为纯位置')
    if control_mode == 'position_effort' and input_format != 'can-vector':
        fail('位置/力矩导出必须使用 can-vector 及原始 CAN 力矩来源')
    if _task_start_at_ready and (_metadata_override is None or meta.get("mode") != "task"):
        fail("完整任务就绪网格仅可用于不授予导出资格的只读任务检查")
    binding = (meta.get("task_metadata") or {}).get("gripper_calibration_evidence")
    if binding and not _raw_signed_gripper:
        if gripper_calibration is None:
            fail("本 Episode 已绑定夹爪零点；请用 --gripper-calibration 指定该标定资产")
        settings_hash = hashlib.sha256(json.dumps(gripper_calibration, sort_keys=True,
                                                separators=(",", ":")).encode()).hexdigest()
        if not isinstance(binding, dict) or settings_hash != binding.get("settings_sha256"):
            fail("夹爪标定与录制时绑定的零点不一致，拒绝混用标定版本")
    hold_segments, hold_max_ns, hold_anchor_gap_ns = normalize_hold_segments(meta)
    if action_source != "master_target" and hold_segments:
        fail("follower_next_state 不接受保持段；从臂反馈本身就是连续动作来源")
    expected_mode = "BIMANUAL" if len(arms) == 2 else arms[0].upper()
    if meta.get("schema_version") not in (1, 2) or meta.get("state") != "saved":
        fail(f"{path}: 仅接受 schema_version=1/2 且 state=saved 的 Episode")
    acceptance = source_acceptance_for_episode(path, meta, source_acceptance)
    accepted_checks = set(acceptance["record"]["checks"]) if acceptance else set()
    camera_acceptance = None
    if require_training_contract and ("calibration" not in accepted_checks
            or (meta.get("task_metadata") or {}).get("camera_source_profile")):
        camera_acceptance = episode_profile_acceptance(
            path, meta, _deserialize or (TYPESTORE.deserialize_cdr if TYPESTORE else None))
    if camera_acceptance:
        accepted_checks.add("calibration")
    contract_reasons = training_contract_reasons(meta, expected_mode, accepted_checks, action_source)
    if require_training_contract and contract_reasons:
        fail(f"{path}: {'；'.join(contract_reasons)}")
    meta["_source_export_acceptance"] = acceptance
    meta["_camera_profile_acceptance"] = camera_acceptance
    task = episode_language_instruction(meta)
    if input_format not in ("joint-state", "can-vector"):
        fail("input_format 无效")
    if extract_valid_segments and input_format != "can-vector":
        fail("连续有效片段提取仅适用于 can-vector")
    if extract_valid_segments and max_source_skew_ns is None:
        fail("连续有效片段提取必须显式指定 RGB、状态与示教目标 Header 的总体同步阈值")
    start, stop = meta.get("started_at_unix_ns"), meta.get("stopped_at_unix_ns")
    if type(start) is not int or type(stop) is not int or start <= 0 or stop <= start:
        fail(f"{path}: Episode 录制区间无效")
    if _task_start_at_ready:
        ready = meta.get("ready_at_unix_ns", start)
        if type(ready) is not int or not start <= ready < stop:
            fail("完整任务就绪时刻不在录制区间内")
        start = ready
        meta["_task_start_ns"] = start
    if purpose == "complete_task":
        label, reasons = complete_task_label(meta)
        if reasons:
            fail("；".join(reasons))
        if meta["task_metadata"].get("action_source") != action_source:
            fail("complete_task 的显式 action_source 与请求不一致")
        start = max(start, meta.get("ready_at_unix_ns", start))
        stop = completion_reference_ns(label["completion_frame"])
        if stop <= start:
            fail("完整任务完成帧早于录制就绪时刻")
        if arms != ["left", "right"] or fps != 10 or input_format != "can-vector":
            fail("complete_task 必须使用 BIMANUAL、can-vector、10 Hz")
        extract_valid_segments = True
        if max_source_skew_ns is None or not 0 < max_source_skew_ns <= 40_000_000:
            fail("complete_task 必须指定不大于 40 ms 的总体同步阈值")
        if not 0 <= max_camera_skew_ns <= 40_000_000:
            fail("complete_task 相机同步阈值不得大于 40 ms")
        # 完整任务的最终门禁为严格 <40 ms。候选搜索也使用同一边界，
        # 使恰好40 ms的最新组合退回到窗口内更早的合格真实组合。
        max_camera_skew_ns = min(max_camera_skew_ns, 39_999_999)
        max_source_skew_ns = min(max_source_skew_ns, 39_999_999)
        meta["_task_start_ns"] = start
    state_topics = CAN_STATES if input_format == "can-vector" else STATES
    if action_source != "master_target" and input_format != "can-vector":
        fail("follower_next_state 仅适用于 can-vector")
    action_topics = ((CAN_STATES if action_source == "follower_next_state" else CAN_ACTIONS)
                     if input_format == "can-vector" else ACTIONS)
    camera_topics = [CAMERAS["top_rgb"], *(CAMERAS[f"{arm}_wrist_rgb"] for arm in arms)]
    vector_topics = list(dict.fromkeys([*(state_topics[arm] for arm in arms),
                                        *(action_topics[arm] for arm in arms)]))
    diagnostic_topics = {f"/piper_direct/{arm}/diagnostics" for arm in arms} if input_format == "can-vector" else set()
    transport_diagnostics = {}
    if set(extra_frame_topics) & set(vector_topics):
        fail("完成帧必须引用相机 Image 话题")
    effort_topics = ({f'/piper_direct/{arm}/{kind}': (arm, kind)
                      for arm in arms for kind in (('master_target', 'slave_feedback')
                        if effort_action_source == 'command' else ('slave_feedback',))}
                     if control_mode == 'position_effort' else {})
    needed = {*camera_topics, *vector_topics, *extra_frame_topics, *effort_topics}
    streams = {topic: [] for topic in needed}
    effort_events = {topic: [] for topic in effort_topics}
    raw_vectors = {topic: {} for topic in vector_topics}
    vector_quality = {topic: {} for topic in vector_topics}
    raw_quality = {topic: {} for topic in vector_topics}
    valid_by_header = {topic: {} for topic in vector_topics}
    rejected_vectors = Counter()
    reader_factory = _reader_factory or Reader
    if reader_factory is None:
        fail("离线转换需要 rosbags；录制端完成帧检查须显式使用 ROS 只读解码器")
    deserialize = _deserialize or TYPESTORE.deserialize_cdr
    with reader_factory(path / "bag") as reader:
        connections = [conn for conn in reader.connections if conn.topic in needed | diagnostic_topics]
        found = {conn.topic for conn in connections}
        if not needed <= found:
            fail(f"{path}: 缺少话题 {sorted(needed - found)}")
        for conn in connections:
            expected_type = (DIRECT_TYPE if conn.topic in effort_topics else
                             "std_msgs/msg/String" if conn.topic in diagnostic_topics else
                             "sensor_msgs/msg/Image" if conn.topic in extra_frame_topics else TYPES[conn.topic])
            if conn.msgtype != expected_type or conn.ext.serialization_format != "cdr":
                fail(f"{conn.topic}: 消息类型或序列化格式不符")
        for conn, _, raw in reader.messages(connections=connections):
            message = deserialize(raw, conn.msgtype)
            if conn.topic in diagnostic_topics:
                try:
                    data = json.loads(message.data)
                except (TypeError, json.JSONDecodeError) as error:
                    fail(f"{conn.topic}: 无效 CAN 传输诊断：{error}")
                if (not isinstance(data, dict) or data.get("schema_version") != "piper_direct_can_diagnostics/1"
                        or type(data.get("stamp_ns")) is not int
                        or data.get("channel") != "can_" + conn.topic.split("/")[2]
                        or not isinstance(data.get("streams"), dict)
                        or type(data.get("capture_failed")) is not bool):
                    fail(f"{conn.topic}: CAN 传输诊断格式或实体归属无效")
                if not start <= data["stamp_ns"] <= stop:
                    continue
                for kind in ("master_target", "slave_feedback"):
                    counters = data["streams"].get(kind)
                    if not isinstance(counters, dict) or any(
                            type(counters.get(key)) is not int or counters[key] < 0
                            for key in ("overflow", "publish_errors", "shutdown_discarded")):
                        fail(f"{conn.topic}: CAN 传输诊断缺少完整损失计数")
                    if any(counters[key] for key in ("overflow", "publish_errors", "shutdown_discarded")):
                        fail(f"{conn.topic}: CAN 队列溢出、发布失败或退出丢帧，拒绝不完整来源")
                if data["capture_failed"]:
                    fail(f"{conn.topic}: CAN 接收/发布通路已标记采集失败：{data.get('error')}")
                previous = transport_diagnostics.get(conn.topic)
                if previous and previous["last"]["stamp_ns"] > data["stamp_ns"]:
                    fail(f"{conn.topic}: CAN 传输诊断时间倒退")
                peaks = previous["peaks"] if previous else {}
                for kind in ("master_target", "slave_feedback"):
                    counters = data["streams"][kind]
                    kind_peaks = peaks.setdefault(kind, {})
                    for key in ("interval_max_kernel_to_app_ms", "interval_max_queue_wait_ms",
                                "interval_max_publish_call_ms", "max_kernel_to_app_ms",
                                "max_queue_wait_ms", "max_publish_call_ms"):
                        value = counters.get(key)
                        if isinstance(value, (int, float)) and value > kind_peaks.get(key, 0):
                            kind_peaks[key] = value
                transport_diagnostics[conn.topic] = {
                    "observations": (previous["observations"] if previous else 0) + 1,
                    "last": data, "peaks": peaks}
                continue
            timestamp, topic = stamp(message), conn.topic
            error = None
            if topic in effort_topics:
                arm, kind = effort_topics[topic]
                expected_id = 0x159 if kind == 'master_target' else 0x2A8
                if message.can_id != expected_id:
                    continue
                payload = bytes(message.raw_data)
                if len(payload) != 8 or message.header.frame_id != 'can_' + arm:
                    fail(f'{topic}: 夹爪原始帧或 CAN 接口归属无效')
                value = int.from_bytes(payload[4:6], 'big', signed=kind == 'slave_feedback') / 1000
                if (not math.isfinite(message.gripper_effort_nm)
                        or not math.isclose(value, message.gripper_effort_nm, abs_tol=1e-9)
                        or not math.isclose(int.from_bytes(payload[:4], 'big', signed=True) * 1e-6,
                                            message.gripper_position_m, abs_tol=1e-9)
                        or payload[6] != message.gripper_status):
                    fail(f'{topic}: 力矩/位置/状态与原始 CAN 字节不一致')
                valid = (0 <= value <= 5 and payload[6:] == bytes((1, 0))
                         and message.gripper_set_zero == payload[7])
                effort_events[topic].append((timestamp, value, valid) if kind == 'master_target'
                                             else (timestamp, int(payload[6])))
                can_stamps = None
            elif topic in camera_topics:
                value, can_stamps = image(message, topic, materialize, spool_dir), None
            elif topic in extra_frame_topics:
                value, can_stamps = None, None
            elif input_format == "can-vector":
                # Flags can change as an unchanged Header is republished during a
                # pause. Compare the source payload separately from those flags.
                source_payload = (list(message.joint_names), list(message.position),
                                  [(item.sec, item.nanosec) for item in message.source_stamps])
                previous = raw_vectors[topic].setdefault(timestamp, source_payload)
                if source_payload != previous:
                    fail(f"{path}: {topic} 同一 Header 时间对应冲突向量")
                raw_quality[topic][timestamp] = {
                    "missing": list(map(bool, message.missing)),
                    "stale": list(map(bool, message.stale)),
                    "time_inconsistent": bool(message.time_inconsistent),
                    "raw_valid": bool(message.valid),
                    "gripper_mapping_verified": bool(message.gripper_mapping_verified)}
                try:
                    value, can_stamps = can_vector(message, topic, max_can_skew_ns, gripper_calibration,
                                                   raw_signed_gripper=_raw_signed_gripper,
                                                   gripper_space=gripper_space)
                    # The next-state action for the last state may be one grid
                    # period after the Episode's logical stop.
                    source_stop = stop
                    if action_source == "follower_next_state" and topic in action_topics.values():
                        source_stop += round(1_000_000_000 / fps)
                    if min(can_stamps) < meta["started_at_unix_ns"] or max(can_stamps) > source_stop:
                        raise InvalidFrame(f"{topic}: CAN 来源时间不在 Episode 录制区间内")
                except InvalidFrame as exception:
                    if not extract_valid_segments:
                        raise
                    error = str(exception)
                    value, can_stamps = None, None
                    rejected_vectors[(topic, timestamp, error)] += 1
                if error is None:
                    valid_by_header[topic].setdefault(timestamp, (value, can_stamps))
                    vector_quality[topic][timestamp] = {
                        "raw_valid": bool(message.valid),
                        "raw_gripper_mapping_verified": bool(message.gripper_mapping_verified),
                        "raw_missing": list(map(bool, message.missing)),
                        "raw_stale": list(map(bool, message.stale)),
                        "raw_time_inconsistent": bool(message.time_inconsistent),
                        "gripper_calibration_applied": (gripper_calibration is not None
                                                        and gripper_space == "zero-corrected"),
                        "gripper_space": gripper_space}
            else:
                value, can_stamps = vector(message, topic), None
            streams[topic].append((timestamp, value, can_stamps, error))
    for topic in found & diagnostic_topics:
        if topic not in transport_diagnostics:
            fail(f"{topic}: 缺少录制区间内的 CAN 传输诊断")
    for topic, values in streams.items():
        if not values:
            if topic in effort_topics and effort_topics[topic][1] == 'master_target':
                continue  # 有话题但没有指令时保留未知掩码，不伪造力矩。
            fail(f"{path}: {topic} 没有消息")
        if any(a[0] > b[0] for a, b in zip(values, values[1:])):
            fail(f"{path}: {topic} 的 Header 时间戳倒退")
        if input_format == "can-vector" and topic in vector_topics:
            deduplicated = [values[0]]
            for item in values[1:]:
                if item[0] == deduplicated[-1][0]:
                    # A repeated Header may be published again after the source
                    # stops.  Keep the observation that was valid at its own
                    # source time; current expiration is checked separately by
                    # the age limit at each sampled frame.
                    if deduplicated[-1][3] is not None and item[3] is None:
                        deduplicated[-1] = item
                    elif deduplicated[-1][3] is None and item[3] is not None:
                        continue
                    else:
                        deduplicated[-1] = item
                else:
                    deduplicated.append(item)
            streams[topic] = values = deduplicated
        if any(a[0] >= b[0] for a, b in zip(values, values[1:])):
            fail(f"{path}: {topic} 的 Header 时间戳重复或倒退")
    valid_actions = {}
    valid_action_indexes = {}
    if input_format == "can-vector":
        for topic in (action_topics[arm] for arm in arms):
            valid_actions[topic] = [(timestamp, value, can_stamps)
                                    for timestamp, (value, can_stamps)
                                    in sorted(valid_by_header[topic].items())]
            valid_action_indexes[topic] = [item[0] for item in valid_actions[topic]]
    camera_gaps = {topic: max((right[0] - left[0] for left, right in zip(streams[topic], streams[topic][1:])),
                              default=0) for topic in camera_topics}
    for topic, gap in camera_gaps.items():
        if gap > max_camera_gap_ns and not extract_valid_segments:
            fail(f"{path}: {topic} 的 RGB Header 间隔 {gap} ns 超过连续性阈值")
    period = 1_000_000_000 / fps
    action_period_ns = round(period)
    if input_format == "can-vector":
        first = max(streams[action_topics[arm]][0][0] for arm in arms)
        last = min(streams[action_topics[arm]][-1][0] for arm in arms)
        if extract_valid_segments:
            first, last = max(start, first), min(last, stop)
        action_times = [first + round(index * period) for index in range(max(0, int((last - first) / period) + 1))]
    else:
        action_times = [item[0] for item in streams[action_topics[arms[0]]]]
    if len(action_times) < 2 and not extract_valid_segments:
        fail(f"{path}: 至少需要两帧示教动作")
    if action_times and (action_times[0] < start or action_times[-1] > stop):
        fail(f"{path}: 动作 Header 时间不在 Episode 录制区间内")
    if input_format == "joint-state":
        for index, timestamp in enumerate(action_times):
            if abs((timestamp - action_times[0]) - index * period) > jitter_ns:
                fail(f"{path}: 示教动作时间戳不符合 {fps} FPS，帧 {index}")
        for arm in arms[1:]:
            other = streams[action_topics[arm]]
            if len(other) != len(action_times) or any(abs(item[0] - ref) > jitter_ns for item, ref in zip(other, action_times)):
                fail(f"{path}: 左右示教动作未同步")
    indexes = {topic: [item[0] for item in values] for topic, values in streams.items()}
    effort_labels = {arm: EffortLabels(effort_events[f'/piper_direct/{arm}/master_target'],
                                       effort_events[f'/piper_direct/{arm}/slave_feedback'], max_age_ns)
                     for arm in arms} if effort_topics and effort_action_source == 'command' else {}
    effort_status = {topic: dict(effort_events[topic]) for topic in effort_topics
                     if effort_topics[topic][1] == 'slave_feedback'}

    def hold_at(timestamp):
        for segment in hold_segments:
            held_end = min(segment["end_ns"], segment["start_ns"] + hold_max_ns)
            if segment["start_ns"] <= timestamp <= held_end:
                return segment
        return None

    def hold_action(topic, timestamp, segment):
        """Return the last explicit operator-held target, never a fabricated value."""
        anchor_index = bisect_right(valid_action_indexes[topic], segment["start_ns"]) - 1
        if anchor_index < 0:
            raise InvalidFrame(f"{topic}: 保持段前没有有效主目标")
        anchor_time, anchor_value, anchor_can = valid_actions[topic][anchor_index]
        if segment["start_ns"] - anchor_time > hold_anchor_gap_ns:
            raise InvalidFrame(f"{topic}: 保持段开始前最后有效主目标过旧")
        latest_index = bisect_right(indexes[topic], timestamp) - 1
        if latest_index < 0:
            raise InvalidFrame(f"{topic}: 保持段内没有原始向量")
        latest = streams[topic][latest_index]
        anchor_raw = raw_vectors[topic].get(anchor_time)
        latest_raw = raw_vectors[topic].get(latest[0])
        if (anchor_raw is None or latest_raw is None
                or not np.array_equal(np.asarray(anchor_raw[1]), np.asarray(latest_raw[1]))):
            raise InvalidFrame(f"{topic}: 保持段内过时向量与最后有效目标不一致")
        quality = raw_quality[topic].get(latest[0], {})
        return anchor_time, anchor_value, anchor_can, {
            "hold_id": segment["hold_id"], "source": segment["source"],
            "anchor_header_ns": anchor_time, "stale_header_ns": latest[0],
            "stale_flags": list(quality.get("stale", [])),
            "hold_start_ns": segment["start_ns"], "hold_end_ns": segment["end_ns"]}

    def preceding(topic, timestamp, allow_hold=False, hold_timestamp=None, allow_after_stop_ns=0):
        index = bisect_right(indexes[topic], timestamp) - 1
        segment = hold_at(timestamp if hold_timestamp is None else hold_timestamp) if allow_hold else None
        age_limit = min(max_age_ns, max_camera_gap_ns) if extract_valid_segments and topic in camera_topics else max_age_ns
        if index < 0 or timestamp - indexes[topic][index] > age_limit:
            if segment is not None:
                return hold_action(topic, timestamp if hold_timestamp is None else hold_timestamp, segment)
            raise InvalidFrame(f"{path}: {topic} 在动作时间 {timestamp} 前缺帧或超窗")
        item = streams[topic][index]
        if segment is not None and item[0] < segment["start_ns"]:
            # The explicit hold starts after this observation; reuse the last
            # valid absolute target instead of rejecting the frame on skew.
            return hold_action(topic, timestamp if hold_timestamp is None else hold_timestamp, segment)
        if item[3] is not None:
            if segment is not None:
                return hold_action(topic, timestamp if hold_timestamp is None else hold_timestamp, segment)
            raise InvalidFrame(item[3])
        if not start <= item[0] <= stop + allow_after_stop_ns:
            raise InvalidFrame(f"{path}: {topic} 的 Header 时间不在 Episode 录制区间内")
        return item[:3] + (None,)

    # Intersect continuous source coverage before sampling. An invalid source
    # between two grid points must still break the sequence.
    domains = [(start, stop)]
    if extract_valid_segments:
        for topic in (*camera_topics, *vector_topics):
            limit = min(max_age_ns, max_camera_gap_ns) if topic in camera_topics else max_age_ns
            intervals, current, previous_stamp = [], None, None
            for timestamp, _, _, error in streams[topic]:
                if error is not None:
                    if current:
                        intervals.append((current[0], min(current[1], timestamp - 1)))
                    current, previous_stamp = None, None
                    continue
                if current is not None and timestamp - previous_stamp <= limit:
                    current = (current[0], timestamp + limit)
                else:
                    if current:
                        intervals.append(current)
                    current = (timestamp, timestamp + limit)
                previous_stamp = timestamp
            if current:
                intervals.append(current)
            if input_format == "can-vector" and topic in action_topics.values():
                for segment in hold_segments:
                    anchor_index = bisect_right(valid_action_indexes[topic], segment["start_ns"]) - 1
                    if anchor_index < 0:
                        continue
                    anchor_time = valid_actions[topic][anchor_index][0]
                    if segment["start_ns"] - anchor_time > hold_anchor_gap_ns:
                        continue
                    held_end = min(segment["end_ns"], segment["start_ns"] + hold_max_ns)
                    intervals.append((max(anchor_time, start), min(held_end, stop)))
            intervals = merge_intervals(intervals)
            domains = [(max(a, c), min(b, d)) for a, b in domains for c, d in intervals
                       if max(a, c) <= min(b, d)]
    domain_starts = [a for a, _ in domains]

    def domain_at(timestamp):
        index = bisect_right(domain_starts, timestamp) - 1
        return index if index >= 0 and timestamp <= domains[index][1] else None

    def build_aligned_frame(timestamp, index=None, reference=None, camera_selection=None):
        reference = timestamp if reference is None else reference
        follower_action = action_source == "follower_next_state"
        action_reference = reference + action_period_ns if follower_action else reference
        source_stamps, can_sources = {}, {}
        action_source_stamps, action_can_sources = {}, {}
        actions, states = [], []
        hold_actions = {}
        if follower_action:
            for arm in arms:
                topic = state_topics[arm]
                actual, value, can_stamps, _ = preceding(topic, reference)
                if actual > reference:
                    raise InvalidFrame(f"{topic}: 来源 Header 晚于图像组参考时刻")
                source_stamps[topic] = actual
                if can_stamps is not None:
                    can_sources[topic] = can_stamps
                states.append(value)
            for arm in arms:
                topic = action_topics[arm]
                # The last state's action is the next observed state, which may
                # be up to one grid period after the logical Episode stop.
                actual, value, can_stamps, _ = preceding(
                    topic, action_reference, allow_after_stop_ns=action_period_ns)
                if actual > action_reference:
                    raise InvalidFrame(f"{topic}: 下一状态 Header 晚于动作参考时刻")
                if actual <= source_stamps[topic]:
                    raise InvalidFrame(f"{topic}: 下一状态反馈没有前进，不能作为下一时刻动作")
                action_source_stamps[topic] = actual
                if can_stamps is not None:
                    action_can_sources[topic] = can_stamps
                actions.append(value)
        else:
            for topics, target in ((action_topics, actions), (state_topics, states)):
                for arm in arms:
                    topic = topics[arm]
                    if topics is action_topics and input_format == "joint-state":
                        actual, value, can_stamps = streams[topic][index][:3]
                        hold = None
                    else:
                        actual, value, can_stamps, hold = preceding(
                            topic, reference, allow_hold=topics is action_topics,
                            hold_timestamp=timestamp)
                    if input_format == "can-vector" and actual > reference:
                        raise InvalidFrame(f"{topic}: 来源 Header 晚于图像组参考时刻")
                    source_stamps[topic] = actual
                    if can_stamps is not None:
                        can_sources[topic] = can_stamps
                    target.append(value)
                    if hold is not None:
                        hold_actions[topic] = hold
        if len({item["hold_id"] for item in hold_actions.values()}) > 1:
            raise InvalidFrame(f"{path}: 同一帧包含多个保持段")
        hold_info = None
        if hold_actions:
            hold_info = dict(next(iter(hold_actions.values())))
            hold_info["arms"] = sorted(topic.split("/")[2] for topic in hold_actions)
        effort_proofs = {}
        if effort_topics:
            state_efforts, action_efforts, effort_masks = [], [], []
            for arm in arms:
                topic = f'/piper_direct/{arm}/slave_feedback'
                feedback_stamp = can_sources[state_topics[arm]][3]
                actual, value, _, _ = preceding(topic, feedback_stamp)
                # 观测力矩必须来自与夹爪位置相同的反馈帧，不能拼入较新的反馈。
                if actual != can_sources[state_topics[arm]][3]:
                    raise InvalidFrame(f'{topic}: 力矩与位置不是同一原始夹爪反馈帧')
                state_efforts.append(value)
                if effort_action_source == 'command':
                    command_reference = action_reference if follower_action else can_sources[action_topics[arm]][3]
                    value, proof = effort_labels[arm].at(command_reference)
                else:
                    target_ref = reference + action_period_ns
                    target_stamp = action_can_sources[state_topics[arm]][3] if follower_action else target_ref
                    try:
                        at, value, _, _ = preceding(topic, target_stamp, allow_after_stop_ns=action_period_ns)
                        status = effort_status[topic][at]
                        valid = (0 <= target_ref-at <= max_age_ns and not status & 0x3f and bool(status & 0x40)
                                 and (not follower_action or at == target_stamp))
                        proof = {'valid':valid,'target_feedback_stamp_ns':at,'effort_reference_ns':target_ref,
                                 'reason':'从臂下一时刻实测力矩' if valid else '下一时刻从臂夹爪反馈失能、故障或超窗'}
                    except InvalidFrame:
                        value, proof = 0., {'valid':False,'reason':'缺少下一时刻从臂力矩反馈'}
                    if not proof['valid']:value=0.
                proof['observation_feedback_stamp_ns'] = feedback_stamp
                effort_proofs[arm] = proof
                action_efforts.append(value)
                effort_masks.append(float(proof['valid']))
            states.append(np.asarray(state_efforts, dtype=np.float32))
            actions.append(np.asarray(action_efforts, dtype=np.float32))
        frame = {"task": task, "observation.state": np.concatenate(states),
                 "action": np.concatenate(actions), "__source_header_ns__": source_stamps,
                 "__action_source_header_ns__": action_source_stamps,
                 "__source_can_stamps_ns__": can_sources,
                 "__action_source_can_stamps_ns__": action_can_sources,
                 "__target_timestamp_ns__": timestamp,
                 "__action_target_timestamp_ns__": action_reference,
                 "__hold__": hold_info,
                 "__source_vector_quality__": {topic: vector_quality[topic][source_stamps[topic]]
                     for topic in vector_topics if topic in source_stamps} if input_format == "can-vector" else {},
                 "__action_source_vector_quality__": {topic: vector_quality[topic][action_source_stamps[topic]]
                     for topic in action_source_stamps if topic in vector_quality} if follower_action and input_format == "can-vector" else {}}
        if effort_topics:
            frame['action_mask'] = np.asarray([1.] * (7 * len(arms)) + effort_masks, dtype=np.float32)
            frame['__effort_provenance__'] = effort_proofs
        for camera in ("top_rgb", *(f"{arm}_wrist_rgb" for arm in arms)):
            topic = CAMERAS[camera]
            if camera_selection is None:
                observed_at, value, _, _ = preceding(topic, timestamp)
            else:
                observed_at, value, _, _ = streams[topic][camera_selection[topic]]
            source_stamps[CAMERAS[camera]] = observed_at
            frame[f"observation.images.{camera}"] = value
        camera_times = [source_stamps[topic] for topic in camera_topics]
        skew = max(camera_times) - min(camera_times)
        if skew > max_camera_skew_ns:
            raise InvalidFrame(f"{path}: RGB 之间的 Header 时间差 {skew} ns 超过同步阈值")
        fresh_sources = [stamp for topic, stamp in source_stamps.items()
                         if topic not in hold_actions]
        if input_format == "can-vector" and any(
                not 0 <= timestamp - source <= max_age_ns for source in fresh_sources):
            raise InvalidFrame(f"{path}: 图像组、状态或目标相对采样网格缺帧或超窗")
        source_skew = max(fresh_sources) - min(fresh_sources)
        if max_source_skew_ns is not None and source_skew > max_source_skew_ns:
            raise InvalidFrame(f"{path}: RGB、状态与示教目标 Header 总体时间差 {source_skew} ns 超过同步阈值")
        if follower_action:
            action_headers = list(action_source_stamps.values())
            if any(not 0 <= action_reference - source <= max_age_ns for source in action_headers):
                raise InvalidFrame(f"{path}: 下一状态反馈相对动作参考时刻缺帧或超窗")
            if max(action_headers) - min(action_headers) > max_can_skew_ns:
                raise InvalidFrame(f"{path}: 左右臂下一状态反馈 Header 时间差超过同步阈值")
        if input_format == "can-vector":
            frame["__alignment__"] = {
                "policy": FOLLOWER_ALIGNMENT_POLICY if follower_action else ALIGNMENT_POLICY,
                "reference_timestamp_ns": reference,
                "action_reference_timestamp_ns": action_reference,
                "action_source": action_source,
                "action_offset_ns": action_period_ns if follower_action else 0,
                "grid_lag_ns": timestamp - reference}
        return frame, skew, source_skew

    def aligned_frame(timestamp, index=None, required_camera=None):
        if input_format != "can-vector":
            return build_aligned_frame(timestamp, index)
        # Resample coherent, causal RGB bundles onto the unchanged fixed grid.
        # Action/state labels are sampled at the bundle's real Header reference;
        # every non-held source must also remain <= max_age from the grid.
        limit = min(max_age_ns, max_camera_gap_ns) if extract_valid_segments else max_age_ns
        failure = InvalidFrame(f"{path}: RGB 图像组在采样网格前缺帧或超窗")
        source_failure = None
        for reference, selection, selected in causal_rgb_candidates(indexes, camera_topics, timestamp, limit):
            if required_camera and required_camera[0] in selected and (
                    selected[required_camera[0]] != required_camera[1]):
                continue
            if max(selected.values()) - min(selected.values()) > max_camera_skew_ns:
                failure = InvalidFrame(f"{path}: RGB 之间的 Header 时间差超过同步阈值")
                continue
            try:
                frame = build_aligned_frame(timestamp, index, reference, selection)
                if extract_valid_segments and (domain_at(timestamp) is None
                                               or domain_at(reference) != domain_at(timestamp)):
                    raise InvalidFrame("图像组参考时刻与采样网格不在同一连续有效来源区间内")
                return frame
            except InvalidFrame as error:
                # A coherent RGB bundle reached the source checks. Preserve
                # its failure instead of masking it with an older bad bundle.
                if source_failure is None:
                    source_failure = error
        raise source_failure if source_failure is not None else failure

    frames, segments, rejected_frames = [], [], []
    max_selected_camera_skew = max_selected_source_skew = 0
    last_grid_index = last_domain = None
    for index, timestamp in enumerate(action_times):
        try:
            frame, skew, source_skew = aligned_frame(timestamp, index)
            if input_format == "can-vector" and frames and (
                    frame["__alignment__"]["reference_timestamp_ns"]
                    <= frames[-1]["__alignment__"]["reference_timestamp_ns"]):
                raise InvalidFrame("RGB 图像组重复或参考时刻倒退，不能重复计入连续示教")
            domain = domain_at(timestamp)
            if extract_valid_segments and domain is None:
                raise InvalidFrame("原始 Header 不在连续有效来源区间内")
        except InvalidFrame as error:
            if not extract_valid_segments:
                raise
            rejected_frames.append({"grid_index": index, "target_timestamp_ns": timestamp, "reason": str(error)})
            continue
        if last_grid_index != index - 1 or domain != last_domain:
            valid_start, valid_stop = domains[domain]
            if index:
                valid_start = max(valid_start, action_times[index - 1] + 1)
            segments.append({"segment_index": len(segments), "frames": 0,
                             "first_target_timestamp_ns": timestamp, "last_target_timestamp_ns": timestamp,
                             "valid_start_ns": valid_start, "valid_stop_ns": valid_stop})
        segment = segments[-1]
        segment["frames"] += 1
        segment["last_target_timestamp_ns"] = timestamp
        # A sampled alignment failure is also a boundary, even if every
        # individual source has continuous coverage.
        if index + 1 < len(action_times):
            segment["valid_stop_ns"] = min(domains[domain][1], action_times[index + 1] - 1)
        else:
            segment["valid_stop_ns"] = domains[domain][1]
        frame["__segment_index__"] = segment["segment_index"]
        frames.append(frame)
        last_grid_index, last_domain = index, domain
        max_selected_camera_skew = max(max_selected_camera_skew, skew)
        max_selected_source_skew = max(max_selected_source_skew, source_skew)
    for segment in segments:
        segment["window_count"] = max(0, segment["frames"] - ACTION_HORIZON + 1)
        segment["meets_16_step_window"] = segment["frames"] >= ACTION_HORIZON
    hold_frame_counts = Counter(frame["__hold__"]["hold_id"] for frame in frames
                                if frame.get("__hold__"))
    meta["_quality"] = {"camera_max_gap_ns": camera_gaps,
                        "camera_header_stats": {topic: header_rate_stats(indexes[topic])
                                                for topic in camera_topics},
                        "source_fps_policy": "independent_sources", "resample_fps": fps,
                        "transport_diagnostics": transport_diagnostics,
                        "alignment_policy": ((FOLLOWER_ALIGNMENT_POLICY if action_source == "follower_next_state"
                                              else ALIGNMENT_POLICY) if input_format == "can-vector"
                                             else "joint_state_grid"),
                        "action_source": action_source,
                        "max_grid_lag_ns": max((frame.get("__alignment__", {}).get("grid_lag_ns", 0)
                                                for frame in frames), default=0),
                        "max_selected_camera_skew_ns": max_selected_camera_skew,
                        "max_selected_source_skew_ns": max_selected_source_skew,
                        "aligned_frame_count": len(frames), "sampled_frame_count": len(action_times),
                        "segment_extraction": extract_valid_segments, "segments": segments,
                        "hold_segments": [{"hold_id": item["hold_id"],
                                           "start_unix_ns": item["start_ns"],
                                           "end_unix_ns": item["end_ns"],
                                           "source": item["source"],
                                           "max_hold_ns": hold_max_ns,
                                           "truncated": item["end_ns"] - item["start_ns"] > hold_max_ns,
                                           "aligned_frames": hold_frame_counts.get(item["hold_id"], 0)}
                                          for item in hold_segments],
                        "rejected_frames": rejected_frames,
                        "rejected_vector_messages": [{"topic": topic, "header_timestamp_ns": timestamp,
                            "reason": reason, "count": count}
                            for (topic, timestamp, reason), count in sorted(rejected_vectors.items())],
                        "training_contract_reasons": contract_reasons}
    meta["_camera_header_stamps"] = {topic: indexes[topic] for topic in (*camera_topics, *extra_frame_topics)}
    if extract_valid_segments:
        completion_segments = {}
        completion_errors = {}
        completion_proofs = {}
        completion_references = {
            (item.get("source_topic"), item.get("header_stamp_ns")): completion_reference_ns(item)
            for item in meta.get("annotations", [])
            if item.get("kind") == "task_complete" and (
                "alignment_reference_timestamp_ns" in item
                or "alignment_reference_timestamp_ns" in (item.get("source_validation") or {}))}
        for topic, timestamps in meta["_camera_header_stamps"].items():
            completion_segments[topic] = {}
            for timestamp in timestamps:
                if completion_header_range is not None and not (
                        completion_header_range[0] <= timestamp <= completion_header_range[1]):
                    continue
                reference = completion_references.get((topic, timestamp), timestamp)
                segment = next((item for item in segments if item["valid_start_ns"] <= reference <= item["valid_stop_ns"]), None)
                if segment is None:
                    completion_errors[(topic, timestamp)] = "完成帧不在已对齐的连续片段内"
                    continue
                try:
                    completion_frame, camera_skew, source_skew = aligned_frame(
                        reference, required_camera=(topic, timestamp))
                except InvalidFrame as error:
                    completion_errors[(topic, timestamp)] = str(error)
                    continue
                completion_segments[topic][timestamp] = segment["segment_index"]
                completion_proofs[(topic, timestamp)] = {
                    "reference_timestamp_ns": completion_frame['__alignment__']['reference_timestamp_ns'],
                    "source_header_stamps_ns": completion_frame['__source_header_ns__'],
                    "action_source_header_stamps_ns": completion_frame['__action_source_header_ns__'],
                    "camera_skew_ns": camera_skew, "source_skew_ns": source_skew}
        meta["_completion_segment_by_header"] = completion_segments
        meta["_completion_errors"] = completion_errors
        meta["_completion_proofs"] = completion_proofs
        meta["_continuous_source_domains"] = domains
    if effort_topics and frames:
        summaries = {}
        for i, arm in enumerate(arms):
            known = [float(f['action'][-len(arms) + i]) for f in frames if f['action_mask'][-len(arms) + i]]
            summaries[arm] = {'valid_frames': len(known), 'unknown_frames': len(frames) - len(known),
                'action_min_nm': min(known) if known else None, 'action_max_nm': max(known) if known else None,
                'action_constant': bool(known) and len(set(known)) == 1,
                'invalid_reasons': dict(Counter(f['__effort_provenance__'][arm]['reason'] for f in frames
                                                if not f['__effort_provenance__'][arm]['valid'])),
                '说明': '未知标签只存占位并置 action_mask=0，不参与统计或损失；恒定标签不能证明自适应调力。'}
        meta['_quality']['gripper_effort'] = summaries
    return meta, frames


def features(arms, control_mode='position', effort_action_source='follower_next_state'):
    names = control_spec(control_mode, arms, effort_action_source)['feature_names']
    result = {key: {"dtype": "float32", "shape": (len(names),), "names": names}
              for key in ("observation.state", "action")}
    if control_mode == 'position_effort':
        result['action_mask'] = {'dtype': 'float32', 'shape': (len(names),), 'names': names}
    for camera in ("top_rgb", *(f"{arm}_wrist_rgb" for arm in arms)):
        result[f"observation.images.{camera}"] = {"dtype": "image", "shape": (480, 640, 3),
                                                    "names": ["height", "width", "channel"]}
    return result


def source_digest(path):
    digest = hashlib.sha256()
    databases = sorted((path / "bag").glob("*.db3"))
    if not databases:
        fail(f"{path}: 缺少 rosbag2 SQLite 文件")
    for file in [path / "episode.json", path / "bag" / "metadata.yaml", *databases]:
        digest.update(file.name.encode())
        with file.open("rb") as stream:
            for block in iter(lambda: stream.read(1024 * 1024), b""):
                digest.update(block)
    return digest.hexdigest()


def sft_label(meta):
    """Return (label, reasons); v1 remains readable but has no success-SFT proof."""
    reasons = []
    if meta.get("schema_version") != 2:
        return None, ["缺少 episode.json v2 技能标注"]
    if meta.get("mode") != "skill":
        return None, ["task 模式尚未按技能段导出"]
    skill = meta.get("skill")
    if skill not in SKILLS:
        reasons.append("skill 不在固定原子技能集中")
    fields = meta.get("task_metadata")
    arm_mode = fields.get("arm_mode") if isinstance(fields, dict) else None
    initial = fields.get("initial_conditions") if isinstance(fields, dict) else None
    group_id = initial.get("perturbation_id") if isinstance(initial, dict) else None
    if not isinstance(group_id, str) or not group_id.strip():
        reasons.append("缺少 task_metadata.initial_conditions.perturbation_id 场景组标识")
    if (skill in SKILLS[1:] and arm_mode != "BIMANUAL"
            or skill == SKILLS[0] and arm_mode not in ("LEFT", "RIGHT")):
        reasons.append("skill 与 arm_mode 不匹配")
    try:
        task_text = episode_language_instruction(meta)
    except ValueError as error:
        task_text = None
        reasons.append(str(error))
    annotations = meta.get("annotations")
    if not isinstance(annotations, list):
        return None, reasons + ["annotations 不是数组"]
    outcomes = [item for item in annotations if isinstance(item, dict) and item.get("kind") == "outcome"]
    completes = [item for item in annotations if isinstance(item, dict) and item.get("kind") == "skill_complete"]
    if len(outcomes) != 1 or outcomes[0].get("value") not in ("success", "failure"):
        reasons.append("缺少唯一有效的 outcome 标注")
    elif outcomes[0]["value"] != meta.get("outcome"):
        reasons.append("outcome 标注与 Episode 结果不一致")
    elif outcomes[0]["value"] != "success":
        reasons.append("Episode 结果不是 success")
    if len(completes) != 1 or completes[0].get("value") != skill:
        reasons.append("缺少唯一且匹配 skill 的完成标注")
        complete = None
    else:
        complete = completes[0]
        topic, timestamp = complete.get("source_topic"), complete.get("header_stamp_ns")
        declared_frames = meta.get("frame_topics") or []
        camera_source = (isinstance(declared_frames, list) and topic in declared_frames
                         and isinstance(topic, str) and topic.endswith("/image_raw"))
        if (complete.get("frame_resolution_required") is True or not camera_source
                or type(timestamp) is not int or timestamp <= 0):
            reasons.append("完成帧缺少可核验的相机 Header 引用")
        elif (type(meta.get("started_at_unix_ns")) is not int
              or type(meta.get("stopped_at_unix_ns")) is not int
              or not meta["started_at_unix_ns"] <= timestamp <= meta["stopped_at_unix_ns"]):
            reasons.append("完成帧 Header 不在 Episode 区间内")
    for item in (*outcomes, *completes):
        if ((item.get("kind") == "outcome" and item.get("annotation_origin") == "save_selection")
                or (item.get("kind") == "skill_complete"
                    and item.get("annotation_origin") in (
                        "post_recording_review", "operator_confirmed_candidate",
                        "duration_limit_last_frame",
                        "duration_limit_last_valid_master_frame", "duration_limit_before_terminal_stale"))):
            reviewed = item.get("reviewed_at_unix_ns")
            if (type(reviewed) is not int or type(meta.get("stopped_at_unix_ns")) is not int
                    or type(meta.get("saved_at_unix_ns")) is not int
                    or not meta["stopped_at_unix_ns"] <= reviewed <= meta["saved_at_unix_ns"]):
                reasons.append("保存时结果标注缺少可核验的复核时间")
            continue
        recorded = item.get("recorded_at_unix_ns")
        if (type(recorded) is not int or type(meta.get("started_at_unix_ns")) is not int
                or type(meta.get("stopped_at_unix_ns")) is not int
                or not meta["started_at_unix_ns"] <= recorded <= meta["stopped_at_unix_ns"]):
            reasons.append("标注记录时间不在 Episode 区间内")
            break
    if reasons:
        return None, reasons
    return {"skill_id": skill, "task_text": task_text.strip(),
            "group_id": group_id.strip(), "completion_frame": complete}, []


def complete_task_label(meta):
    """Full-task scope deliberately has no skill label or skill completion gate."""
    reasons = []
    if meta.get("schema_version") != 2 or meta.get("mode") != "task" or meta.get("state") != "saved":
        reasons.append("complete_task 需要已保存的 v2 task Episode")
    fields = meta.get("task_metadata") or {}
    if not isinstance(fields, dict):
        return None, reasons + ["task_metadata 必须为对象"]
    if fields.get("arm_mode") != "BIMANUAL":
        reasons.append("完整任务须为 BIMANUAL（14 维）")
    initial = fields.get("initial_conditions") or {}
    group = initial.get("perturbation_id") if isinstance(initial, dict) else None
    if not isinstance(group, str) or not group.strip():
        reasons.append("完整任务缺少 perturbation_id 场景组标识")
    try:
        instruction = episode_language_instruction(meta)
    except ValueError as error:
        instruction = None
        reasons.append(str(error))
    annotations = meta.get("annotations")
    if not isinstance(annotations, list):
        return None, reasons + ["annotations 不是数组"]
    outcomes = [a for a in annotations if isinstance(a, dict) and a.get("kind") == "outcome"]
    completes = [a for a in annotations if isinstance(a, dict) and a.get("kind") == "task_complete"]
    if (len(outcomes) != 1 or outcomes[0].get("value") != "success" or meta.get("outcome") != "success"):
        reasons.append("完整任务需要唯一且与 Episode 一致的 success outcome 标注")
    complete = completes[0] if len(completes) == 1 else None
    start = meta.get("started_at_unix_ns")
    stop = meta.get("stopped_at_unix_ns")
    raw_stop = meta.get("raw_stopped_at_unix_ns", stop)
    if (type(start) is not int or type(stop) is not int or type(raw_stop) is not int
            or not 0 < start < stop <= raw_stop):
        return None, reasons + ["完整任务录制区间无效"]
    if complete is None or complete.get("value") != "success":
        reasons.append("缺少唯一 task_complete=success 完成标注")
    else:
        topic, stamp = complete.get("source_topic"), complete.get("header_stamp_ns")
        if (topic not in CAMERAS.values() or topic not in (meta.get("frame_topics") or [])
                or type(stamp) is not int or not start <= stamp <= stop
                or complete.get("frame_resolution_required") is True):
            reasons.append("task_complete 缺少录制区间内可核验的彩色相机 Header")
        if ("alignment_reference_timestamp_ns" in complete
                or "alignment_reference_timestamp_ns" in (complete.get("source_validation") or {})):
            try:
                if completion_reference_ns(complete) > stop:
                    reasons.append("完成图像组参考时刻晚于 Episode 截止")
            except ValueError as error:
                reasons.append(str(error))
    for item in (*outcomes, *completes):
        backfill = item.get("annotation_origin") == "post_collection_backfill"
        review = item.get("annotation_origin") in ("save_selection", "post_recording_review", "post_collection_backfill")
        stamp = item.get("reviewed_at_unix_ns" if review else "recorded_at_unix_ns")
        lower, upper = (raw_stop, meta.get("saved_at_unix_ns")) if review else (start, raw_stop)
        if backfill:
            lower = meta.get("saved_at_unix_ns")
            upper = meta.get("annotations_updated_at_unix_ns")
        if type(stamp) is not int or type(lower) is not int or type(upper) is not int or not lower <= stamp <= upper:
            reasons.append("完整任务标注缺少有效的记录或复核时间")
    if reasons:
        return None, reasons
    return {"skill_id": None, "group_id": group.strip(), "task_text": instruction.strip(),
            "completion_frame": complete}, []


def confirmed_last_top_frame(meta, complete):
    headers=[stamp for stamp in meta['_camera_header_stamps'].get(CAMERAS['top_rgb'],())
             if meta.get('ready_at_unix_ns',meta['started_at_unix_ns'])<=stamp<=meta['stopped_at_unix_ns']]
    return bool(meta.get('mode')=='task' and headers
        and complete.get('source_topic')==CAMERAS['top_rgb']
        and complete.get('header_stamp_ns')==max(headers)
        and completion_reference_ns(complete)==complete.get('header_stamp_ns')
        and complete.get('annotation_origin')=='post_collection_backfill'
        and complete.get('completion_basis')=='user_confirmed_last_recorded_top_frame')


def trim_reviewed_terminal_hold(meta, selected, complete, arms, allow_confirmed_last_frame):
    """明确复核过的末帧只裁重复静止尾，保留900ms收尾及全部前序动作。"""
    tail=len(selected)-1
    while tail>0 and np.allclose(selected[tail-1]['action'][:7*len(arms)],selected[-1]['action'][:7*len(arms)],
                                rtol=0,atol=1e-5):tail-=1
    stationary=selected[-1]['__target_timestamp_ns__']-selected[tail]['__target_timestamp_ns__']
    original=stationary;trimmed=0
    if stationary>=1_000_000_000:
        if not (allow_confirmed_last_frame and tail>0 and confirmed_last_top_frame(meta,complete)):
            fail('完整任务完成前有至少 1 秒静止尾，请复核完成时刻')
        end=selected[tail]['__target_timestamp_ns__']+900_000_000
        kept=[frame for frame in selected if frame['__target_timestamp_ns__']<=end]
        trimmed=len(selected)-len(kept);selected=kept
        stationary=selected[-1]['__target_timestamp_ns__']-selected[tail]['__target_timestamp_ns__']
    return selected,{'stationary_tail_ns':stationary,'original_stationary_tail_ns':original,
        'trimmed_terminal_hold_frames':trimmed,
        **({'terminal_hold_trim_policy':'user_reviewed_last_top_frame_keep_900ms/1',
            'training_end_target_ns':selected[-1]['__target_timestamp_ns__']} if trimmed else {})}


def select_complete_task_frames(meta, frames, label, arms, input_format, *, allow_confirmed_last_frame=False):
    selected, coverage = select_sft_frames(meta, frames, label, arms, input_format,
        allow_confirmed_last_frame=allow_confirmed_last_frame)
    completion = completion_reference_ns(label["completion_frame"])
    begin = meta.get("_task_start_ns", meta.get("ready_at_unix_ns", meta["started_at_unix_ns"]))
    selected = [f for f in selected if f["__target_timestamp_ns__"] >= begin]
    coverage.update(annotated_frames=len(selected), window_count=max(0, len(selected) - ACTION_HORIZON + 1),
                    annotation_coverage=len(selected) / len(frames) if frames else 0)
    # Losing an earlier phase must never silently turn a partial task into a
    # successful full-task sample, even when the final segment has 16 windows.
    before = [f for f in frames if begin <= f["__target_timestamp_ns__"] <= completion]
    if len({f["__segment_index__"] for f in before}) != 1:
        fail("完整任务完成前存在来源中断，不能仅导出最后片段")
    if before[0]["__target_timestamp_ns__"] - begin > 100_000_000:
        fail("完整任务开头缺失超过 100 ms，不能裁掉前序动作")
    if any(before[0]["__target_timestamp_ns__"] <= r["target_timestamp_ns"] <= completion
           for r in meta["_quality"].get("rejected_frames", [])):
        fail("完整任务完成前存在无效采样帧")
    if coverage["window_count"] < 16:
        fail("完整任务至少需要 16 个连续的 16 步窗口（31 帧）")
    for frame in selected:
        stamps = list(frame["__source_header_ns__"].values())
        future = list((frame.get("__action_source_header_ns__") or {}).values())
        if max(stamps) - min(stamps) >= 40_000_000 or (future and max(future) - min(future) >= 40_000_000):
            fail("完整任务的实际来源同步偏差须 <40 ms")
    selected,hold=trim_reviewed_terminal_hold(meta,selected,label['completion_frame'],arms,allow_confirmed_last_frame)
    coverage.update(annotated_frames=len(selected),window_count=max(0,len(selected)-ACTION_HORIZON+1),
                    annotation_coverage=len(selected)/len(frames) if frames else 0)
    if coverage['window_count']<16:fail('裁去重复静止尾后，完整任务仍须至少31帧')
    return selected, {**coverage,**hold, "scope": "complete_task"}


def group_split(group_ids, test_percent, explicit=None):
    """Deterministically assign complete perturbation groups to train/test."""
    groups = set(group_ids)
    if len(groups) < 2:
        fail("至少需要两个不同的 perturbation_id 场景组才能划分 train/test")
    if explicit is not None:
        if set(explicit)!=groups or set(explicit.values())!={'train','test'}:
            fail('显式场景划分须覆盖且仅覆盖所有合格场景组，并同时包含 train/test')
        return dict(explicit),sum(split=='test' for split in explicit.values())
    test_count = min(len(groups) - 1, max(1, round(len(groups) * test_percent / 100)))
    ranked = sorted(groups, key=lambda group: (hashlib.sha256(group.encode()).digest(), group))
    return {group: "test" if group in ranked[:test_count] else "train" for group in groups}, test_count


def load_group_splits(path):
    if path is None:return None
    value=json.loads(Path(path).read_text(encoding='utf-8'))
    if (not isinstance(value,dict) or any(not isinstance(k,str) or not k.strip() for k in value)
            or any(not isinstance(v,str) or v not in ('train','test') for v in value.values())):
        fail('场景划分文件必须是场景组到 train/test 的 JSON 对象')
    return value


def select_sft_frames(meta, frames, label, arms, input_format, *, allow_confirmed_last_frame=False):
    complete = label["completion_frame"]
    topic, timestamp = complete["source_topic"], complete["header_stamp_ns"]
    cutoff = completion_reference_ns(complete)
    if timestamp not in meta["_camera_header_stamps"].get(topic, ()):
        fail("完成帧 Header 未在该 Episode 的相机消息中找到")
    follower_action = bool(frames and frames[0].get("__action_source_header_ns__"))
    action_topics = (CAN_STATES if follower_action else
                     CAN_ACTIONS if input_format == "can-vector" else ACTIONS)
    def action_stamp(frame, arm):
        headers = frame.get("__action_source_header_ns__") or frame["__source_header_ns__"]
        return headers[action_topics[arm]]
    segment_index = None
    confirmed_last_frame=False
    segmented = meta["_quality"].get("segment_extraction", False)
    if segmented:
        segment_index = meta["_completion_segment_by_header"].get(topic, {}).get(timestamp)
        if segment_index is None and allow_confirmed_last_frame:
            last_headers=[value for value in meta['_camera_header_stamps'].get(CAMERAS['top_rgb'],())
                if meta.get('ready_at_unix_ns',meta['started_at_unix_ns'])<=value<=meta['stopped_at_unix_ns']]
            reviewed=(meta.get('mode')=='task' and topic==CAMERAS['top_rgb'] and last_headers
                and timestamp==max(last_headers) and cutoff==timestamp
                and complete.get('annotation_origin')=='post_collection_backfill'
                and complete.get('completion_basis')=='user_confirmed_last_recorded_top_frame')
            if reviewed:
                segment=next((item for item in meta['_quality']['segments']
                    if item['valid_start_ns']<=cutoff<=item['valid_stop_ns']),None)
                if segment is not None:
                    segment_index=segment['segment_index'];confirmed_last_frame=True
        if segment_index is None:
            fail("完成帧不属于任何连续有效片段；其他片段不能继承成功标注")
    selected = [frame for frame in frames if max(action_stamp(frame, arm)
                  for arm in arms) <= cutoff and (not segmented or (
                  frame["__segment_index__"] == segment_index and frame["__target_timestamp_ns__"] <= cutoff))]
    minimum = ACTION_HORIZON if segmented else 2
    if len(selected) < minimum:
        fail(f"完成帧所属片段在完成前不足 {minimum} 帧连续有效示教")
    return selected, {"aligned_frames": len(frames), "annotated_frames": len(selected),
                      "annotation_coverage": len(selected) / len(frames),
                      "segment_index": segment_index,
                      "confirmed_last_frame_review":confirmed_last_frame,
                      "window_count": max(0, len(selected) - ACTION_HORIZON + 1),
                      "completion_frame": {"source_topic": topic, "header_stamp_ns": timestamp}}


def convert(args):
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    from importlib.metadata import version
    if version("lerobot") != "0.4.4" or version("rosbags") != "0.11.7":
        fail("依赖版本必须为 lerobot==0.4.4、rosbags==0.11.7")
    arms = ["left", "right"] if args.arm_mode == "BIMANUAL" else [args.arm_mode.lower()]
    calibration_path = getattr(args, "gripper_calibration", None)
    if calibration_path and args.input_format != "can-vector":
        fail("--gripper-calibration 仅适用于 can-vector")
    gripper_calibration = load_gripper_calibration(calibration_path) if calibration_path else None
    gripper_space = getattr(args, "gripper_space", "zero-corrected")
    if gripper_space == "raw" and args.input_format != "can-vector":
        fail("--gripper-space raw 仅适用于 can-vector")
    acceptance_path = getattr(args, "source_acceptance", None)
    source_acceptance = load_source_acceptance(acceptance_path) if acceptance_path else None
    action_source = getattr(args, "action_source", "master_target")
    paths = sorted(path for path in args.input_dir.glob("episode_*") if path.is_dir())
    if not paths:
        fail("输入目录没有 episode_* 目录")
    modes = {(json.loads((path / 'episode.json').read_text()).get('task_metadata') or {}).get(
        'control_mode', 'position') for path in paths}
    control_mode = getattr(args, 'control_mode', None)
    if control_mode is None:
        if len(modes) != 1:
            fail('不能混合纯位置和位置/力矩 Episode；须分别导出或显式重新核验原始力矩来源')
        control_mode = modes.pop()
    effort_action_source = getattr(args, 'effort_action_source', None) or 'follower_next_state'
    spec = control_spec(control_mode, arms, effort_action_source)
    if args.output_dir.exists():
        fail("输出目录已存在，拒绝覆盖")
    prepared = []
    excluded = []
    success_sft = getattr(args, "success_sft", False)
    purpose = getattr(args, "purpose", None) or ("success_sft" if success_sft else "legacy_unlabeled")
    if success_sft and purpose != "success_sft":
        fail("--success-sft 不能与其他 --purpose 混用")
    complete_task = purpose == "complete_task"
    allow_last=getattr(args,'allow_confirmed_last_frame',False)
    if allow_last and not complete_task:fail('已确认最后帧策略只支持完整任务')
    if complete_task and (success_sft or getattr(args, "skills", None) or args.arm_mode != "BIMANUAL"
                          or args.input_format != "can-vector" or args.fps != 10):
        fail("complete_task 需要 BIMANUAL、can-vector、10 Hz，不能与 --success-sft/--skills 混用")
    success_sft = success_sft or purpose == "success_sft"
    labeled = success_sft or complete_task
    labeler = complete_task_label if complete_task else sft_label
    selector = select_complete_task_frames if complete_task else select_sft_frames
    extract_segments = getattr(args, "extract_valid_segments", False)
    if complete_task and extract_segments:
        fail("complete_task 必须保留完整任务，不能与 --extract-valid-segments 混用")
    if extract_segments and args.input_format != "can-vector":
        fail("--extract-valid-segments 仅适用于 can-vector")
    source_skew_ms = getattr(args, "max_source_skew_ms", None)
    if (labeled or extract_segments) and source_skew_ms is None:
        fail("成功 SFT 或连续片段提取必须显式指定 --max-source-skew-ms")
    if complete_task and (not 0 < source_skew_ms <= 40 or getattr(args, "max_camera_skew_ms", 40) > 40):
        fail("complete_task 的相机和总体同步阈值不得大于 40 ms")
    audit_path=getattr(args,'audited_preflight',None)
    audited=None
    if audit_path:
        if not complete_task:fail('审计预检缓存仅支持 complete_task')
        audit=json.loads(Path(audit_path).read_text())
        if audit.get('schema_version')!='piper_real_data_audit_v2':fail('预检审计版本无效')
        audited={str(Path(row['source']).resolve()):row for row in audit['sources'] if row.get('kind')=='native_episode'}
    skills = set(getattr(args, "skills", None) or ())
    ids = set()
    for path in paths:
        label = None
        if labeled:
            try:
                raw_meta = json.loads((path / "episode.json").read_text(encoding="utf-8"))
                label, reasons = labeler(raw_meta)
            except (OSError, ValueError) as error:
                label, reasons = None, [str(error)]
            if label is not None and skills and label["skill_id"] not in skills:
                reasons = ["不在 --skills 选择范围内"]
            if label is not None and raw_meta.get("task_metadata", {}).get("arm_mode") != args.arm_mode:
                reasons = ["与 --arm-mode 不匹配"]
            if reasons:
                excluded.append({"source": str(path.resolve()), "reasons": reasons})
                continue
        try:
            cached=audited.get(str(path.resolve())) if audited is not None else None
            if audited is not None:
                if cached is None:fail(f'{path}: 未被预检审计覆盖')
                if not cached['eligible']:
                    excluded.append({'source':str(path.resolve()),'reasons':cached['reasons']})
                    continue
                expected_thresholds={'fps':args.fps,'max_age_ms':args.max_age_ms,
                    'max_can_skew_ms':args.max_can_skew_ms,'max_camera_gap_ms':getattr(args,'max_camera_gap_ms',100),
                    'max_camera_skew_ms':getattr(args,'max_camera_skew_ms',40),'max_source_skew_ms':source_skew_ms}
                if (cached.get('episode_id')!=raw_meta.get('episode_id')
                        or cached.get('action_source')!=action_source
                        or cached.get('thresholds')!=expected_thresholds
                        or cached.get('completion_policy')!=(CONFIRMED_LAST_FRAME_POLICY if allow_last else None)
                        or any(cached.get(k)!=v for k,v in spec.items())):
                    fail('审计预检的来源、阈值或力矩契约不一致')
                meta={**raw_meta,'_quality':cached['quality'],
                      '_camera_profile_acceptance':cached.get('camera_source_profile'),
                      '_source_export_acceptance':cached.get('source_export_acceptance')}
                # 写出阶段仍逐帧重新核验原始来源及完成范围，缓存只省去重复的只读预检。
                frames=[None]*cached['eligible_frame_count']
                annotation_stats=cached['annotation_coverage']
            else:
                meta=None
            extra_frames = (label["completion_frame"]["source_topic"],) if (
                label and label["completion_frame"]["source_topic"] not in CAMERAS.values()) else ()
            if meta is None:
                meta, frames = read_episode(path, arms, args.fps, int(args.max_age_ms * 1e6),
                                        int(args.jitter_ms * 1e6), input_format=args.input_format,
                                        max_can_skew_ns=int(args.max_can_skew_ms * 1e6),
                                        max_camera_gap_ns=int(getattr(args, "max_camera_gap_ms", 100) * 1e6),
                                        max_camera_skew_ns=int(getattr(args, "max_camera_skew_ms", 40) * 1e6),
                                        max_source_skew_ns=int(source_skew_ms * 1e6) if source_skew_ms is not None else None,
                                        extra_frame_topics=extra_frames,
                                        gripper_calibration=gripper_calibration,
                                        gripper_space=gripper_space,
                                        extract_valid_segments=extract_segments,
                                        action_source=action_source,
                                        control_mode=control_mode,
                                        effort_action_source=effort_action_source,
                                        purpose=purpose,
                                        source_acceptance=source_acceptance)
                annotation_stats = None
                if labeled:
                    frames, annotation_stats = selector(meta, frames, label, arms, args.input_format,
                        allow_confirmed_last_frame=allow_last)
        except (ValueError, OSError) as error:
            if not labeled and not extract_segments:
                raise
            excluded.append({"source": str(path.resolve()), "reasons": [str(error)]})
            continue
        episode_id = meta.get("episode_id")
        if not isinstance(episode_id, str) or not episode_id or episode_id in ids:
            fail("episode_id 缺失或重复")
        ids.add(episode_id)
        digest = source_digest(path)
        if cached is not None and cached.get('source_sha256')!=digest:
            fail('预检审计来源摘要已改变或缺失，须重新审计')
        if extract_segments:
            segment_ids = sorted({frame["__segment_index__"] for frame in frames})
            candidates = [(segment, sum(frame["__segment_index__"] == segment for frame in frames))
                          for segment in segment_ids]
            candidates = [(segment, count) for segment, count in candidates if count >= ACTION_HORIZON]
            if not candidates:
                excluded.append({"source": str(path.resolve()), "reasons": ["没有满足 16 步窗口的连续有效片段"]})
            for segment, count in candidates:
                export_id = episode_id if success_sft else f"{episode_id}__segment_{segment:03d}"
                prepared.append((path, meta, count, export_id, digest, label, annotation_stats, segment, episode_id))
        else:
            prepared.append((path, meta, len(frames), episode_id, digest, label, annotation_stats, None, episode_id))
    if len({item[8] for item in prepared}) < 2:
        fail(f"至少需要两个合格 Episode 才能划分 train/test；排除 {len(excluded)} 段")
    if complete_task and len({item[5]["task_text"] for item in prepared}) != 1:
        fail("complete_task 的所有 Episode 必须使用同一固定语言指令")
    episode_policy=None
    if getattr(args,'split_by_episode',False):
        if getattr(args,'split_groups',None):fail('Episode 随机划分不能同时指定场景组划分')
        source_ids=sorted({item[8] for item in prepared})
        base_split=getattr(args,'extend_split_plan',None)
        episode_policy=(extend_episode_splits(json.loads(Path(base_split).read_text()),source_ids,args.split_seed,
            args.validation_count,args.test_count) if base_split else
            plan_episode_splits(source_ids,args.split_seed,args.validation_count,args.test_count))
        split_rule=describe_episode_split(episode_policy)
        if audit_path and audit.get('split_policy')!=episode_policy:
            fail('转换器与预检审计的 Episode 划分计划不一致')
    elif labeled:
        explicit_groups=load_group_splits(getattr(args,'split_groups',None))
        group_splits, test_count = group_split((item[5]["group_id"] for item in prepared), args.test_percent,explicit_groups)
        split_rule = (('显式保留场景划分：'+json.dumps(group_splits,ensure_ascii=False,sort_keys=True)) if explicit_groups else
                      f"sha256(task_metadata.initial_conditions.perturbation_id) 排序前 "
                      f"{test_count}/{len(group_splits)} 个完整场景组为 test")
    else:
        source_ids = {item[8] for item in prepared}
        test_count = min(len(source_ids) - 1, max(1, round(len(source_ids) * args.test_percent / 100)))
        ranked = sorted(source_ids, key=lambda item: (hashlib.sha256(item.encode()).digest(), item))
        test_ids = set(ranked[:test_count])
        split_rule = f"sha256(源 episode_id) 排序前 {test_count}/{len(source_ids)} 个完整来源为 test"
    args.output_dir.mkdir(parents=True)
    manifest = {"format": "LeRobotDataset v3.0", "lerobot_version": "0.4.4", "fps": args.fps,
                "eligibility_scope": "complete_task" if complete_task else "source_sft_export", "training_ready": False,
                "training_normalization": {"status": "pending_train_statistics_and_checkpoint_binding",
                                           "verified": False, "required_source_split": "train"},
                "purpose": purpose,
                'preflight_audit':({'path':str(Path(audit_path).resolve()),'sha256':hashlib.sha256(Path(audit_path).read_bytes()).hexdigest()} if audit_path else None),
                "extract_valid_segments": extract_segments,
                "action_horizon": ACTION_HORIZON if extract_segments or complete_task else None,
                "max_source_skew_ms": source_skew_ms,
                "max_camera_skew_ms": getattr(args, "max_camera_skew_ms", 40),
                "action_source": action_source,
                "action_provenance": ACTION_PROVENANCE[action_source],
                "action_offset_ns": (round(1_000_000_000 / args.fps)
                                     if action_source == "follower_next_state" else 0),
                "alignment_policy": ((FOLLOWER_ALIGNMENT_POLICY
                                      if action_source == "follower_next_state"
                                      else ALIGNMENT_POLICY) if args.input_format == "can-vector"
                                     else "joint_state_grid"),
                "arm_mode": args.arm_mode, "input_format": args.input_format,
                "joint_names": [f"{arm}.{joint}" for arm in arms for joint in JOINTS],
                "state_unit": "rad (joint1..6), m (gripper)" + (", N·m (gripper_effort)" if control_mode == 'position_effort' else ''),
                **spec,
                "gripper_space": gripper_space,
                "gripper_calibration_applied": bool(gripper_calibration is not None
                                                    and gripper_space == "zero-corrected"),
                "gripper_values_clipped": bool(gripper_calibration is not None
                                               and gripper_space == "zero-corrected"),
                "split_rule": split_rule,
                "split_policy": episode_policy,
                "completion_policy":CONFIRMED_LAST_FRAME_POLICY if allow_last else None,
                "gripper_calibration": ({"path": str(calibration_path.resolve()),
                    "sha256": hashlib.sha256(calibration_path.read_bytes()).hexdigest(),
                    "settings": gripper_calibration} if gripper_calibration else None),
                "episodes": [], "excluded_episodes": excluded}
    timestamps_file = (args.output_dir / "source_timestamps.jsonl").open("w", encoding="utf-8")
    for split in (("train", "validation", "test") if episode_policy else ("train", "test")):
        repo_id = f"{args.repo_id}_{split}"
        dataset = LeRobotDataset.create(repo_id=repo_id, fps=args.fps,
                                        features=features(arms, control_mode, effort_action_source), root=args.output_dir / split,
                                        robot_type="piper", use_videos=False,
                                        image_writer_threads=getattr(args,'image_writer_threads',0))
        expected_episodes = expected_frames = 0
        for path, meta, count, episode_id, digest, label, annotation_stats, segment_index, source_id in prepared:
            assigned = (episode_policy['assignments'][source_id] if episode_policy else
                group_splits[label["group_id"]] if labeled else "test" if source_id in test_ids else "train")
            if assigned != split:
                continue
            with tempfile.TemporaryDirectory(prefix="piper-rgb-") as temporary:
                written_meta, frames = read_episode(path, arms, args.fps, int(args.max_age_ms * 1e6),
                                         int(args.jitter_ms * 1e6), spool_dir=Path(temporary),
                                         input_format=args.input_format,
                                         max_can_skew_ns=int(args.max_can_skew_ms * 1e6),
                                         max_camera_gap_ns=int(getattr(args, "max_camera_gap_ms", 100) * 1e6),
                                         max_camera_skew_ns=int(getattr(args, "max_camera_skew_ms", 40) * 1e6),
                                         max_source_skew_ns=int(source_skew_ms * 1e6) if source_skew_ms is not None else None,
                                         extra_frame_topics=(label["completion_frame"]["source_topic"],) if (
                                             label and label["completion_frame"]["source_topic"] not in CAMERAS.values()) else (),
                                         gripper_calibration=gripper_calibration,
                                         gripper_space=gripper_space,
                                         extract_valid_segments=extract_segments,
                                         action_source=action_source,
                                         control_mode=control_mode,
                                         effort_action_source=effort_action_source,
                                         purpose=purpose,
                                         source_acceptance=source_acceptance)
                if labeled:
                    frames, _ = selector(written_meta, frames, label, arms, args.input_format,
                        allow_confirmed_last_frame=allow_last)
                if extract_segments:
                    frames = [frame for frame in frames if frame["__segment_index__"] == segment_index]
                if len(frames) != count:
                    fail(f"{episode_id}: 预检与写出帧数不一致")
                for index, frame in enumerate(frames):
                    if labeled:
                        frame["task"] = label["task_text"]
                    timestamps_file.write(json.dumps({"split": split, "episode_id": episode_id,
                                                      "source_episode_id": source_id,
                                                      "dataset_episode_index": expected_episodes,
                                                      "segment_index": frame.pop("__segment_index__"),
                                                      "frame_index": index,
                                                      "target_timestamp_ns": frame.pop("__target_timestamp_ns__"),
                                                      "header_timestamp_ns": frame.pop("__source_header_ns__"),
                                                      "source_can_stamps_ns": frame.pop("__source_can_stamps_ns__"),
                                                      "source_vector_quality": frame.pop("__source_vector_quality__"),
                                                      "action_target_timestamp_ns": frame.pop("__action_target_timestamp_ns__", None),
                                                      "action_source_header_timestamp_ns": frame.pop("__action_source_header_ns__", None),
                                                      "action_source_can_stamps_ns": frame.pop("__action_source_can_stamps_ns__", None),
                                                      "action_source_vector_quality": frame.pop("__action_source_vector_quality__", None),
                                                      "hold": frame.pop("__hold__", None),
                                                      "gripper_effort": frame.pop('__effort_provenance__', None),
                                                      "alignment": frame.pop("__alignment__", None)},
                                                     ensure_ascii=False) + "\n")
                    for key, value in frame.items():
                        if key.startswith("observation.images."):
                            frame[key] = np.fromfile(value, dtype=np.uint8).reshape(480, 640, 3)
                    dataset.add_frame(frame)
            dataset.save_episode()
            expected_episodes += 1
            expected_frames += count
            manifest["episodes"].append({"episode_id": episode_id, "source": str(path.resolve()),
                                         "source_episode_id": source_id, "segment_index": segment_index,
                                         "dataset_episode_index": expected_episodes - 1,
                                         "segment": next(({**item, "exported_frame_count": count,
                                             "exported_window_count": max(0, count - ACTION_HORIZON + 1)}
                                             for item in meta["_quality"]["segments"]
                                             if item["segment_index"] == segment_index), None),
                                         "split": split, "frames": count,
                                         "source_sha256": digest,
                                         "calibration_version": meta["task_metadata"]["calibration_version"],
                                         "data_convention_version": meta["task_metadata"]["data_convention_version"],
                                         "normalization_version": meta["task_metadata"].get("normalization_version"),
                                         "training_normalization": normalization_status(meta["task_metadata"]),
                                         "source_export_acceptance": meta.get("_source_export_acceptance"),
                                         "camera_source_profile": meta.get("_camera_profile_acceptance"),
                                         "deferred_training_checks": {
                                             key: check for key, check in (meta["task_metadata"].get(
                                                 "collection_contract_checks") or {}).items()
                                             if key in DOWNSTREAM_TRAINING_CHECKS},
                                         "skill_id": label["skill_id"] if label else None,
                                         "group_id": label["group_id"] if label else None,
                                         "task_text": label["task_text"] if label else episode_language_instruction(meta),
                                         "annotation_quality": annotation_stats,
                                         "source_quality": meta.get("_quality"),
                                         "bag_validation": meta.get("bag_validation")})
        dataset.finalize()
        check = LeRobotDataset(repo_id, root=args.output_dir / split)
        if check.meta.total_episodes != expected_episodes or len(check) != expected_frames:
            fail(f"{split}: LeRobot 回读 Episode 或帧数不匹配")
        sample = check[0]
        if (tuple(sample["action"].shape) != (spec['state_action_dim'],)
                or tuple(sample["observation.images.top_rgb"].shape) != (3, 480, 640)):
            fail(f"{split}: LeRobot 回读特征维度不匹配")
        if complete_task and (tuple(sample["observation.state"].shape) != (spec['state_action_dim'],)
                or any(tuple(sample[f"observation.images.{camera}"].shape) != (3, 480, 640)
                       for camera in CAMERAS)):
            fail(f"{split}: 完整任务 LeRobot 回读须为 {spec['state_action_dim']} 维状态、三相机")
    timestamps_file.close()
    (args.output_dir / "conversion_manifest.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps({"output": str(args.output_dir), "episodes": len(prepared),
                      "frames": sum(item[2] for item in prepared)}, ensure_ascii=False))


def main():
    parser = argparse.ArgumentParser(description="Episode rosbag2 → LeRobot v3 离线转换")
    parser.add_argument("input_dir", type=Path)
    parser.add_argument("output_dir", type=Path)
    parser.add_argument("--repo-id", required=True)
    parser.add_argument("--arm-mode", choices=("LEFT", "RIGHT", "BIMANUAL"), required=True)
    parser.add_argument("--input-format", choices=("joint-state", "can-vector"), required=True)
    parser.add_argument('--control-mode', choices=CONTROL_MODES,
                        help='默认按 Episode 元数据选择；position_effort 提取原始 CAN 力矩，未知标签使用 action_mask 排除')
    parser.add_argument('--effort-action-source', choices=EFFORT_SOURCES, default='follower_next_state',
                        help='默认从臂下一时刻有符号实测力矩；command 显式复现下发设定标签')
    parser.add_argument('--split-groups',type=Path,help='显式场景组划分 JSON，须完整覆盖场景组；用于续训保留既有留出组')
    parser.add_argument('--split-by-episode',action='store_true',help='按源 Episode 随机划分 train/validation/test，场景标识保留原值')
    parser.add_argument('--split-seed',type=int,default=20261130)
    parser.add_argument('--validation-count',type=int,default=3,help='Episode 随机划分的验证条数')
    parser.add_argument('--test-count',type=int,default=3,help='Episode 随机划分的测试条数')
    parser.add_argument('--extend-split-plan',type=Path,help='固定此计划的旧来源归属；留出数量和种子仅用于新增来源')
    parser.add_argument('--allow-confirmed-last-frame',action='store_true',help='将用户已确认的末帧仅作完成标签，仍要求其位于连续有效来源段内；不将未同步图像作为训练帧')
    parser.add_argument('--audited-preflight',type=Path,help='复用同来源同阈值审计的预检结果；写出时仍重新逐帧核验')
    parser.add_argument('--image-writer-threads',type=int,default=0,help='并行无损图像写入线程数，默认0')
    parser.add_argument("--action-source", choices=tuple(ACTION_PROVENANCE), default="master_target",
                        help="master_target：主臂绝对目标；follower_next_state：从臂反馈 t+1 作为动作")
    parser.add_argument("--gripper-calibration", type=Path,
                        help="四路夹爪映射及采集绑定证据；raw 模式仅核验绑定，不应用零点或裁剪")
    parser.add_argument("--gripper-space", choices=("raw", "zero-corrected"),
                        help="can-vector 默认 raw，保留有符号 CAN 原值；zero-corrected 显式复现旧版零点平移与裁剪")
    parser.add_argument("--source-acceptance", type=Path,
                        help="绑定原 Episode 摘要、版本和证据 SHA-256 的独立来源验收 JSON；不授予训练资格")
    parser.add_argument("--extract-valid-segments", action="store_true",
                        help="按原始 Header 提取连续有效片段，各片段独立保存且至少 16 帧；成功标注只归完成帧所在片段")
    parser.add_argument("--fps", type=int, required=True)
    parser.add_argument("--max-age-ms", type=float, required=True)
    parser.add_argument("--jitter-ms", type=float, default=2)
    parser.add_argument("--max-can-skew-ms", type=float, default=30)
    parser.add_argument("--max-camera-gap-ms", type=float, default=100)
    parser.add_argument("--max-camera-skew-ms", type=float, default=40)
    parser.add_argument("--max-source-skew-ms", type=float,
                        help="成功 SFT 必填；每帧 RGB、状态、示教目标 Header 的最大总体跨度")
    parser.add_argument("--success-sft", action="store_true", help="仅导出 v2 已核验成功的原子技能 Episode")
    parser.add_argument("--purpose", choices=("legacy_unlabeled", "success_sft", "complete_task"),
                        help="complete_task：完整任务门禁，三相机、10 Hz；双臂纯位置 14 维、位置/力矩 16 维")
    parser.add_argument("--skills", nargs="+", choices=SKILLS, help="仅导出所列原子技能")
    parser.add_argument("--test-percent", type=int, default=20)
    args = parser.parse_args()
    if args.gripper_space is None:
        args.gripper_space = "raw" if args.input_format == "can-vector" else "zero-corrected"
    if (args.fps <= 0 or not math.isfinite(args.max_age_ms) or args.max_age_ms <= 0
            or not math.isfinite(args.jitter_ms) or args.jitter_ms < 0
            or not math.isfinite(args.max_can_skew_ms) or args.max_can_skew_ms < 0
            or not math.isfinite(args.max_camera_gap_ms) or args.max_camera_gap_ms <= 0
            or not math.isfinite(args.max_camera_skew_ms) or args.max_camera_skew_ms < 0
            or (args.max_source_skew_ms is not None
                and (not math.isfinite(args.max_source_skew_ms) or args.max_source_skew_ms <= 0))
            or not 0 < args.test_percent < 100):
        parser.error("fps 或时间阈值、test-percent 无效")
    if (args.success_sft or args.extract_valid_segments or args.purpose in ("success_sft", "complete_task")) and args.max_source_skew_ms is None:
        parser.error("--success-sft/--extract-valid-segments 必须显式指定 --max-source-skew-ms")
    if args.action_source != "master_target" and args.input_format != "can-vector":
        parser.error("--action-source follower_next_state 仅适用于 --input-format can-vector")
    if args.skills and not (args.success_sft or args.purpose == "success_sft"):
        parser.error("--skills 只能与 --success-sft 同用")
    try:
        convert(args)
    except (ValueError, OSError) as error:
        print(f"转换失败: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
