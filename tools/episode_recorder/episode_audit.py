#!/usr/bin/env python3
"""离线逐条审核已保存 Episode 是否满足 π0.5 / ACT 训练数据要求；只读，不授予训练资格。

单条：python3 episode_audit.py EPISODE_DIR
批量：python3 episode_audit.py DATA_ROOT --output report.json
"""

import argparse
from collections import Counter
from contextlib import closing
import json
import math
from pathlib import Path
import sqlite3
import struct
import sys
import time

import numpy as np

from camera_source_profile import asset_path, episode_profile_acceptance
from to_lerobot import (ACTION_HORIZON, CAMERAS, CAN_ACTIONS, CAN_IDS, CAN_STATES, JOINTS,
                        Reader, TYPESTORE, load_gripper_calibration, read_episode)

try:
    import yaml
except ModuleNotFoundError:
    yaml = None

AUDIT_SCHEMA = "piper_episode_audit_v1"
DEFAULT_THRESHOLDS = {"fps": 10, "max_age_ms": 100.0, "max_can_skew_ms": 30.0,
                      "max_camera_gap_ms": 100.0, "max_camera_skew_ms": 40.0,
                      "max_source_skew_ms": 40.0, "action_horizon": ACTION_HORIZON}
IMAGE_WIDTH, IMAGE_HEIGHT, IMAGE_STEP = 640, 480, 640 * 3
MAX_SAMPLED_IMAGES = 120
STATUS_LABELS = {"pass": "通过", "warn": "提示", "fail": "失败"}
VERDICT_LABELS = {"pass": "合格", "partial": "仅分段可用", "fail": "不合格"}
NOTE = "离线数据审核只判断本条 Episode 的采集质量；任务是否完成、训练归一化与独立验收另行检查。"


def default_backend():
    """Prefer rosbags offline; fall back to the read-only native ROS decoder."""
    if Reader is not None and TYPESTORE is not None:
        return Reader, TYPESTORE.deserialize_cdr
    from completion_validation import RosSqliteReader, native_deserializer
    return RosSqliteReader, native_deserializer()


def new_report(episode, thresholds):
    return {"schema_version": AUDIT_SCHEMA, "episode_id": None,
            "source": str(Path(episode).resolve()), "audited_at_unix_ns": time.time_ns(),
            "arm_mode": None, "action_source": None, "thresholds": dict(thresholds),
            "data_requirements": None, "checks": [], "segments": [],
            "warnings": [], "summary": "", "verdict": "fail", "verdict_text": "不合格",
            "training_eligible": False, "note": NOTE}


def add_check(report, key, label, status, detail, observed=None):
    report["checks"].append({"key": key, "label": label, "status": status,
                             "detail": detail, "observed": observed or {}})


def failure_report(episode, error, thresholds=None):
    report = new_report(episode, {**DEFAULT_THRESHOLDS, **(thresholds or {})})
    add_check(report, "file_integrity", "文件完整性", "fail", f"无法完成离线审核：{error}")
    return finalize(report)


def finalize(report):
    failed = [check for check in report["checks"] if check["status"] == "fail"]
    warned = [check for check in report["checks"] if check["status"] == "warn"]
    sequence = next((check for check in report["checks"] if check["key"] == "sequence"), None)
    if failed or sequence is None:
        report["verdict"] = "fail"
    elif sequence["observed"].get("full_coverage") is False:
        report["verdict"] = "partial"
    else:
        report["verdict"] = "pass"
    report["verdict_text"] = VERDICT_LABELS[report["verdict"]]
    report["warnings"] = [f"{check['label']}：{check['detail']}" for check in warned]
    sources = failed or warned
    report["summary"] = ("；".join(f"{check['label']}：{check['detail']}" for check in sources)
                         or "全部检查通过")
    return report


def open_readonly(path):
    return sqlite3.connect(f"file:{Path(path).resolve()}?mode=ro", uri=True)


def header_ns_from_prefix(prefix):
    """Read std_msgs/Header.stamp from the CDR prefix without full deserialization."""
    if len(prefix) < 12 or prefix[:1] != b"\0" or prefix[1] not in (0, 1):
        return None
    sec, nanosec = struct.unpack_from("<iI" if prefix[1] == 1 else ">iI", prefix, 4)
    if not 0 <= nanosec < 1_000_000_000:
        return None
    return sec * 1_000_000_000 + nanosec


def message_header_ns(message):
    stamp = message.header.stamp
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def declared_counts(path):
    if yaml is None or not Path(path).is_file():
        return None
    try:
        info = yaml.safe_load(Path(path).read_text(encoding="utf-8"))["rosbag2_bagfile_information"]
        return {row["topic_metadata"]["name"]: row["message_count"]
                for row in info["topics_with_message_count"]}
    except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError):
        return None


def bag_integrity(episode, metadata):
    """SQLite 完整性、必需话题和实际消息数与 bag 元数据的一致性。"""
    bag = Path(episode) / "bag"
    files = sorted(bag.glob("*.db3"))
    observed = {"sqlite_files": [path.name for path in files], "message_counts": {},
                "declared_counts": None, "missing_topics": [], "mismatched_topics": {},
                "declared_counts_available": yaml is not None}
    problems = []
    if not (bag / "metadata.yaml").is_file():
        problems.append("缺少 bag/metadata.yaml")
    if not files:
        problems.append("缺少 rosbag2 SQLite 文件")
    counts = Counter()
    for path in files:
        try:
            with closing(open_readonly(path)) as db:
                if db.execute("PRAGMA quick_check").fetchone()[0] != "ok":
                    problems.append(f"{path.name} 的 SQLite 完整性检查失败")
                    continue
                for name, count in db.execute(
                        "SELECT topics.name, COUNT(messages.id) FROM topics "
                        "LEFT JOIN messages ON messages.topic_id=topics.id GROUP BY topics.name"):
                    counts[name] += count
        except sqlite3.Error as error:
            problems.append(f"{path.name} 无法读取：{error}")
    observed["message_counts"] = dict(counts)
    required = metadata.get("required_topics")
    if not isinstance(required, list) or not required:
        required = metadata.get("topics") if isinstance(metadata.get("topics"), list) else []
    observed["missing_topics"] = [topic for topic in required if not counts.get(topic)]
    if observed["missing_topics"]:
        problems.append("缺少必需话题：" + "、".join(observed["missing_topics"]))
    declared = declared_counts(bag / "metadata.yaml")
    if declared is not None:
        observed["declared_counts"] = declared
        observed["mismatched_topics"] = {
            topic: {"declared": count, "recorded": counts.get(topic, 0)}
            for topic, count in declared.items() if counts.get(topic, 0) != count}
        if observed["mismatched_topics"]:
            problems.append("实际消息数与 bag 元数据不一致：" + "、".join(
                sorted(observed["mismatched_topics"])))
    stats = (metadata.get("bag_validation") or {}).get("frame_stats_by_header_stamp") or {}
    regressions = sorted(topic for topic, row in stats.items()
                         if isinstance(row, dict) and row.get("non_increasing_stamps"))
    if regressions:
        problems.append("Header 时间戳不单调：" + "、".join(regressions))
    status = "fail" if problems else ("warn" if declared is None else "pass")
    if declared is None:
        problems.append("缺少 PyYAML 或 bag 元数据无法解析，未核对消息数")
    return status, "；".join(problems) or "SQLite、必需话题与消息数一致", observed


def scan_vectors(episode, topics, deserialize, max_can_skew_ns, calibration_available, window):
    """逐条检查关节向量格式、CAN 来源和无效帧标记。

    A paused publisher may republish the same Header with both valid and flagged
    vectors; only Headers with no clean publish at all are counted as defects.
    """
    start, stop = window
    observed = {}
    for topic in topics:
        row = {"messages": 0, "decode_errors": 0, "format_violations": 0,
               "provenance_violations": 0, "invalid_headers": 0, "missing_headers": 0,
               "stale_headers": 0, "inconsistent_headers": 0, "timing_headers": 0,
               "invalid_flag_headers": 0, "gripper_unverified_headers": 0}
        headers = {}
        arm, kind = topic.split("/")[2:]
        for db_path in sorted((Path(episode) / "bag").glob("*.db3")):
            try:
                with closing(open_readonly(db_path)) as db:
                    found = db.execute("SELECT id, type FROM topics WHERE name=?", (topic,)).fetchone()
                    if found is None:
                        continue
                    topic_id, msgtype = found
                    for (raw,) in db.execute(
                            "SELECT data FROM messages WHERE topic_id=? ORDER BY timestamp,id", (topic_id,)):
                        try:
                            message = deserialize(raw, msgtype)
                        except Exception:  # noqa: BLE001 - a corrupt message is a data defect
                            row["decode_errors"] += 1
                            continue
                        stamp = message_header_ns(message)
                        if not start <= stamp <= stop:
                            continue
                        row["messages"] += 1
                        flags = set()
                        names = list(message.joint_names)
                        positions = list(message.position)
                        if (len(names) != len(JOINTS) or set(names) != set(JOINTS)
                                or len(positions) != len(names)
                                or not all(math.isfinite(value) for value in positions)):
                            row["format_violations"] += 1
                            flags.add("format")
                        stamps = [value.sec * 1_000_000_000 + value.nanosec
                                  for value in message.source_stamps]
                        if (message.source_topic != f"/piper_direct/{arm}/{kind}"
                                or message.header.frame_id != f"can_{arm}"
                                or list(message.source_can_ids) != CAN_IDS[kind]
                                or len(stamps) != 4
                                or max(stamps) != stamp):
                            row["provenance_violations"] += 1
                            flags.add("provenance")
                        if len(stamps) == 4 and max(stamps) - min(stamps) > max_can_skew_ns:
                            flags.add("timing")
                        if any(message.missing):
                            flags.add("missing")
                        if any(message.stale):
                            flags.add("stale")
                        if message.time_inconsistent:
                            flags.add("time_inconsistent")
                        if not message.valid and (message.gripper_mapping_verified
                                                  or not calibration_available):
                            flags.add("invalid")
                        if not message.gripper_mapping_verified and not calibration_available:
                            flags.add("gripper_unverified")
                        entry = headers.setdefault(stamp, {"clean": False, "flags": set()})
                        if not flags:
                            entry["clean"] = True
                        entry["flags"].update(flags)
            except sqlite3.Error as error:
                row.setdefault("errors", []).append(f"{Path(db_path).name} 无法读取：{error}")
        for entry in headers.values():
            if entry["clean"]:
                continue
            row["invalid_headers"] += 1
            for flag, key in (("missing", "missing_headers"), ("stale", "stale_headers"),
                              ("time_inconsistent", "inconsistent_headers"), ("timing", "timing_headers"),
                              ("invalid", "invalid_flag_headers"),
                              ("gripper_unverified", "gripper_unverified_headers")):
                if flag in entry["flags"]:
                    row[key] += 1
        observed[topic] = row
    return observed


def vector_checks(observed):
    joint_problems, can_problems = [], []
    for topic, row in observed.items():
        if row["messages"] == 0:
            joint_problems.append(f"{topic} 在录制区间内没有消息")
            continue
        if row["decode_errors"]:
            joint_problems.append(f"{topic} 有 {row['decode_errors']} 条无法解码")
        if row["format_violations"]:
            joint_problems.append(f"{topic} 有 {row['format_violations']} 条向量格式无效")
        if row["invalid_headers"]:
            detail = "、".join(
                f"{key}={row[key]}" for key in ("missing_headers", "stale_headers",
                                                "inconsistent_headers", "timing_headers",
                                                "invalid_flag_headers", "gripper_unverified_headers")
                if row[key])
            joint_problems.append(f"{topic} 有 {row['invalid_headers']} 个 Header 没有有效向量"
                                  + (f"（{detail}）" if detail else ""))
        if row["provenance_violations"]:
            can_problems.append(f"{topic} 有 {row['provenance_violations']} 条 CAN 来源不符")
        for error in row.get("errors", []):
            can_problems.append(error)
    hard = any(row["messages"] == 0 or row["decode_errors"] or row["format_violations"]
               for row in observed.values())
    flagged = any(row["invalid_headers"] for row in observed.values())
    joint_status = "fail" if hard else ("warn" if flagged else "pass")
    can_status = "fail" if any(row["provenance_violations"] or row.get("errors")
                               for row in observed.values()) else "pass"
    return (joint_status, "；".join(joint_problems) or "关节维度、数值与无效帧标记均正常",
            can_status, "；".join(can_problems) or "CAN 来源话题、接口 ID 与四帧时间戳一致")


def image_array(message):
    if (message.encoding != "rgb8" or message.width != IMAGE_WIDTH
            or message.height != IMAGE_HEIGHT or message.step != IMAGE_STEP
            or len(message.data) != IMAGE_STEP * IMAGE_HEIGHT):
        return None
    data = np.asarray(message.data, dtype=np.uint8) if isinstance(message.data, np.ndarray) else np.frombuffer(
        bytes(message.data), dtype=np.uint8)
    return data.reshape(IMAGE_HEIGHT, IMAGE_WIDTH, 3)


def sample_image_indexes(stamps, max_samples=MAX_SAMPLED_IMAGES):
    """Pick roughly one frame per second plus its successor for freeze detection."""
    positions, last = [], None
    for position, stamp in enumerate(stamps):
        if last is None or stamp - last >= 1_000_000_000:
            positions.append(position)
            if position + 1 < len(stamps):
                positions.append(position + 1)
            last = stamp
        if len(positions) >= max_samples:
            break
    return sorted(set(positions))


def scan_images(episode, topics, deserialize, window):
    """抽样检查黑屏、冻结和曝光异常；不改变任何录制数据。"""
    start, stop = window
    bag = Path(episode) / "bag"
    files = sorted(bag.glob("*.db3"))
    observed = {}
    for topic in topics:
        rows, read_errors = [], []
        msgtype = None
        for index, db_path in enumerate(files):
            try:
                with closing(open_readonly(db_path)) as db:
                    found = db.execute("SELECT id, type FROM topics WHERE name=?", (topic,)).fetchone()
                    if found is None:
                        continue
                    topic_id, topic_type = found
                    msgtype = msgtype or topic_type
                    for message_id, prefix in db.execute(
                            "SELECT id, substr(data,1,12) FROM messages WHERE topic_id=? "
                            "ORDER BY timestamp,id", (topic_id,)):
                        stamp = header_ns_from_prefix(prefix)
                        if stamp is not None and start <= stamp <= stop:
                            rows.append((index, message_id, stamp))
            except sqlite3.Error as error:
                read_errors.append(f"{Path(db_path).name} 无法读取：{error}")
        rows.sort(key=lambda item: (item[2], item[0], item[1]))
        positions = sample_image_indexes([item[2] for item in rows])
        raw_by_id = {}
        for index, db_path in enumerate(files):
            ids = [rows[position][1] for position in positions if rows[position][0] == index]
            if not ids:
                continue
            try:
                with closing(open_readonly(db_path)) as db:
                    query = f"SELECT id, data FROM messages WHERE id IN ({','.join('?' * len(ids))})"
                    raw_by_id.update({(index, message_id): raw
                                      for message_id, raw in db.execute(query, ids)})
            except sqlite3.Error as error:
                read_errors.append(f"{Path(db_path).name} 无法读取：{error}")
        if read_errors:
            observed[topic] = {"error": "；".join(read_errors)}
            continue
        pairs, frozen, stats = 0, 0, []
        previous = None
        for position in positions:
            raw = raw_by_id.pop((rows[position][0], rows[position][1]), None)
            if raw is None:
                continue
            try:
                message = deserialize(raw, msgtype)
            except Exception:  # noqa: BLE001 - count unreadable images instead of failing the audit
                stats.append({"decode_error": True})
                previous = None
                continue
            frame = image_array(message)
            if frame is None:
                stats.append({"format_error": True})
                previous = None
                continue
            small = frame[::4, ::4].mean(axis=2)
            stats.append({"mean_luma": float(small.mean()),
                          "dark": float((small < 10).mean()),
                          "bright": float((small > 245).mean())})
            if previous is not None and position == previous[0] + 1:
                pairs += 1
                if np.array_equal(previous[1], frame):
                    frozen += 1
            previous = (position, frame)
        sampled = len(stats)
        format_errors = sum(1 for row in stats if row.get("format_error") or row.get("decode_error"))
        black = sum(1 for row in stats if not row.get("format_error") and not row.get("decode_error")
                    and row["mean_luma"] < 8 and row["dark"] > 0.98)
        bright = sum(1 for row in stats if not row.get("format_error") and not row.get("decode_error")
                     and row["mean_luma"] > 247 and row["bright"] > 0.98)
        lumas = [row["mean_luma"] for row in stats
                 if "mean_luma" in row and math.isfinite(row["mean_luma"])]
        observed[topic] = {
            "sampled_frames": sampled, "format_errors": format_errors,
            "black_frames": black, "overexposed_frames": bright,
            "compared_pairs": pairs, "frozen_pairs": frozen,
            "mean_luma_min": round(min(lumas), 2) if lumas else None,
            "mean_luma_max": round(max(lumas), 2) if lumas else None}
    return observed


def image_check(observed):
    problems, warnings = [], []
    hard = False
    for topic, row in observed.items():
        if "error" in row:
            problems.append(row["error"])
            hard = True
            continue
        sampled = row["sampled_frames"]
        if not sampled:
            problems.append(f"{topic} 没有可解码的采样图像")
            hard = True
            continue
        if row["format_errors"]:
            problems.append(f"{topic} 有 {row['format_errors']} 帧不是 640×480 rgb8")
            hard = True
        black_ratio = row["black_frames"] / sampled
        frozen_ratio = row["frozen_pairs"] / row["compared_pairs"] if row["compared_pairs"] else 0.0
        over_ratio = row["overexposed_frames"] / sampled
        if black_ratio >= 0.3:
            problems.append(f"{topic} 黑屏比例 {black_ratio:.0%}")
            hard = True
        elif black_ratio:
            warnings.append(f"{topic} 黑屏比例 {black_ratio:.0%}")
        if frozen_ratio >= 0.3:
            problems.append(f"{topic} 冻结比例 {frozen_ratio:.0%}")
            hard = True
        elif frozen_ratio:
            warnings.append(f"{topic} 冻结比例 {frozen_ratio:.0%}")
        if over_ratio >= 0.9:
            warnings.append(f"{topic} 过曝比例 {over_ratio:.0%}")
    status = "fail" if hard else ("warn" if warnings else "pass")
    detail = "；".join(problems or warnings) or "抽样图像亮度、帧间变化正常"
    return status, detail, observed


def contract_check(metadata, arm_mode, action_source):
    from collection_contract import control_spec
    fields = metadata.get("task_metadata")
    fields = fields if isinstance(fields, dict) else {}
    problems = []
    if metadata.get("state") != "saved":
        problems.append("Episode 尚未保存完成")
    if metadata.get("schema_version") not in (1, 2):
        problems.append(f"不支持的 schema_version={metadata.get('schema_version')}")
    if arm_mode not in ("LEFT", "RIGHT", "BIMANUAL"):
        problems.append("缺少有效的 arm_mode")
    if not isinstance(fields.get("language_instruction"), str) or not fields["language_instruction"].strip():
        problems.append("缺少非空 task_metadata.language_instruction")
    if fields.get("time_domain") != "unix_ns":
        problems.append("缺少显式 time_domain=unix_ns")
    expected_space = control_spec(fields.get('control_mode', 'position'))['action_space']
    if fields.get("action_space") != expected_space:
        problems.append(f"缺少显式 action_space={expected_space}")
    if action_source not in ("master_target", "follower_next_state"):
        problems.append(f"未知 action_source={action_source}")
    elif action_source == "follower_next_state" and fields.get("action_source") not in (None, action_source):
        problems.append(f"action_source={fields.get('action_source')} 与声明不一致")
    expected_provenance = ("teleoperation_follower_next_state" if action_source == "follower_next_state"
                           else "human_demonstration")
    if fields.get("action_provenance") != expected_provenance:
        problems.append(f"缺少显式 action_provenance={expected_provenance}")
    for key in ("calibration_version", "data_convention_version"):
        if not isinstance(fields.get(key), str) or not fields[key].strip():
            problems.append(f"缺少 {key} 标识")
    status = "fail" if problems else "pass"
    return status, "；".join(problems) or "语言指令、时间域、动作空间与来源声明齐全"


def camera_source_check(episode, metadata, deserialize, profile_path):
    fields = metadata.get("task_metadata")
    fields = fields if isinstance(fields, dict) else {}
    # A recorded binding pins the profile lifetime; only fall back to the console
    # configuration when the episode itself carries no binding.
    binding = fields.get("camera_source_profile")
    selected = None if isinstance(binding, dict) else profile_path
    if selected and not isinstance(binding, dict):
        try:
            profile = json.loads(Path(selected).read_text(encoding="utf-8"))
        except (OSError, ValueError) as error:
            return "fail", f"固定相机配置文件无法读取：{error}", {}
        if profile.get("calibration_version") != fields.get("calibration_version"):
            return "warn", (
                f"本条内参版本 {fields.get('calibration_version')} 与当前固定配置 "
                f"{profile.get('calibration_version')} 不同，且未绑定配置，无法核对身份"), {
                "episode_calibration_version": fields.get("calibration_version"),
                "profile_calibration_version": profile.get("calibration_version")}
    try:
        acceptance = episode_profile_acceptance(episode, metadata, deserialize, selected)
    except (ValueError, OSError) as error:
        return "fail", str(error), {}
    if acceptance is None:
        return "warn", "未绑定固定相机来源配置，无法核对序列号、角色与内参", {}
    return "pass", f"固定相机配置 {acceptance['profile_version']} 已核对", acceptance


def segment_rows(segments):
    return [{"first_unix_ns": item["first_target_timestamp_ns"],
             "last_unix_ns": item["last_target_timestamp_ns"],
             "frames": item["frames"], "windows": item["window_count"],
             "usable": item["meets_16_step_window"]}
            for item in segments if item["frames"]]


def audit_episode(episode, *, arm_mode=None, action_source=None, thresholds=None,
                  gripper_calibration=None, camera_profile_path=None,
                  reader_factory=None, deserialize=None, effort_action_source=None):
    """只读审核一条已保存 Episode；可预期的问题写入报告，不向调用方抛出。"""
    thresholds = {**DEFAULT_THRESHOLDS, **(thresholds or {})}
    episode = Path(episode)
    report = new_report(episode, thresholds)
    try:
        metadata = json.loads((episode / "episode.json").read_text(encoding="utf-8"))
    except (OSError, ValueError) as error:
        add_check(report, "file_integrity", "文件完整性", "fail",
                  f"无法读取 episode.json：{error}")
        return finalize(report)
    fields = metadata.get("task_metadata") if isinstance(metadata.get("task_metadata"), dict) else {}
    mode = arm_mode or fields.get("arm_mode")
    source = action_source or fields.get("action_source", "master_target")
    report["episode_id"] = metadata.get("episode_id")
    report["arm_mode"] = mode
    report["action_source"] = source
    if mode not in ("LEFT", "RIGHT", "BIMANUAL"):
        add_check(report, "file_integrity", "文件完整性", "fail",
                  f"无法确定臂模式 arm_mode={mode}")
        return finalize(report)
    arms = ("left", "right") if mode == "BIMANUAL" else (mode.lower(),)
    report["data_requirements"] = {
        "fps": thresholds["fps"], "action_horizon": thresholds["action_horizon"],
        "camera_capture_fps_may_differ": True,
        "state_action_dim": (8 if fields.get('control_mode') == 'position_effort' else 7) * len(arms), "image_size": "640x480 rgb8",
        "images": ["top_rgb", *(f"{arm}_wrist_rgb" for arm in arms)],
        "language_instruction": True, "gripper_space": "zero-corrected"}
    if reader_factory is None and deserialize is None:
        reader_factory, deserialize = default_backend()
    elif reader_factory is None or deserialize is None:
        fallback_reader, fallback_deserialize = default_backend()
        reader_factory = reader_factory or fallback_reader
        deserialize = deserialize or fallback_deserialize

    status, detail, observed = bag_integrity(episode, metadata)
    add_check(report, "file_integrity", "文件完整性", status, detail, observed)
    add_check(report, "data_contract", "数据契约",
              *contract_check(metadata, mode, source))
    add_check(report, "camera_source", "相机来源",
              *camera_source_check(episode, metadata, deserialize, camera_profile_path))

    start, stop = metadata.get("started_at_unix_ns"), metadata.get("stopped_at_unix_ns")
    window = ((start, stop) if type(start) is int and type(stop) is int and stop > start
              else (0, float("inf")))
    vector_observed = scan_vectors(
        episode, [*(CAN_STATES[arm] for arm in arms), *(CAN_ACTIONS[arm] for arm in arms)],
        deserialize, int(thresholds["max_can_skew_ms"] * 1e6), gripper_calibration is not None,
        window)
    reference = ({topic: row for topic, row in vector_observed.items()
                  if topic in CAN_ACTIONS.values()} if source == "follower_next_state" else {})
    primary = {topic: row for topic, row in vector_observed.items() if topic not in reference}
    joint_status, joint_detail, can_status, can_detail = vector_checks(primary)
    add_check(report, "joint_data", "关节数据", joint_status, joint_detail, primary)
    add_check(report, "can_provenance", "CAN 可追溯性", can_status, can_detail)
    if reference:
        ref_joint, ref_detail, ref_can, ref_can_detail = vector_checks(reference)
        add_check(report, "reference_master", "主臂参考数据",
                  "pass" if ref_joint == ref_can == "pass" else "warn",
                  "follower_next_state 使用从臂反馈生成动作；主臂仅作参考。" + ref_detail
                  + ("；" + ref_can_detail if ref_can != "pass" else ""), reference)

    image_observed = scan_images(
        episode, [CAMERAS["top_rgb"], *(CAMERAS[f"{arm}_wrist_rgb"] for arm in arms)],
        deserialize, window)
    add_check(report, "image_quality", "图像质量与连续性", *image_check(image_observed))

    try:
        validated, frames = read_episode(
            episode, list(arms), int(thresholds["fps"]), int(thresholds["max_age_ms"] * 1e6),
            2_000_000, input_format="can-vector",
            max_can_skew_ns=int(thresholds["max_can_skew_ms"] * 1e6),
            max_camera_gap_ns=int(thresholds["max_camera_gap_ms"] * 1e6),
            max_camera_skew_ns=int(thresholds["max_camera_skew_ms"] * 1e6),
            max_source_skew_ns=int(thresholds["max_source_skew_ms"] * 1e6),
            gripper_calibration=gripper_calibration, extract_valid_segments=True,
            require_training_contract=False, action_source=source,
            _reader_factory=reader_factory, _deserialize=deserialize,
            gripper_space="zero-corrected",
            _metadata_override=metadata if metadata.get("mode") == "task" else None,
            _task_start_at_ready=metadata.get("mode") == "task",effort_action_source=effort_action_source)
    except (ValueError, OSError) as error:
        add_check(report, "alignment", "时间对齐", "fail", str(error))
        add_check(report, "sequence", "序列连续性", "fail", "无法建立连续有效片段",
                  {"full_coverage": False, "segments": []})
        return finalize(report)
    quality = validated["_quality"]
    effort = quality.get('gripper_effort')
    if effort:
        unknown = sum(row['unknown_frames'] for row in effort.values())
        add_check(report, 'effort_labels', '力矩标签', 'warn' if unknown else 'pass',
                  ('未知力矩使用 action_mask 排除，不切断位置轨迹；' if unknown else '全部力矩标签均通过原始来源核验；')
                  + '；'.join(f"{arm} 有效 {row['valid_frames']} 帧、未知 {row['unknown_frames']} 帧"
                             for arm, row in effort.items()), effort)
    segments = segment_rows(quality["segments"])
    usable = [item for item in segments if item["usable"]]
    rejected = len(quality["rejected_frames"])
    sampled = quality["sampled_frame_count"]
    rejected_reasons = Counter(str(item["reason"]) for item in quality["rejected_frames"])
    coverage = round(len(frames) / sampled, 4) if sampled else 0.0
    add_check(report, "alignment", "时间对齐",
              "pass" if not rejected else "warn",
              ("未发现超窗、缺帧或来源中断" if not rejected else
               f"{rejected}/{sampled} 个采样帧被排除：" +
               "；".join(f"{reason}（{count} 次）" for reason, count in rejected_reasons.most_common(3))),
              {"sampled_frames": sampled, "aligned_frames": len(frames),
               "coverage": coverage,
               "max_grid_lag_ms": round(quality["max_grid_lag_ns"] / 1e6, 3),
               "max_camera_skew_ms": round(quality["max_selected_camera_skew_ns"] / 1e6, 3),
               "max_source_skew_ms": round(quality["max_selected_source_skew_ns"] / 1e6, 3),
               "camera_header_stats": quality["camera_header_stats"],
               "resample_fps": quality["resample_fps"],
               "camera_max_gap_ms": {topic: round(value / 1e6, 3)
                                     for topic, value in quality["camera_max_gap_ns"].items()}})
    # Edge frames rejected before the first or after the last aligned frame do not
    # break the sequence; only a hole inside the recording splits a new segment.
    full_coverage = len(segments) == 1 and bool(usable)
    if not usable:
        sequence_status = "fail"
        sequence_detail = "没有满足 16 步窗口的连续有效片段"
    elif full_coverage:
        sequence_status = "pass"
        sequence_detail = f"全段连续，最长片段 {usable[0]['frames']} 帧 / {usable[0]['windows']} 个 16 步窗口"
    else:
        sequence_status = "warn"
        sequence_detail = (f"{len(segments)} 个片段，其中 {len(usable)} 个可用；"
                           f"最长 {max(item['frames'] for item in segments)} 帧")
    report["segments"] = segments
    add_check(report, "sequence", "序列连续性", sequence_status, sequence_detail,
              {"sampled_frames": sampled, "rejected_frames": rejected,
               "full_coverage": full_coverage, "segments": segments})
    return finalize(report)


def audit_saved_episode(episode, gripper_calibration_path=None, camera_profile_path=None, **options):
    """桌面控制台入口：按配置加载条目标定后审核，任何错误都返回不合格报告。"""
    try:
        calibration = (load_gripper_calibration(asset_path(gripper_calibration_path))
                       if gripper_calibration_path else None)
        profile = asset_path(camera_profile_path) if camera_profile_path else None
        return audit_episode(episode, gripper_calibration=calibration,
                             camera_profile_path=profile, **options)
    except (OSError, ValueError) as error:
        return failure_report(episode, error)


def episodes_under(path):
    path = Path(path)
    if (path / "episode.json").is_file():
        return [path]
    return sorted(item.parent for item in path.rglob("episode.json"))


def main():
    parser = argparse.ArgumentParser(description="离线审核已保存 Episode 是否满足 π0.5 / ACT 数据要求")
    parser.add_argument("path", type=Path, help="单条 Episode 目录或包含多条 Episode 的根目录")
    parser.add_argument("--output", type=Path, help="汇总报告输出路径；省略时打印到标准输出")
    parser.add_argument("--arm-mode", choices=("LEFT", "RIGHT", "BIMANUAL"),
                        help="覆盖集元数据中的 arm_mode")
    parser.add_argument("--gripper-calibration", type=Path, help="夹爪零点标定文件")
    parser.add_argument("--camera-profile", type=Path, help="固定相机来源配置文件")
    parser.add_argument("--max-source-skew-ms", type=float, default=40.0)
    parser.add_argument("--max-camera-skew-ms", type=float, default=40.0)
    parser.add_argument("--max-can-skew-ms", type=float, default=30.0)
    parser.add_argument("--max-age-ms", type=float, default=100.0)
    parser.add_argument("--max-camera-gap-ms", type=float, default=100.0)
    parser.add_argument("--fps", type=int, default=10)
    parser.add_argument('--effort-action-source',choices=('follower_next_state','command'))
    args = parser.parse_args()
    if min(args.max_source_skew_ms, args.max_camera_skew_ms, args.max_can_skew_ms,
           args.max_age_ms, args.max_camera_gap_ms) <= 0 or args.fps <= 0:
        parser.error("帧率与时间阈值必须为正数")
    thresholds = {"fps": args.fps, "max_age_ms": args.max_age_ms,
                  "max_can_skew_ms": args.max_can_skew_ms,
                  "max_camera_gap_ms": args.max_camera_gap_ms,
                  "max_camera_skew_ms": args.max_camera_skew_ms,
                  "max_source_skew_ms": args.max_source_skew_ms,
                  "action_horizon": ACTION_HORIZON}
    episodes = episodes_under(args.path)
    if not episodes:
        parser.error(f"{args.path} 下没有已保存 Episode")
    reports = [audit_saved_episode(episode, args.gripper_calibration, args.camera_profile,
                                   arm_mode=args.arm_mode, thresholds=thresholds,effort_action_source=args.effort_action_source)
               for episode in episodes]
    counts = Counter(report["verdict"] for report in reports)
    result = {"schema_version": AUDIT_SCHEMA, "audited_at_unix_ns": time.time_ns(),
              "episode_count": len(reports),
              "verdict_counts": {key: counts.get(key, 0) for key in ("pass", "partial", "fail")},
              "episodes": reports}
    rendered = json.dumps(result, ensure_ascii=False, indent=2) + "\n"
    if args.output:
        args.output.write_text(rendered, encoding="utf-8")
    else:
        print(rendered, end="")
    for report in reports:
        print(f"{Path(report['source']).name}: {report['verdict_text']} · {report['summary']}",
              file=sys.stderr)


if __name__ == "__main__":
    main()
