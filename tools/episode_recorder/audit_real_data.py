#!/usr/bin/env python3
"""只读盘点真实录制并给出训练契约拒绝原因。成功 SFT 审计须显式传入 --max-source-skew-ms；运行：python3 audit_real_data.py DATA_ROOT [--episode-root PATH] [--output PATH]。"""

import argparse
import json
import math
from pathlib import Path
import sqlite3
import struct

import yaml
from camera_source_profile import episode_profile_acceptance
from collection_contract import CONTROL_MODES, EFFORT_SOURCES, control_spec, recorded_effort_source
from piper_episode_splits import plan_episode_splits,describe_episode_split

from to_lerobot import (CAN_ACTIONS, CAN_STATES, ACTIONS, STATES, group_split, load_group_splits, source_digest, read_episode,
                        DOWNSTREAM_TRAINING_CHECKS, load_gripper_calibration, load_source_acceptance,
                        normalization_status, source_acceptance_for_episode, training_contract_reasons,
                        select_sft_frames, sft_label, complete_task_label, select_complete_task_frames,
                        episode_language_instruction, TYPESTORE,CONFIRMED_LAST_FRAME_POLICY)

CAMERAS = {"top_rgb": "/camera_top/D455/color/image_raw",
           "left_wrist_rgb": "/camera_wrist_left/color/image_raw",
           "right_wrist_rgb": "/camera_wrist_right/color/image_raw"}
STATES = {arm: f"/joint_{arm}" for arm in ("left", "right")}
ACTIONS = {arm: f"/demonstration/action_{arm}" for arm in STATES}
CAN_STATES = {arm: f"/piper_vector/{arm}/slave_feedback" for arm in STATES}
CAN_ACTIONS = {arm: f"/piper_vector/{arm}/master_target" for arm in STATES}


def bag_info(metadata_path):
    info = yaml.safe_load(metadata_path.read_text(encoding="utf-8"))["rosbag2_bagfile_information"]
    return info, {row["topic_metadata"]["name"]: row["message_count"]
                  for row in info["topics_with_message_count"]}


def audit_legacy(metadata_path):
    bag = metadata_path.parent
    info, counts = bag_info(metadata_path)
    manifest_path = bag / "episode_manifest.json"
    manifest = json.loads(manifest_path.read_text(encoding="utf-8")) if manifest_path.exists() else {}
    candidates = []
    for path in sorted(bag.parent.glob(bag.name + "-candidate*/candidate_manifest.json")):
        item = json.loads(path.read_text(encoding="utf-8"))
        candidates.append({
            "path": str(path), "sample_count": item.get("sample_count", 0),
            "max_internal_gap_seconds": item.get("max_internal_gap_seconds"),
            "contiguous_segments": len(item.get("contiguous_segments", [])),
            "training_ready": item.get("training_ready"),
            "quality_errors": item.get("quality_errors", []),
            "pending": item.get("pending", []),
        })
    direct = any(name.startswith("/dataset/can_left/") for name in counts)
    reasons = ["录制格式不是已保存的 episode.json/bag 契约；缺少显式动作来源、时间域、标定与归一化版本"]
    if direct:
        reasons += ["动作/反馈实体归属及夹爪映射未验证", "只有左侧 CAN；没有独立 pick/place 技能标签"]
    else:
        reasons += ["无示教动作目标与实测关节反馈", "只有任务/场景标签，无独立技能标签"]
    if candidates and any(item["training_ready"] is False for item in candidates):
        reasons.append("现有候选清单明确标记 training_ready=false")
    return {
        "source": str(bag), "kind": "legacy_rosbag", "episode_id": manifest.get("episode_id", bag.name),
        "task": manifest.get("metadata", {}).get("task", "banana_into_box"),
        "skill": None, "recording_validated": manifest.get("valid"), "topic_counts": counts,
        "bag_start_receive_ns": info["starting_time"]["nanoseconds_since_epoch"],
        "bag_duration_ns": info["duration"]["nanoseconds"],
        "header_time_domain_declared": False,
        "has_depth": any("/depth/" in name and count > 0 for name, count in counts.items()),
        "has_rgb": any("/color/" in name and count > 0 for name, count in counts.items()),
        "has_action_target": counts.get("/dataset/can_left/action_target", 0) > 0,
        "has_feedback": counts.get("/dataset/can_left/feedback_observed", 0) > 0,
        "candidates": candidates, "eligible": False, "reasons": reasons,
    }


def raw_can_bag_delay(bag_dir):
    """Per raw CAN topic Header-to-bag delay; scoped to this recording only."""
    result = {}
    for path in sorted(Path(bag_dir).glob("*.db3")):
        try:
            with sqlite3.connect(f"file:{path}?mode=ro", uri=True) as db:
                topics = [row[0] for row in db.execute(
                    "SELECT name FROM topics WHERE name LIKE '/piper_direct/%'")]
                for topic in topics:
                    delays = []
                    for received, prefix in db.execute(
                            "SELECT messages.timestamp, substr(messages.data,1,12) FROM messages "
                            "JOIN topics ON topics.id=messages.topic_id WHERE topics.name=?", (topic,)):
                        if len(prefix) < 12 or prefix[:1] != b"\0" or prefix[1] not in (0, 1):
                            continue
                        sec, ns = struct.unpack_from("<iI" if prefix[1] == 1 else ">iI", prefix, 4)
                        if ns >= 1_000_000_000:
                            continue
                        delays.append((received - (sec * 1_000_000_000 + ns)) / 1e6)
                    if delays:
                        delays.sort()
                        result[topic] = {
                            "messages": len(delays),
                            "median_ms": round(delays[len(delays) // 2], 3),
                            "p95_ms": round(delays[min(len(delays) - 1,
                                                       int(round(0.95 * (len(delays) - 1))))], 3),
                            "max_ms": round(delays[-1], 3),
                        }
        except sqlite3.Error as error:
            result[str(path)] = {"error": str(error)}
    return result


def audit_native(episode_path, fps=10, max_age_ms=100, max_can_skew_ms=30,
                 max_camera_gap_ms=100, max_camera_skew_ms=30, max_source_skew_ms=None,
                 gripper_calibration=None, extract_valid_segments=False, source_acceptance=None,
                 action_source="master_target", purpose="success_sft", control_mode=None, effort_action_source=None,
                 allow_confirmed_last_frame=False):
    episode_path=Path(episode_path).resolve()
    meta = json.loads((episode_path / "episode.json").read_text(encoding="utf-8"))
    info, counts = bag_info(episode_path / "bag" / "metadata.yaml")
    fields = meta.get("task_metadata") or {}
    if not isinstance(fields, dict):
        fields = {}
    control_mode = fields.get('control_mode', 'position') if control_mode is None else control_mode
    effort_action_source = recorded_effort_source(fields) if effort_action_source is None else effort_action_source
    schema_error = None
    try:
        spec = control_spec(control_mode, ('left', 'right') if fields.get('arm_mode') == 'BIMANUAL'
                            else (fields.get('arm_mode', 'LEFT').lower(),),effort_action_source)
    except ValueError as error:
        schema_error, spec = str(error), {}
    try:
        instruction = episode_language_instruction(meta)
    except ValueError:
        instruction = None
    reasons = [schema_error] if schema_error else []
    if meta.get("state") != "saved":
        reasons.append("Episode 尚未保存完成")
    acceptance = None
    try:
        acceptance = source_acceptance_for_episode(episode_path, meta, source_acceptance)
    except (ValueError, OSError) as error:
        reasons.append(str(error))
    accepted_checks = set(acceptance["record"]["checks"]) if acceptance else set()
    camera_acceptance = None
    try:
        if "calibration" not in accepted_checks or fields.get("camera_source_profile"):
            camera_acceptance = episode_profile_acceptance(episode_path, meta, TYPESTORE.deserialize_cdr)
        if camera_acceptance:
            accepted_checks.add("calibration")
    except (ValueError, OSError) as error:
        reasons.append(str(error))
    reasons.extend(training_contract_reasons(meta, fields.get("arm_mode"), accepted_checks, action_source))
    mode = fields.get("arm_mode")
    arms = ("left", "right") if mode == "BIMANUAL" else (
        mode.lower() if isinstance(mode, str) else "",)
    follower_action = action_source == "follower_next_state"
    action_topics = CAN_STATES if follower_action else CAN_ACTIONS
    for arm in arms:
        if arm not in STATES:
            continue
        if not any(counts.get(t, 0) for t in (STATES[arm], CAN_STATES[arm])):
            reasons.append(f"缺少 {arm} 实测状态")
        if not any(counts.get(t, 0) for t in (ACTIONS[arm], action_topics[arm])):
            reasons.append(f"缺少 {arm} 示教动作")
    if not counts.get(CAMERAS["top_rgb"], 0):
        reasons.append("缺少顶部 RGB")
    if not any(counts.get(t, 0) for t in (*STATES.values(), *CAN_STATES.values())):
        reasons.append("缺少实测关节反馈")
    if not any(counts.get(t, 0) for t in (*ACTIONS.values(), *action_topics.values())):
        reasons.append("缺少示教动作目标")
    for arm in arms:
        if arm in STATES and not counts.get(CAMERAS[f"{arm}_wrist_rgb"], 0):
            reasons.append(f"缺少 {arm} 腕视 RGB")
    complete_task = purpose == "complete_task"
    label, label_reasons = (complete_task_label if complete_task else sft_label)(meta)
    reasons.extend(label_reasons)
    if complete_task and extract_valid_segments:
        reasons.append("complete_task 不能只提取局部有效片段")
    if complete_task and (fps != 10 or mode != "BIMANUAL"):
        reasons.append("complete_task 需要 BIMANUAL、10 Hz")
    if label is not None and max_source_skew_ms is None:
        reasons.append("未指定 RGB、状态与示教目标 Header 的总体同步阈值 --max-source-skew-ms")
    aligned_frames = annotated_frames = candidate_frames = candidate_segments = 0
    quality = None
    input_format = None
    if meta.get("state") == "saved" and all(arm in STATES for arm in arms):
        if (all(counts.get(CAN_STATES[arm], 0) for arm in arms)
                and all(counts.get(action_topics[arm], 0) for arm in arms)):
            input_format = "can-vector"
        elif all(counts.get(STATES[arm], 0) and counts.get(ACTIONS[arm], 0) for arm in arms):
            input_format = "joint-state"
        else:
            reasons.append("状态与动作未使用同一种完整输入格式")
        if input_format:
            try:
                validated, frames = read_episode(
                    episode_path, list(arms), fps, int(max_age_ms * 1e6), 2_000_000,
                    input_format=input_format, max_can_skew_ns=int(max_can_skew_ms * 1e6),
                    max_camera_gap_ns=int(max_camera_gap_ms * 1e6),
                    max_camera_skew_ns=int(max_camera_skew_ms * 1e6),
                    max_source_skew_ns=(int(max_source_skew_ms * 1e6)
                                        if max_source_skew_ms is not None else None),
                    extra_frame_topics=(label["completion_frame"]["source_topic"],) if (
                        label and label["completion_frame"]["source_topic"] not in CAMERAS.values()) else (),
                    gripper_calibration=gripper_calibration if input_format == "can-vector" else None,
                    extract_valid_segments=extract_valid_segments and input_format == "can-vector",
                    require_training_contract=not (extract_valid_segments and input_format == "can-vector"),
                    action_source=action_source, source_acceptance=source_acceptance,
                    control_mode=control_mode,
                    effort_action_source=effort_action_source,
                    purpose=purpose, gripper_space="raw" if complete_task else "zero-corrected")
                aligned_frames = len(frames)
                quality = validated["_quality"]
                candidates = [item for item in quality["segments"] if item["meets_16_step_window"]]
                candidate_segments = len(candidates)
                candidate_frames = sum(item["frames"] for item in candidates)
                if extract_valid_segments and input_format == "can-vector" and not candidates:
                    reasons.append("没有满足 16 步窗口的连续有效片段")
                if label is not None:
                    selector = select_complete_task_frames if complete_task else select_sft_frames
                    selected, coverage = selector(validated, frames, label, list(arms), input_format,
                        allow_confirmed_last_frame=allow_confirmed_last_frame)
                    annotated_frames = len(selected)
                    quality = {**quality, **coverage}
            except (ValueError, OSError) as error:
                reasons.append(str(error))
    return {
        "source": str(episode_path), "kind": "native_episode", "episode_id": meta.get("episode_id"),
        "task": meta.get("task"), "skill": meta.get("skill"), "topic_counts": counts,
        "bag_start_receive_ns": info["starting_time"]["nanoseconds_since_epoch"],
        "bag_duration_ns": info["duration"]["nanoseconds"],
        "header_time_domain_declared": fields.get("time_domain") == "unix_ns",
        "frame_stats_by_header_stamp": meta.get("bag_validation", {}).get("frame_stats_by_header_stamp", {}),
        "has_depth": any("depth/" in name and count > 0 for name, count in counts.items()),
        "has_rgb": any("color/image_raw" in name and count > 0 for name, count in counts.items()),
        "has_action_target": any(counts.get(t, 0) for t in (*ACTIONS.values(), *action_topics.values())),
        "has_feedback": any(counts.get(t, 0) for t in (*STATES.values(), *CAN_STATES.values())),
        "annotation_coverage": annotated_frames / aligned_frames if aligned_frames else 0.0,
        "aligned_frame_count": aligned_frames, "eligible_frame_count": annotated_frames if not reasons else 0,
        "candidate_segment_count": candidate_segments,
        "candidate_frame_count": candidate_frames,
        "skill_id": label["skill_id"] if label else meta.get("skill"),
        "group_id": label["group_id"] if label else None,
        "task_text": label["task_text"] if label else instruction,
        "input_format": input_format, "action_source": action_source,
        'source_sha256':source_digest(episode_path) if not reasons else None,
        **(spec if control_mode == 'position_effort' else {}),
        "thresholds": {"fps": fps, "max_age_ms": max_age_ms,
                       "max_can_skew_ms": max_can_skew_ms,
                       "max_camera_gap_ms": max_camera_gap_ms,
                       "max_camera_skew_ms": max_camera_skew_ms,
                       "max_source_skew_ms": max_source_skew_ms},
        "quality": quality,
        "latency": {"raw_can_bag": raw_can_bag_delay(episode_path / "bag") if input_format == "can-vector" else {},
                    "transport": (quality or {}).get("transport_diagnostics")},
        "eligibility_scope": "complete_task" if complete_task else "source_sft_export", "training_ready": False,
        "data_convention_version": fields.get("data_convention_version"),
        "normalization_version": fields.get("normalization_version"),
        "training_normalization": normalization_status(fields),
        "source_export_acceptance": acceptance,
        "camera_source_profile": camera_acceptance,
        "deferred_training_checks": {key: check for key, check in (
            fields.get("collection_contract_checks") or {}).items() if key in DOWNSTREAM_TRAINING_CHECKS}
            if isinstance(fields.get("collection_contract_checks", {}), dict) else {},
        "eligible": not reasons, "reasons": reasons,
        "completion_policy":CONFIRMED_LAST_FRAME_POLICY if allow_confirmed_last_frame else None,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("data_root", type=Path)
    parser.add_argument("--episode-root", type=Path)
    parser.add_argument("--purpose", choices=("success_sft", "complete_task"), default="success_sft",
                        help="完整任务使用 complete_task；默认保持原子技能门禁")
    parser.add_argument("--output", type=Path)
    parser.add_argument('--control-mode', choices=CONTROL_MODES,
                        help='默认按 Episode 声明；显式 position_effort 可审计旧袋中的原始力矩来源')
    parser.add_argument('--effort-action-source', choices=EFFORT_SOURCES,
                        help='显式选择从臂下一时刻反馈标签或旧版指令设定标签')
    parser.add_argument("--gripper-calibration", type=Path,
                        help="can-vector 的左右主从及夹爪零点映射配置")
    parser.add_argument("--source-acceptance", type=Path,
                        help="绑定原 Episode 摘要与独立来源证据的验收 JSON；不修改原始来源")
    parser.add_argument("--extract-valid-segments", action="store_true",
                        help="只读提取原始 Header 连续片段及 16 步候选；候选不授予训练资格")
    parser.add_argument("--action-source", choices=("master_target", "follower_next_state"),
                        default="master_target",
                        help="master_target：主臂绝对目标；follower_next_state：从臂反馈 t+1 作为动作")
    parser.add_argument("--fps", type=int, default=10)
    parser.add_argument("--max-age-ms", type=float, default=100)
    parser.add_argument("--max-can-skew-ms", type=float, default=30)
    parser.add_argument("--max-camera-gap-ms", type=float, default=100)
    parser.add_argument("--max-camera-skew-ms", type=float, default=40)
    parser.add_argument("--max-source-skew-ms", type=float,
                        help="成功 SFT 审计必填；RGB、状态、示教目标 Header 的最大总体跨度")
    parser.add_argument("--test-percent", type=int, default=20)
    parser.add_argument('--split-groups',type=Path,help='与转换器一致的显式场景组划分 JSON')
    parser.add_argument('--split-by-episode',action='store_true',help='按源 Episode 随机划分 train/validation/test')
    parser.add_argument('--split-seed',type=int,default=20261130)
    parser.add_argument('--validation-count',type=int,default=3)
    parser.add_argument('--test-count',type=int,default=3)
    parser.add_argument('--allow-confirmed-last-frame',action='store_true',help='仅把用户确认的末帧用作完成标签，训练帧仍逐项通过来源门禁')
    args = parser.parse_args()
    if (args.fps <= 0 or not 0 < args.test_percent < 100
            or min(args.max_age_ms, args.max_can_skew_ms,
                   args.max_camera_gap_ms, args.max_camera_skew_ms) < 0):
        parser.error("帧率或时间阈值无效")
    if args.max_source_skew_ms is not None and (not math.isfinite(args.max_source_skew_ms)
                                                or args.max_source_skew_ms <= 0):
        parser.error("--max-source-skew-ms 必须为正数")
    if args.extract_valid_segments and args.max_source_skew_ms is None:
        parser.error("--extract-valid-segments 必须显式指定 --max-source-skew-ms")
    gripper_calibration = (load_gripper_calibration(args.gripper_calibration)
                           if args.gripper_calibration else None)
    source_acceptance = load_source_acceptance(args.source_acceptance) if args.source_acceptance else None
    rows = [audit_legacy(path) for path in sorted(args.data_root.rglob("metadata.yaml"))
            if not (path.parent / "episode.json").exists()
            and not (path.parent.parent / "episode.json").exists()]
    if args.episode_root:
        episode_files={p.resolve():p for p in [*args.episode_root.rglob('episode.json'),
            *(p/'episode.json' for p in args.episode_root.glob('episode_*') if (p/'episode.json').is_file())]}
        rows += [audit_native(path.parent.resolve(), args.fps, args.max_age_ms, args.max_can_skew_ms,
                              args.max_camera_gap_ms, args.max_camera_skew_ms,
                              args.max_source_skew_ms, gripper_calibration, args.extract_valid_segments,
                              source_acceptance, args.action_source, args.purpose, args.control_mode, args.effort_action_source,
                              args.allow_confirmed_last_frame)
                 for path in sorted(episode_files.values())
                 if (path.parent / "bag" / "metadata.yaml").exists()]
    eligible = [row for row in rows if row["eligible"]]
    if args.purpose == "complete_task" and len({row["task_text"] for row in eligible}) > 1:
        for row in eligible:
            row["eligible"] = False
            row["eligible_frame_count"] = 0
            row["reasons"].append("完整任务批次语言指令不固定")
        eligible = []
    episode_policy=None
    if args.split_by_episode:
        if args.split_groups:parser.error('Episode 随机划分不能同时指定场景组划分')
        split_ready=len(eligible)>args.validation_count+args.test_count and min(args.validation_count,args.test_count)>0
        if split_ready:
            episode_policy=plan_episode_splits([r['episode_id'] for r in eligible],args.split_seed,
                args.validation_count,args.test_count)
            for row in eligible:row['suggested_split']=episode_policy['assignments'][row['episode_id']]
    else:split_ready = len({row["group_id"] for row in eligible}) >= 2
    if split_ready and not args.split_by_episode:
        group_splits, _ = group_split((row["group_id"] for row in eligible), args.test_percent,load_group_splits(args.split_groups))
        for row in eligible:
            row["suggested_split"] = group_splits[row["group_id"]]
    skills = {skill: sum(row.get("skill_id") == skill for row in eligible)
              for skill in sorted({row.get("skill_id") for row in eligible})}
    report = {
        "schema_version": "piper_real_data_audit_v2", "sources": rows,
        "eligibility_scope": "complete_task" if args.purpose == "complete_task" else "source_sft_export", "training_ready": False,
        "source_count": len(rows), "eligible_episode_count": len(eligible),
        "eligible_frame_count": sum(row.get("eligible_frame_count", 0) for row in eligible),
        "candidate_segment_count": sum(row.get("candidate_segment_count", 0) for row in rows),
        "candidate_frame_count": sum(row.get("candidate_frame_count", 0) for row in rows),
        "split_ready": split_ready,
        "split_blocker": None if split_ready else ('合格 Episode 数量不足以划分三个集合' if args.split_by_episode else "至少需要两个不同的 perturbation_id 场景组"),
        "split_policy":episode_policy,
        "completion_policy":CONFIRMED_LAST_FRAME_POLICY if args.allow_confirmed_last_frame else None,
        "split_rule": describe_episode_split(episode_policy) if episode_policy else ("显式保留场景划分："+json.dumps(load_group_splits(args.split_groups),ensure_ascii=False,sort_keys=True)
                       if args.split_groups else "sha256(task_metadata.initial_conditions.perturbation_id) 按完整场景组划分"),
        "train_episode_count": sum(row.get("suggested_split") == "train" for row in eligible),
        "test_episode_count": sum(row.get("suggested_split") == "test" for row in eligible),
        "validation_episode_count": sum(row.get("suggested_split") == "validation" for row in eligible),
        "skill_coverage": skills,
        "note": "eligible 仅表示源数据通过 SFT 导出筛选；候选帧不得作为已验收训练帧。训练归一化统计与 checkpoint 绑定另行验收。",
    }
    rendered = json.dumps(report, ensure_ascii=False, indent=2) + "\n"
    if args.output:
        args.output.write_text(rendered, encoding="utf-8")
    else:
        print(rendered, end="")


if __name__ == "__main__":
    main()
