"""采集元数据的来源声明；不授予训练资格。"""

import hashlib
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from piper_control_schema import CONTROL_MODES, EFFORT_SOURCES, control_spec, recorded_effort_source


SKILLS = ("pick_and_place_banana_in_box", "flip_box_lid_bimanual", "latch_box_lid_bimanual")
ARM_TOPICS = {arm: {"master_target": f"/piper_vector/{arm}/master_target",
                    "slave_feedback": f"/piper_vector/{arm}/slave_feedback"}
              for arm in ("left", "right")}
COLLECTION_VERSION_FILES = {
    "calibration_version": "collection_camera_info_snapshot.20261119_top30_v3.json",
    "data_convention_version": "collection_data_convention.20261105.json",
}


def collection_version_records():
    root = Path(__file__).parents[2] / "config"
    result = {}
    for field, filename in COLLECTION_VERSION_FILES.items():
        path = root / filename
        try:
            record = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            continue
        expected_status = ("raw_collection_intrinsics_only" if field == "calibration_version"
                           else "raw_collection_schema_only")
        if (isinstance(record, dict) and isinstance(record.get("version_id"), str)
                and record["version_id"].strip() and record.get("status") == expected_status):
            result[field] = record
    return result


def provisional_collection_versions():
    """Return traceable raw-collection identifiers, never training approval."""
    return {field: record["version_id"] for field, record in collection_version_records().items()}


def collection_version_evidence():
    root = Path(__file__).parents[2] / "config"
    versions = provisional_collection_versions()
    return {field: {"path": f"config/{filename}",
                    "sha256": hashlib.sha256((root / filename).read_bytes()).hexdigest()}
            for field, filename in COLLECTION_VERSION_FILES.items() if field in versions}


def teleoperation_ready(config, arm_mode):
    mapping = config.get("teleoperation")
    if not isinstance(mapping, dict) or mapping.get("source") != "master_slave_teleoperation":
        return False
    if mapping.get("mapping_verified") is not True or mapping.get("gripper_mapping_verified") is not True:
        return False
    required = ("left", "right") if arm_mode == "BIMANUAL" else (arm_mode.lower(),)
    configured = set(config.get("topics", ()))
    arms = mapping.get("arms")
    return isinstance(arms, dict) and all(
        arms.get(arm) == ARM_TOPICS[arm] and set(ARM_TOPICS[arm].values()).issubset(configured)
        for arm in required)


def collection_contract_diagnostics(config, arm_mode, calibration_version, data_convention_version):
    """Separate recorded source declarations from training acceptance."""
    records = collection_version_records()
    action_source = config.get("action_source", "master_target")
    control_mode = config.get("control_mode", "position")
    arms = ('left', 'right') if arm_mode == 'BIMANUAL' else (arm_mode.lower(),)
    spec = control_spec(control_mode, arms, config.get('effort_action_source', 'follower_next_state'))
    if control_mode == 'position_effort' and any(
            f'/piper_direct/{arm}/{kind}' not in config.get('topics', ())
            for arm in arms for kind in (('master_target', 'slave_feedback')
                if spec['effort_action_source'] == 'command' else ('slave_feedback',))):
        raise ValueError('位置/力矩采集必须录制执行臂的原始指令和反馈话题'
                         if spec['effort_action_source']=='command' else
                         '实测力矩采集必须录制执行臂的原始从臂反馈话题')
    if action_source not in ("master_target", "follower_next_state"):
        raise ValueError("action_source 必须为 master_target 或 follower_next_state")
    calibration_raw = calibration_version == records.get("calibration_version", {}).get("version_id")
    convention = records.get("data_convention_version", {})
    convention_known = bool(convention and data_convention_version == convention.get("version_id"))
    mapping_ready = arm_mode in ("LEFT", "RIGHT", "BIMANUAL") and teleoperation_ready(config, arm_mode)
    time_declared = convention_known and convention.get("time_domain") == "unix_ns"
    checks = {
        "time_domain": {
            "status": "declared_pending_audit" if time_declared else "unverified",
            "detail": ("原始采集约定为 Unix 纳秒；每条 Episode 仍须核对 Header 单调性和跨源同步"
                       if time_declared else "缺少可追溯的原始时间域约定")},
        "teleoperation_mapping": {
            "status": "declared_pending_audit" if mapping_ready else "unverified",
            "detail": ("配置声明所选执行臂的主目标、从反馈及夹爪映射已核对；仍须逐帧审计"
                       if mapping_ready else "所选执行臂的主从话题或夹爪映射尚未在采集配置中声明已核对")},
        "action_space": {
            "status": "declared_pending_audit" if mapping_ready else "unverified",
            "detail": (("配置声明从臂反馈下一时刻七维关节位置作为动作；仍须核对原始 CAN 来源和夹爪换算"
                        if action_source == "follower_next_state"
                        else "配置声明七维绝对关节目标；仍须核对原始 CAN 来源和夹爪换算")
                       if mapping_ready else "动作空间尚不能根据未核验的主从映射声明")},
        "action_provenance": {
            "status": "declared_pending_audit" if mapping_ready else "unverified",
            "detail": (("配置声明从臂反馈作为示教动作来源；仍须核对实体归属和逐帧来源"
                        if action_source == "follower_next_state"
                        else "配置声明主端遥操作示教来源；仍须核对实体归属和逐帧来源")
                       if mapping_ready else "主端动作到从端反馈的实体归属尚未在采集配置中核验")},
        "calibration": {
            "status": "provisional" if calibration_raw else "operator_supplied_pending_audit",
            "detail": ("当前为 CameraInfo 内参快照；训练所需相机身份、安装状态与内参仍须独立验收"
                       if calibration_raw else "操作员填写了标定版本；仍须提供独立验收证据")},
        "data_convention": {
            "status": "declared_pending_audit" if convention_known else "operator_supplied_pending_audit",
            "detail": ("已记录原始字段、顺序与单位约定；它不是训练归一化统计"
                       if convention_known else "原始数据约定版本缺少本地来源证据，须独立核对字段、顺序与单位")},
        "training_normalization": {
            "status": "not_computed",
            "required_source_split": "train", "requires_approved_source_audit": True,
            "requires_checkpoint_binding": True,
            "detail": "训练归一化统计仅可从通过独立审计的 train 划分计算，并将统计版本和 SHA-256 绑定 checkpoint"},
        "independent_audit": {
            "status": "pending",
            "detail": "正式训练资格须由独立证据和逐 Episode 审计核准；采集声明与版本号不能授予资格"},
    }
    if control_mode=='position_effort':
        checks['action_space']['detail'] += ('；每臂追加一维从臂下一时刻有符号实测力矩目标'
                                             if spec['effort_action_source']=='follower_next_state' else
                                             '；每臂追加一维原始主臂指令力矩')
    if config.get("camera_profile_path"):
        from camera_source_profile import load_profile
        profile = load_profile(config["camera_profile_path"])
        if calibration_version == profile["calibration_version"]:
            checks["calibration"] = {
                "status": "fixed_profile_pending_live_check",
                "detail": "固定相机身份、安装及内参来源已复核；开始录制时自动核对在线设备，不重复登记"}
    blockers = [checks[key]["detail"] for key in (
        "teleoperation_mapping", "calibration", "data_convention", "training_normalization", "independent_audit")
                if checks[key]["status"] != "declared_pending_audit"]
    if not time_declared:
        blockers.append(checks["time_domain"]["detail"])
    declarations = {}
    if time_declared:
        declarations["time_domain"] = "unix_ns"
    if mapping_ready:
        declarations.update(
            action_space=spec['action_space'],
            action_provenance=("teleoperation_follower_next_state"
                               if action_source == "follower_next_state" else "human_demonstration"),
            action_source=action_source)
        declarations.update(spec)
    return {"checks": checks, "blockers": blockers,
            "declarations": declarations, "metadata_claimable": bool(mapping_ready and time_declared),
            "training_eligibility": {"eligible": False, "status": "pending_independent_evidence_and_audit"}}


def complete_task_metadata(config, fields):
    """Apply the bimanual source contract to every task recording entry point."""
    fields = dict(fields)
    if fields.get("arm_mode", "BIMANUAL") != "BIMANUAL":
        raise ValueError("完整任务须使用 arm_mode=BIMANUAL")
    fields["arm_mode"] = "BIMANUAL"
    defaults = provisional_collection_versions()
    for key in ("calibration_version", "data_convention_version"):
        value = fields.get(key, defaults.get(key))
        if (not isinstance(value, str) or not value.strip() or len(value.strip()) > 120
                or value.strip().upper().startswith("UNVERIFIED")):
            raise ValueError(f"{key} 须填写有来源的非空版本号")
        fields[key] = value.strip()
    diagnostics = collection_contract_diagnostics(
        config, "BIMANUAL", fields["calibration_version"], fields["data_convention_version"])
    for key in ("time_domain", "action_space", "action_source", "action_provenance"):
        fields.pop(key, None)
    fields.update(diagnostics["declarations"])
    fields["collection_version_evidence"] = {
        key: value for key, value in collection_version_evidence().items()
        if fields.get(key) == defaults.get(key)}
    fields["collection_contract_checks"] = diagnostics["checks"]
    fields["collection_contract_blockers"] = diagnostics["blockers"]
    fields["collection_contract_status"] = ("metadata_ready_pending_data_audit"
        if diagnostics["metadata_claimable"] else "training_not_ready_unverified_source_contract")
    fields["training_eligibility"] = diagnostics["training_eligibility"]
    return fields

