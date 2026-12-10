#!/usr/bin/env python3
"""注册 Piper π0.5 本地训练/推理配置并核验真实数据；运行：python3 tools/vla_contract/piper_pi05_openpi.py --help。"""

import argparse
import dataclasses
import hashlib
from importlib.metadata import PackageNotFoundError, version
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import types
from contextlib import redirect_stderr, redirect_stdout

import numpy as np

from piper_pi05_adapter import ACTION_HORIZON, PiperInputs, PiperOutputs
from piper_control_schema import control_spec, recorded_effort_source,CONFIRMED_LAST_FRAME_POLICY
from piper_episode_splits import validate_episode_split_plan


OPENPI_COMMIT = "215abfb217dbac7d5f1273282331b9b1866c0479"
CONFIG_NAME = "pi05_piper_absolute_7"
ASSET_ID = "local/piper_train"
NORMALIZATION_SCHEMA = "piper_train_normalization/1"
CHECKPOINT_NORMALIZATION = f"assets/{ASSET_ID}/norm_stats.json"
SINGLE_ARM_SKILLS = {"pick_and_place_banana_in_box": "banana_in_box"}


def data_spec(record):
    mode = record.get('arm_mode', 'LEFT')
    return control_spec(record.get('control_mode', 'position'),
                        ('left', 'right') if mode == 'BIMANUAL' else (mode.lower(),), recorded_effort_source(record))


def digest(path):
    result = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            result.update(block)
    return result.hexdigest()


def checkpoint_hashes(directory):
    files = sorted(path for path in directory.rglob("*") if path.is_file())
    if not files:
        raise ValueError("训练结束后没有 checkpoint 文件")
    return {str(path.relative_to(directory)): digest(path) for path in files}


def episode_source_digest(directory):
    files = [directory / "episode.json", directory / "bag" / "metadata.yaml",
             *sorted((directory / "bag").glob("*.db3"))]
    if len(files) < 3 or any(not path.is_file() for path in files):
        raise ValueError(f"{directory}: Episode 来源文件不完整")
    result = hashlib.sha256()
    for path in files:
        result.update(path.name.encode())
        with path.open("rb") as stream:
            for block in iter(lambda: stream.read(1024 * 1024), b""):
                result.update(block)
    return result.hexdigest()


def dataset_files_digest(directory):
    """Fingerprint the exact local split read by OpenPI, including data and metadata."""
    files = sorted(path for path in directory.rglob("*") if path.is_file())
    if not directory.is_dir() or not files:
        raise ValueError("训练划分目录为空")
    rows = [(str(path.relative_to(directory)), digest(path)) for path in files]
    return hashlib.sha256(json.dumps(rows, ensure_ascii=False).encode()).hexdigest()


def check_work_dir(work_dir, dataset):
    manifest = json.loads((dataset / "conversion_manifest.json").read_text(encoding="utf-8"))
    sources = [dataset.resolve(), *(Path(row["source"]).resolve() for row in manifest["episodes"])]
    if any(work_dir.resolve().is_relative_to(source) for source in sources):
        raise ValueError("工作目录须位于转换目录和原始 Episode 之外，保持来源只读")
    if work_dir.exists() and any(work_dir.iterdir()):
        raise ValueError("工作目录必须为空，防止混入旧统计或 checkpoint")


def evidence_file(reference, label):
    if not isinstance(reference, dict) or not isinstance(reference.get("path"), str):
        raise ValueError(f"缺少 {label} 的文件与 SHA-256 证据")
    path = Path(reference["path"])
    if not path.is_absolute() or not path.is_file() or reference.get("sha256") != digest(path):
        raise ValueError(f"{label} 文件不存在或 SHA-256 不匹配")
    return path


def normalization_stats(path, *, dim=7):
    """Require actual finite fixed-dimensional OpenPI statistics, not a raw schema file."""
    document = json.loads(path.read_text(encoding="utf-8"))
    stats = document.get("norm_stats") if isinstance(document, dict) else None
    if not isinstance(stats, dict) or set(stats) != {"state", "actions"}:
        raise ValueError("归一化资产须包含 state/actions 统计，不能用原始数据约定替代")
    for key in ("state", "actions"):
        row = stats[key]
        if not isinstance(row, dict) or set(row) != {"mean", "std", "q01", "q99"}:
            raise ValueError(f"{key} 归一化统计缺少 mean/std/q01/q99")
        for field, values in row.items():
            array = np.asarray(values)
            if array.shape != (dim,) or array.dtype.kind not in "fi" or not np.isfinite(array).all():
                raise ValueError(f"{key}.{field} 必须为 {dim} 维有限数统计")
        if np.any(np.asarray(row["std"]) < 0) or np.any(np.asarray(row["q01"]) > row["q99"]):
            raise ValueError(f"{key} 归一化统计范围无效")
    return stats


def masked_stats_evidence(path, spec):
    if 'action_mask' not in spec:
        return
    masking = json.loads(path.read_text()).get('masking', {})
    if masking.get('schema_version') != spec['action_mask']['schema_version']:
        raise ValueError('力矩归一化资产缺少排除未知标签的统计证据，须重新计算')
    for key in ('state_valid_counts', 'action_valid_counts'):
        counts = np.asarray(masking.get(key, []))
        if counts.shape != (spec['state_action_dim'],) or counts.dtype.kind not in 'iu' or np.any(counts < 2):
            raise ValueError('力矩归一化资产的逐维有效样本计数不足或无效')


def normalization_version_valid(value, data_convention_version):
    return (isinstance(value, str) and bool(value.strip()) and value == value.strip()
            and not value.upper().startswith("UNVERIFIED") and value != data_convention_version)


def check_normalization(proof, source_evidence):
    version = proof.get("normalization_version")
    if not normalization_version_valid(version, source_evidence["data_convention_version"]):
        raise ValueError("训练 normalization_version 须独立于原始 data_convention_version")
    if proof.get("normalization_verified") is not True:
        raise ValueError("训练归一化统计尚未独立核验")
    asset = evidence_file(proof.get("normalization"), "训练归一化资产")
    normalization_stats(asset, dim=data_spec(source_evidence)['state_action_dim'])
    masked_stats_evidence(asset, data_spec(source_evidence))
    record_path = evidence_file(proof.get("normalization_provenance"), "归一化来源记录")
    record = json.loads(record_path.read_text(encoding="utf-8"))
    expected = {
        "schema_version": NORMALIZATION_SCHEMA, "status": "computed_from_audited_train_split",
        "normalization_version": version, "normalization_sha256": digest(asset),
        "source_split": "train", "openpi_commit": OPENPI_COMMIT,
        **{key: source_evidence[key] for key in (
            "data_convention_version", "conversion_manifest_sha256", "source_audit_sha256",
            "train_dataset_sha256", "train_episodes")},
    }
    if "gripper_space" in source_evidence:
        expected["gripper_space"] = source_evidence["gripper_space"]
    if source_evidence.get('control_mode') == 'position_effort':
        expected.update(data_spec(source_evidence))
    if not isinstance(record, dict) or any(record.get(key) != value for key, value in expected.items()):
        raise ValueError("归一化统计未绑定当前已审计的 train 划分、来源或资产 SHA-256")
    return {"normalization_version": version,
            "normalization": {"path": str(asset), "sha256": digest(asset)},
            "normalization_provenance": {"path": str(record_path), "sha256": digest(record_path)}}


def write_normalization_provenance(asset, evidence, version, output):
    if not normalization_version_valid(version, evidence["data_convention_version"]):
        raise ValueError("统计版本不能为空、UNVERIFIED 或原始数据约定版本")
    normalization_stats(asset, dim=data_spec(evidence)['state_action_dim'])
    masked_stats_evidence(asset, data_spec(evidence))
    record = {"schema_version": NORMALIZATION_SCHEMA, "status": "computed_from_audited_train_split",
              "normalization_version": version, "normalization_sha256": digest(asset),
              "source_split": "train", "openpi_commit": OPENPI_COMMIT,
              **{key: evidence[key] for key in (
                  "data_convention_version", "conversion_manifest_sha256", "source_audit_sha256",
                  "train_dataset_sha256", "train_episodes")}}
    if "gripper_space" in evidence:
        record["gripper_space"] = evidence["gripper_space"]
    if evidence.get('control_mode') == 'position_effort':
        record.update(data_spec(evidence))
    output.write_text(json.dumps(record, ensure_ascii=False, indent=2), encoding="utf-8")
    return {"status": "normalization_computed_pending_independent_review",
            "normalization_version": version,
            "normalization": {"path": str(asset.resolve()), "sha256": digest(asset)},
            "normalization_provenance": {"path": str(output.resolve()), "sha256": digest(output)}}


def run_openpi_script(root, script, config):
    masked = getattr(config, 'policy_metadata', {}).get('control_mode') == 'position_effort'
    if masked and script == 'compute_norm_stats.py':
        from piper_masked_training import compute_masked_norm_stats
        return compute_masked_norm_stats(config)
    from importlib.util import module_from_spec, spec_from_file_location
    spec = spec_from_file_location(f"piper_{Path(script).stem}", root / "scripts" / script)
    module = module_from_spec(spec)
    spec.loader.exec_module(module)
    if masked and script == 'train.py':
        from piper_masked_training import LoaderProxy
        module._data_loader = LoaderProxy(module._data_loader)
    module.main(config.name if script == "compute_norm_stats.py" else config)


def bind_checkpoint_normalization(checkpoint, evidence):
    asset = checkpoint / CHECKPOINT_NORMALIZATION
    approved = evidence_file(evidence.get("normalization"), "已核准归一化资产")
    dim = data_spec(evidence)['state_action_dim']
    masked_stats_evidence(approved, data_spec(evidence))
    if normalization_stats(asset, dim=dim) != normalization_stats(approved, dim=dim):
        raise ValueError("checkpoint 内的归一化统计与独立核准资产不一致")
    if evidence.get('control_mode')=='position_effort':
        # 上游 normalize.save 只序列化数值统计；核对数值后补回已核准的掩码证据。
        document=json.loads(asset.read_text())
        expected_masking=json.loads(approved.read_text())['masking']
        if 'masking' not in document:
            document['masking']=expected_masking
            temporary=asset.with_suffix('.binding.tmp.json')
            temporary.write_text(json.dumps(document,ensure_ascii=False,indent=2)+'\n')
            temporary.replace(asset)
        elif document['masking']!=expected_masking:
            raise ValueError('checkpoint 的掩码统计证据与核准资产不一致')
    masked_stats_evidence(asset, data_spec(evidence))
    return {"checkpoint_normalization_path": CHECKPOINT_NORMALIZATION,
            "checkpoint_normalization_sha256": digest(asset)}


def verify_checkpoint_normalization(checkpoint, record):
    if (not normalization_version_valid(record.get("normalization_version"), record.get("data_convention_version"))
            or record.get("checkpoint_normalization_path") != CHECKPOINT_NORMALIZATION
            or not isinstance(record.get("normalization"), dict)
            or not record["normalization"].get("sha256")
            or not isinstance(record.get("normalization_provenance"), dict)
            or not record["normalization_provenance"].get("sha256")
            or not record.get("train_dataset_sha256") or not record.get("train_episodes")):
        raise ValueError("训练记录缺少独立统计版本、train 来源或 checkpoint 绑定")
    asset = checkpoint / CHECKPOINT_NORMALIZATION
    if not asset.is_file() or record.get("checkpoint_normalization_sha256") != digest(asset):
        raise ValueError("checkpoint 归一化资产 SHA-256 不匹配")
    normalization_stats(asset, dim=data_spec(record)['state_action_dim'])
    masked_stats_evidence(asset, data_spec(record))


def check_openpi(root, base_checkpoint):
    revision = subprocess.check_output(["git", "-C", str(root), "rev-parse", "HEAD"], text=True).strip()
    if revision != OPENPI_COMMIT:
        raise ValueError(f"openpi commit 不符：{revision}")
    if not (base_checkpoint / "params").is_dir() or not (base_checkpoint / "assets").is_dir():
        raise ValueError("缺少完整的官方 pi05_droid checkpoint")
    sys.path.insert(0, str(root / "src"))
    return revision


def install_lerobot_v3_compat(site_packages):
    """Bind the fixed OpenPI reader's old import path to an isolated LeRobot v3 install."""
    site_packages = site_packages.resolve()
    if not site_packages.is_dir():
        raise ValueError("LeRobot v3 site-packages 目录不存在")
    if str(site_packages) not in sys.path:
        raise ValueError("须在启动 Python 前把 LeRobot v3 site-packages 加入 PYTHONPATH；运行中切换会混用依赖")
    try:
        installed_version = version("lerobot")
    except PackageNotFoundError as error:
        raise ValueError("训练读取环境未安装 lerobot==0.4.4") from error
    if installed_version != "0.4.4":
        raise ValueError("训练读取环境必须提供 lerobot==0.4.4")
    import lerobot
    import lerobot.datasets.lerobot_dataset as dataset_v3
    if not Path(dataset_v3.__file__).resolve().is_relative_to(site_packages):
        raise ValueError("LeRobot v3 模块未从指定环境加载")
    from piper_lerobot_v3 import PiperLeRobotDataset
    reader = types.ModuleType("lerobot.common.datasets.lerobot_dataset")
    reader.__dict__.update({key: value for key, value in vars(dataset_v3).items()
                            if not key.startswith("__")})
    reader.LeRobotDataset = PiperLeRobotDataset
    common = types.ModuleType("lerobot.common")
    common.__path__ = []
    datasets = types.ModuleType("lerobot.common.datasets")
    datasets.__path__ = []
    common.datasets = datasets
    datasets.lerobot_dataset = reader
    lerobot.common = common
    sys.modules["lerobot.common"] = common
    sys.modules["lerobot.common.datasets"] = datasets
    sys.modules["lerobot.common.datasets.lerobot_dataset"] = reader


def verify_openpi_v3_reader(dataset, base_checkpoint, arm_mode, *, finetune_mode="full",
                            gripper_space="zero-corrected", control_mode='position', effort_action_source='follower_next_state'):
    """Read one real v3 batch through the fixed OpenPI training transforms."""
    info_path = dataset / "train" / "meta" / "info.json"
    if json.loads(info_path.read_text(encoding="utf-8")).get("codebase_version") != "v3.0":
        raise ValueError("训练集不是 LeRobot v3.0")
    from openpi.training import data_loader
    import lerobot.datasets.lerobot_dataset as dataset_v3
    with tempfile.TemporaryDirectory(prefix="piper-openpi-v3-reader-") as temporary:
        home = Path(temporary) / "lerobot"
        link = home / "local" / "piper_train"
        link.parent.mkdir(parents=True)
        link.symlink_to((dataset / "train").resolve(), target_is_directory=True)
        previous = os.environ.get("HF_LEROBOT_HOME")
        previous_home = dataset_v3.HF_LEROBOT_HOME
        os.environ["HF_LEROBOT_HOME"] = str(home)
        dataset_v3.HF_LEROBOT_HOME = home
        try:
            config = build_config("local/piper_train", base_checkpoint, Path(temporary), 1, 1, arm_mode,
                                  finetune_mode=finetune_mode, gripper_space=gripper_space, control_mode=control_mode, effort_action_source=effort_action_source)
            config = dataclasses.replace(config, num_workers=0)
            loader = data_loader.create_data_loader(
                config, num_batches=1, skip_norm_stats=True, framework="pytorch")
            if control_mode == 'position_effort':
                from piper_masked_training import MaskedLoader
                loader = MaskedLoader(loader)
            observation, actions = next(iter(loader))
        finally:
            if previous is None:
                os.environ.pop("HF_LEROBOT_HOME", None)
            else:
                os.environ["HF_LEROBOT_HOME"] = previous
            dataset_v3.HF_LEROBOT_HOME = previous_home
    if tuple(observation.state.shape) != (1, 32) or tuple(actions.shape) != (1, ACTION_HORIZON, 32):
        raise ValueError("固定 OpenPI 训练读取器输出的 Piper 状态或动作形状错误")
    result = {"state_shape": list(observation.state.shape), "action_shape": list(actions.shape)}
    if control_mode == 'position_effort':
        spec = data_spec({'arm_mode': arm_mode, 'control_mode': control_mode, 'effort_action_source':effort_action_source})
        dim = spec['state_action_dim']
        position_dim = dim // 8 * 7
        action_mask = np.asarray(observation.action_mask).astype(bool)
        effort = np.asarray(actions)[..., position_dim:dim][action_mask[..., position_dim:dim]]
        low, high = spec['gripper_effort']['range_nm']
        if effort.size and (not np.isfinite(effort).all() or np.any(effort < low) or np.any(effort > high)):
            raise ValueError('训练读取器的力矩通道无效')
        result.update(state_action_dim=dim,
                      action_mask_shape=list(action_mask.shape),
                      gripper_effort_action_range_nm=[float(effort.min()), float(effort.max())] if effort.size else None)
    return result


def verify_base_checkpoint(base_checkpoint):
    manifest = Path(__file__).with_name("pi05_droid.sha256")
    rows = manifest.read_text(encoding="utf-8").splitlines()
    if len(rows) != 20:
        raise ValueError("官方 checkpoint SHA-256 清单不完整")
    for row in rows:
        expected, relative = row.split("  ", 1)
        file = (base_checkpoint / relative).resolve()
        if not file.is_relative_to(base_checkpoint.resolve()) or digest(file) != expected:
            raise ValueError(f"官方 checkpoint SHA-256 不匹配：{relative}")


def verified_calibration_versions(episodes, audited, proof):
    """保留逐来源相机版本；仅允许同安装、同设备角色的已审计原始 RGB 混合。"""
    versions = {row['calibration_version'] for row in episodes}
    if len(versions) == 1:
        version = next(iter(versions))
        if proof.get('calibration_version') != version:
            raise ValueError('calibration_version 在 Episode 和核验证据中不一致')
        return version
    mapping = {row.get('source_episode_id', row['episode_id']): row['calibration_version']
               for row in episodes}
    if proof.get('calibration_version') != mapping:
        raise ValueError('多版本相机数据必须逐源 Episode 绑定 calibration_version')
    profiles, identities = {}, set()
    for row in episodes:
        source_id = row.get('source_episode_id', row['episode_id'])
        accepted = audited[source_id].get('camera_source_profile') or {}
        if accepted.get('scope') != 'raw_rgb_joint_camera_source_only':
            raise ValueError('多版本相机数据缺少逐 Episode 原始 RGB 来源审计')
        path = evidence_file(accepted, '相机来源配置')
        if path not in profiles:
            profiles[path] = json.loads(path.read_text())
        profile = profiles[path]
        cameras = profile.get('cameras', {})
        if (profile.get('status') != 'accepted_for_raw_rgb_joint_camera_source'
                or profile.get('calibration_version') != row['calibration_version']
                or not profile.get('installation_epoch_id')
                or accepted.get('installation_epoch_id') != profile['installation_epoch_id']
                or set(cameras) != {'top', 'left_wrist', 'right_wrist'}):
            raise ValueError('多版本相机配置与逐 Episode 审计不一致')
        identities.add((profile['installation_epoch_id'], tuple(
            (role, cameras[role]['serial'], cameras[role]['rgb_topic']) for role in sorted(cameras))))
    if len(identities) != 1:
        raise ValueError('多版本相机数据的安装、设备或图像角色不一致')
    return mapping


def check_dataset(dataset, evidence, audit_report, *, require_normalization=True, source_digest_fn=None):
    """只接受由 Episode 转换器产出的本地 LeRobot v3 与独立核验凭据。"""
    manifest_path = dataset / "conversion_manifest.json"
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    proof = json.loads(evidence.read_text(encoding="utf-8"))
    audit = json.loads(audit_report.read_text(encoding="utf-8"))
    spec = data_spec(manifest)
    effort_mode = spec['control_mode'] == 'position_effort'
    complete_task = manifest.get('purpose') == 'complete_task'
    arms = ('left', 'right') if manifest.get('arm_mode') == 'BIMANUAL' else (manifest.get('arm_mode', '').lower(),)
    if effort_mode and (any(manifest.get(key) != value or proof.get(key) != value
                            for key, value in spec.items())):
        raise ValueError('力矩数据的字段顺序、来源、单位及维度须与独立证据一致')
    gripper_space = manifest.get("gripper_space", "zero-corrected")
    if gripper_space not in ("raw", "zero-corrected"):
        raise ValueError("转换清单的 gripper_space 无效")
    if "gripper_space" in manifest:
        if proof.get("gripper_space") != gripper_space:
            raise ValueError("训练核验证据与数据的夹爪数值空间不匹配")
        if gripper_space == "raw" and (manifest.get("gripper_calibration_applied") is not False
                                      or manifest.get("gripper_values_clipped") is not False):
            raise ValueError("原始夹爪数据不得应用零点校正或数值裁剪")
    action_source = manifest.get("action_source", "master_target")
    if action_source not in ("master_target", "follower_next_state"):
        raise ValueError("转换清单的 action_source 无效")
    expected_provenance = ("teleoperation_follower_next_state"
                           if action_source == "follower_next_state" else "human_demonstration")
    manifest_provenance = manifest.get(
        "action_provenance",
        "human_demonstration" if action_source == "master_target" else None)
    if (manifest.get("format") != "LeRobotDataset v3.0"
            or manifest.get("purpose") not in ('success_sft', 'complete_task')
            or manifest.get("arm_mode") not in ("LEFT", "RIGHT", 'BIMANUAL')
            or (complete_task and manifest.get('arm_mode') != 'BIMANUAL')
            or manifest.get("action_space") != spec['action_space']
            or manifest_provenance != expected_provenance
            or manifest.get("joint_names") != [f'{arm}.{joint}' for arm in arms
                for joint in (*[f'joint{i}' for i in range(1, 7)], 'gripper')]):
        raise ValueError("LeRobot 转换清单的 Piper 动作空间或位置顺序无效")
    episodes = manifest.get("episodes")
    if not isinstance(episodes, list) or not episodes or not all(isinstance(row, dict) for row in episodes):
        raise ValueError("转换清单没有 Episode")
    allowed_status = ({"verified_for_piper_pi05_training"} if require_normalization else
                      {"verified_for_piper_pi05_source_data", "verified_for_piper_pi05_training"})
    if (proof.get("status") not in allowed_status
            or proof.get("conversion_manifest_sha256") != digest(manifest_path)
            or proof.get("source_audit_sha256") != digest(audit_report)
            or proof.get("action_space") != spec['action_space']
            or proof.get("arm_mode") != manifest["arm_mode"]
            or proof.get("action_provenance") != expected_provenance
            or proof.get("action_source", "master_target") != action_source
            or proof.get("gripper_mapping_verified") is not True
            or proof.get("calibration_verified") is not True):
        raise ValueError("缺少与数据清单匹配的独立 Piper 训练核验证据")
    ids = {row.get("episode_id") for row in episodes}
    if any(not isinstance(value, str) or not value for value in ids) or len(ids) != len(episodes):
        raise ValueError("Episode ID 缺失或重复")
    source_ids = {row.get("source_episode_id", row["episode_id"]) for row in episodes}
    if any(not isinstance(value, str) or not value for value in source_ids):
        raise ValueError("源 Episode ID 缺失")
    completion_policy=manifest.get('completion_policy')
    if completion_policy is not None:
        if (not complete_task or completion_policy!=CONFIRMED_LAST_FRAME_POLICY
                or proof.get('completion_policy')!=completion_policy
                or audit.get('completion_policy')!=completion_policy):
            raise ValueError('完成帧人工复核策略与独立审计或训练证据不一致')
    audited = {row.get("episode_id"): row for row in audit.get("sources", [])
               if row.get("eligible") is True}
    if (audit.get("schema_version") != "piper_real_data_audit_v2"
            or audit.get("split_ready") is not True
            or audit.get("eligible_episode_count", 0) < len(source_ids)
            or source_ids - set(audited)):
        raise ValueError("独立来源审计未核准所有训练 Episode")
    labels = proof.get("episode_skills")
    skill_labels = ({None: 'complete_task'} if complete_task else SINGLE_ARM_SKILLS)
    if not isinstance(labels, dict) or set(labels) != ids or set(labels.values()) - set(skill_labels.values()):
        raise ValueError('核验证据须逐 Episode 标注 banana_in_box 或完整任务的 complete_task')
    episode_policy=manifest.get('split_policy')
    if episode_policy is not None:
        validate_episode_split_plan(episode_policy,sorted(source_ids))
        if audit.get('split_policy')!=episode_policy or proof.get('split_policy')!=episode_policy:
            raise ValueError('转换、审计和训练证据的 Episode 随机划分计划不一致')
    splits=('train','validation','test') if episode_policy else ('train','test')
    counts = {(split, skill): 0 for split in splits for skill in skill_labels.values()}
    groups = {split:set() for split in splits}
    counted_sources = set()
    source_splits={}
    for row in episodes:
        split = row.get("split")
        if split not in splits or not isinstance(row.get("frames"), int) or row["frames"] < ACTION_HORIZON:
            raise ValueError("Episode 划分或连续帧数不满足 16 步训练")
        skill, group_id, task_text = row.get("skill_id"), row.get("group_id"), row.get("task_text")
        source_id = row.get("source_episode_id", row["episode_id"])
        if source_id in source_splits and source_splits[source_id]!=split:
            raise ValueError('同一源 Episode 跨越数据划分')
        source_splits[source_id]=split
        if episode_policy and episode_policy['assignments'][source_id]!=split:
            raise ValueError('Episode 实际划分与固定随机计划不一致')
        audited_row = audited[source_id]
        if completion_policy and audited_row.get('completion_policy')!=completion_policy:
            raise ValueError('Episode 未按同一完成帧策略审计')
        if (skill not in skill_labels or labels[row["episode_id"]] != skill_labels[skill]
                or not isinstance(group_id, str) or not group_id.strip()
                or not isinstance(task_text, str) or not task_text.strip()
                or audited_row.get("kind") != "native_episode"
                or audited_row.get("source") != row.get("source")
                or audited_row.get("skill_id") != skill
                or audited_row.get("group_id") != group_id
                or audited_row.get("task_text") != task_text
                or audited_row.get("action_source", "master_target") != action_source
                or audited_row.get("suggested_split") != split):
            raise ValueError("Episode 技能、任务文本、场景组或审计切分不一致")
        if effort_mode and any(audited_row.get(key) != value for key, value in spec.items()):
            raise ValueError('来源审计未核验同一位置/力矩契约')
        source = Path(row.get("source", ""))
        if not source.is_absolute() or row.get("source_sha256") != (source_digest_fn or episode_source_digest)(source):
            raise ValueError("Episode 来源文件摘要不匹配")
        meta = json.loads((source / "episode.json").read_text(encoding="utf-8"))
        fields = meta.get("task_metadata")
        instruction = fields.get("language_instruction") if isinstance(fields, dict) else None
        if not isinstance(instruction, str) or not instruction.strip() or instruction.strip() != task_text:
            raise ValueError("Episode 的 task_metadata.language_instruction 缺失或与转换清单不一致")
        initial = fields.get("initial_conditions") if isinstance(fields, dict) else None
        if (meta.get("schema_version") != 2 or meta.get("mode") != ('task' if complete_task else 'skill')
                or meta.get("state") != "saved" or meta.get("episode_id") != source_id
                or meta.get("outcome") != "success" or meta.get("skill") != skill
                or not isinstance(fields, dict)
                or fields.get("arm_mode") != manifest["arm_mode"]
                or fields.get("time_domain") != "unix_ns"
                or fields.get("action_space") != data_spec(fields)['action_space']
                or fields.get("action_provenance") != expected_provenance
                or fields.get("action_source", "master_target") != action_source
                or fields.get("calibration_version") != row.get("calibration_version")
                or fields.get("data_convention_version") != row.get("data_convention_version")
                or not isinstance(initial, dict)
                or not isinstance(initial.get("perturbation_id"), str)
                or initial["perturbation_id"].strip() != group_id):
            raise ValueError("Episode v2 原子技能来源与转换清单不一致")
        if any(not isinstance(row.get(field), str) or not row[field].strip()
               for field in ("calibration_version", "data_convention_version")):
            raise ValueError("Episode 缺标定或原始数据约定版本")
        groups[split].add(group_id)
        # Multiple exported segments from one demonstration do not inflate the minimum demo count.
        if source_id not in counted_sources:
            counts[split, labels[row["episode_id"]]] += 1
            counted_sources.add(source_id)
    if not episode_policy and groups["train"] & groups["test"]:
        raise ValueError("同一 perturbation_id 场景组跨越训练/测试划分")
    if complete_task and len({row['task_text'] for row in episodes}) != 1:
        raise ValueError('完整任务训练必须使用同一固定语言指令')
    calibration = verified_calibration_versions(episodes, audited, proof)
    for field in ("data_convention_version",):
        versions = {row[field] for row in episodes}
        if len(versions) != 1 or proof.get(field) != next(iter(versions)):
            raise ValueError(f"{field} 在 Episode 和核验证据中不一致")
    if any(counts["train", skill] < 10 or counts["test", skill] < 3 for skill in skill_labels.values()):
        raise ValueError(f"每种训练任务至少需要 10 个训练 Episode 和 3 个测试 Episode：{counts}")
    if episode_policy and any(counts['validation',skill]<3 for skill in skill_labels.values()):
        raise ValueError('每种训练任务至少需要 3 个独立验证 Episode')
    for split in splits:
        if not (dataset / split / "meta" / "info.json").is_file():
            raise ValueError(f"{split} LeRobot v3 数据集不存在")
        if effort_mode:
            info = json.loads((dataset / split / 'meta/info.json').read_text())
            for key in ('action', 'observation.state', 'action_mask'):
                feature = info.get('features', {}).get(key, {})
                if feature.get('shape') != [spec['state_action_dim']] or feature.get('names') != spec['feature_names']:
                    raise ValueError(f'{split}.{key} 的实际 LeRobot 特征不是所声明的位置/力矩格式')
    source_evidence = {"arm_mode": manifest["arm_mode"],
            "calibration_version": calibration,
            "data_convention_version": proof["data_convention_version"],
            "counts": {f"{a}_{b}": v for (a, b), v in counts.items()},
            "conversion_manifest_sha256": digest(manifest_path), "evidence_sha256": digest(evidence),
            "source_audit_sha256": digest(audit_report),
            "train_dataset_sha256": dataset_files_digest(dataset / "train"),
            "train_episodes": sorted([
                {"episode_id": row["episode_id"],
                 "source_episode_id": row.get("source_episode_id", row["episode_id"]),
                 "source_sha256": row["source_sha256"], "frames": row["frames"], "group_id": row["group_id"]}
                for row in episodes if row["split"] == "train"], key=lambda row: row["episode_id"])}
    if "gripper_space" in manifest:
        source_evidence["gripper_space"] = gripper_space
    if completion_policy:source_evidence['completion_policy']=completion_policy
    if episode_policy:
        source_evidence['split_policy']=episode_policy
        source_evidence['validation_dataset_sha256']=dataset_files_digest(dataset/'validation')
        source_evidence['test_dataset_sha256']=dataset_files_digest(dataset/'test')
    if effort_mode:
        source_evidence.update(spec)
    if require_normalization:
        source_evidence.update(check_normalization(proof, source_evidence))
    return source_evidence


def build_config(repo_id, base_checkpoint, work_dir, steps, batch_size, arm_mode, *, finetune_mode="full",
                 gripper_space="zero-corrected", asset_id=ASSET_ID, assets_dir=None, control_mode='position', effort_action_source='follower_next_state'):
    """OpenPI 官方 API：独立图像槽、单臂或双臂位置/力矩、Piper 专属归一化。"""
    from openpi import transforms
    from openpi.models.pi0_config import Pi0Config
    from openpi.training import config as cfg
    from openpi.training import weight_loaders

    if arm_mode not in ("LEFT", "RIGHT", "BIMANUAL"):
        raise ValueError("arm_mode 必须为 LEFT/RIGHT/BIMANUAL")
    if finetune_mode not in ("full", "lora"):
        raise ValueError("finetune_mode 仅支持 full/lora")
    if gripper_space not in ("raw", "zero-corrected"):
        raise ValueError("gripper_space 必须为 raw 或 zero-corrected")
    spec = data_spec({'arm_mode': arm_mode, 'control_mode': control_mode, 'effort_action_source':effort_action_source})
    image_keys = {"top_rgb": "observation.images.top_rgb"}
    if arm_mode == "BIMANUAL":
        image_keys.update({f"{arm}_wrist_rgb": f"observation.images.{arm}_wrist_rgb"
                           for arm in ("left", "right")})
    else:
        image_keys["wrist_rgb"] = f"observation.images.{arm_mode.lower()}_wrist_rgb"
    repack = transforms.Group(inputs=[transforms.RepackTransform({
        "images": image_keys,
        "state": "observation.state", "actions": "action", "prompt": "task",
        **({'action_mask': 'action_mask'} if control_mode == 'position_effort' else {}),
    })])

    @dataclasses.dataclass(frozen=True)
    class PiperTransformFactory:
        def __call__(self, model_config):
            if not getattr(model_config, "pi05", False) or model_config.action_dim != 32:
                raise ValueError("Piper 适配仅支持 π0.5 的 32 维内部动作")
            return transforms.Group(inputs=[PiperInputs(arm_mode.lower(), gripper_space=gripper_space, control_mode=control_mode, effort_action_source=effort_action_source)],
                                    outputs=[PiperOutputs(arm_mode.lower(), gripper_space=gripper_space, control_mode=control_mode, effort_action_source=effort_action_source)])

    data = cfg.SimpleDataConfig(
        repo_id=repo_id,
        assets=cfg.AssetsConfig(asset_id=asset_id, assets_dir=assets_dir),
        base_config=cfg.DataConfig(action_sequence_keys=(("action", "action_mask") if control_mode == 'position_effort' else ("action",)), prompt_from_task=False,
                                   repack_transforms=repack),
        data_transforms=PiperTransformFactory(),
    )
    result = cfg.TrainConfig(
        name="pi05_piper_absolute_14" if arm_mode == "BIMANUAL" else CONFIG_NAME,
        exp_name="verified_piper",
        model=Pi0Config(pi05=True, action_dim=32, action_horizon=ACTION_HORIZON),
        data=data, weight_loader=weight_loaders.CheckpointWeightLoader(str(base_checkpoint / "params")),
        assets_base_dir=str(work_dir / "assets"), checkpoint_base_dir=str(work_dir / "checkpoints"),
        num_train_steps=steps, batch_size=batch_size, save_interval=min(1000, steps),
        log_interval=min(50, steps), wandb_enabled=False, num_workers=0,
        policy_metadata={"robot": "Piper", "action_space": "absolute_joint_position_14" if arm_mode == "BIMANUAL" else "absolute_joint_position_7",
                         "arm_mode": arm_mode,
                         "arm_order": ["left", "right"] if arm_mode == "BIMANUAL" else [arm_mode.lower()],
                         "gripper_space": gripper_space,
                         "state": "joint1..joint6 rad; gripper m", "action": "absolute joint1..joint6 rad; gripper m"},
    )
    if finetune_mode == "lora":
        from piper_pi05_lora import apply_lora_preset
        result = apply_lora_preset(result)
    if control_mode == 'position_effort':
        from piper_masked_training import MaskedPi0Config
        masked_model = MaskedPi0Config(**dataclasses.asdict(result.model))
        result = dataclasses.replace(result, name=result.name + '_position_effort_masked_v1', model=masked_model,
                                     freeze_filter=masked_model.get_freeze_filter(),
                                     policy_metadata={**result.policy_metadata, **spec,
                                         'state': '关节位置 rad；夹爪开口 m；末尾为各臂反馈力矩 N·m',
                                         'action': ('绝对位置 rad/m；末尾为各臂下一时刻实测力矩目标 N·m（保留符号）'
                                                    if effort_action_source=='follower_next_state' else
                                                    '绝对位置 rad/m；末尾为各臂指令力矩 N·m')})
    cfg._CONFIGS_DICT[result.name] = result
    return result


def load_validated_policy(openpi_root, checkpoint, record_path, evaluation_path):
    """推理入口：只加载有训练来源、逐文件摘要及独立留出集评估的 Piper 权重。"""
    record = json.loads(record_path.read_text(encoding="utf-8"))
    evaluation = json.loads(evaluation_path.read_text(encoding="utf-8"))
    if record.get("status") != "trained_unvalidated" or evaluation.get("status") != "piper_offline_validated":
        raise ValueError("Piper 权重尚未完成独立离线评估")
    if record.get("checkpoint_sha256") != checkpoint_hashes(checkpoint):
        raise ValueError("Piper checkpoint 文件摘要不匹配")
    verify_checkpoint_normalization(checkpoint, record)
    if evaluation.get("training_record_sha256") != digest(record_path):
        raise ValueError("离线评估未绑定此训练记录")
    check_openpi(openpi_root, Path(record["base_checkpoint"]))
    verify_base_checkpoint(Path(record["base_checkpoint"]))
    from openpi.policies import policy_config
    config = build_config("local/piper_train", Path(record["base_checkpoint"]),
                          record_path.parent, record["steps"], record["batch_size"], record["arm_mode"],
                          finetune_mode=record.get("finetune_mode", "full"),
                          gripper_space=record.get("gripper_space", "zero-corrected"),
                          control_mode=record.get('control_mode', 'position'),effort_action_source=recorded_effort_source(record))
    return policy_config.create_trained_policy(config, checkpoint)


def main():
    parser = argparse.ArgumentParser(description="Piper π0.5 离线训练门禁与配置；不连接 ROS/CAN")
    parser.add_argument("--openpi-root", type=Path, required=True)
    parser.add_argument("--base-checkpoint", type=Path, required=True)
    parser.add_argument("--dataset", type=Path, required=True)
    parser.add_argument("--evidence", type=Path, required=True)
    parser.add_argument("--audit-report", type=Path, required=True)
    parser.add_argument("--work-dir", type=Path, required=True)
    parser.add_argument("--lerobot-v3-site-packages", type=Path,
                        help="隔离安装 lerobot==0.4.4 的 site-packages；固定 OpenPI 源码保持不变")
    parser.add_argument("--finetune-mode", choices=("full", "lora"), default="full",
                        help="lora 使用 RTX 5880 Ada 48 GB 双分支 LoRA 预设，默认 2000 步、batch=32")
    parser.add_argument("--steps", type=int)
    parser.add_argument("--batch-size", type=int)
    stage = parser.add_mutually_exclusive_group()
    stage.add_argument("--prepare-normalization", action="store_true",
                       help="来源门禁通过后仅从 train 计算统计，输出待独立核验资产，不训练")
    stage.add_argument("--train", action="store_true", help="门禁通过后使用已独立核准的统计资产微调，不重新计算")
    parser.add_argument("--normalization-version", help="--prepare-normalization 生成的独立训练统计版本")
    args = parser.parse_args()
    if args.finetune_mode == "lora":
        from piper_pi05_lora import load_preset
        preset = load_preset()
        args.steps = preset["num_train_steps"] if args.steps is None else args.steps
        args.batch_size = preset["batch_size"] if args.batch_size is None else args.batch_size
        for key, value in preset["runtime_environment"].items():
            os.environ.setdefault(key, value)
    else:
        args.steps = 20000 if args.steps is None else args.steps
        args.batch_size = 8 if args.batch_size is None else args.batch_size
    if args.steps <= 0 or args.batch_size <= 0:
        parser.error("steps 和 batch-size 必须为正整数")
    if args.prepare_normalization and not args.normalization_version:
        parser.error("--prepare-normalization 需要 --normalization-version")
    if args.normalization_version and not args.prepare_normalization:
        parser.error("--normalization-version 只用于 --prepare-normalization")
    try:
        evidence = check_dataset(args.dataset, args.evidence, args.audit_report,
                                 require_normalization=not args.prepare_normalization)
        if args.prepare_normalization and not normalization_version_valid(
                args.normalization_version, evidence["data_convention_version"]):
            raise ValueError("统计版本不能为空、UNVERIFIED 或原始数据约定版本")
        revision = check_openpi(args.openpi_root, args.base_checkpoint)
        if args.lerobot_v3_site_packages is None:
            raise ValueError("训练读取预检缺少 --lerobot-v3-site-packages")
        install_lerobot_v3_compat(args.lerobot_v3_site_packages)
        reader = verify_openpi_v3_reader(args.dataset, args.base_checkpoint, evidence["arm_mode"],
                                        finetune_mode=args.finetune_mode,
                                        gripper_space=evidence.get("gripper_space", "zero-corrected"),
                                        control_mode=evidence.get('control_mode', 'position'),effort_action_source=recorded_effort_source(evidence))
        if not args.train and not args.prepare_normalization:
            print(json.dumps({"status": "data_gate_and_v3_reader_passed", "openpi_commit": revision,
                              "finetune_mode": args.finetune_mode,
                              "v3_reader": reader,
                              **evidence}, ensure_ascii=False, indent=2))
            return 0
        verify_base_checkpoint(args.base_checkpoint)
        check_work_dir(args.work_dir, args.dataset)
        # LeRobot 的本地 repo_id 解析依赖 HF_LEROBOT_HOME；只建立到经核验数据的只读引用。
        home = args.work_dir / "lerobot"
        repo = home / "local" / "piper_train"
        repo.parent.mkdir(parents=True)
        repo.symlink_to((args.dataset / "train").resolve(), target_is_directory=True)
        os.environ["HF_LEROBOT_HOME"] = str(home)
        import lerobot.datasets.lerobot_dataset as dataset_v3
        dataset_v3.HF_LEROBOT_HOME = home
        cfg = build_config("local/piper_train", args.base_checkpoint, args.work_dir,
                           args.steps, 1 if args.prepare_normalization else args.batch_size, evidence["arm_mode"],
                           finetune_mode=args.finetune_mode,
                           gripper_space=evidence.get("gripper_space", "zero-corrected"),
                           control_mode=evidence.get('control_mode', 'position'),effort_action_source=recorded_effort_source(evidence))
        asset = cfg.assets_dirs / ASSET_ID / "norm_stats.json"
        if not args.prepare_normalization:
            asset.parent.mkdir(parents=True, exist_ok=True)
            approved = evidence_file(evidence["normalization"], "已核准归一化资产")
            shutil.copyfile(approved, asset)
            if digest(asset) != evidence["normalization"]["sha256"]:
                raise ValueError("复制后的训练归一化资产 SHA-256 不匹配")
        with (args.work_dir / "training.log").open("w", encoding="utf-8") as log:
            with redirect_stdout(log), redirect_stderr(log):
                run_openpi_script(args.openpi_root,
                                  "compute_norm_stats.py" if args.prepare_normalization else "train.py", cfg)
                log.flush()
        current_evidence = check_dataset(args.dataset, args.evidence, args.audit_report,
                                         require_normalization=not args.prepare_normalization)
        if current_evidence != evidence:
            raise ValueError("统计计算或训练期间数据、独立证据或来源审计发生变化")
        if args.prepare_normalization:
            result = write_normalization_provenance(
                asset, evidence, args.normalization_version, args.work_dir / "normalization_provenance.json")
            print(json.dumps(result, ensure_ascii=False, indent=2))
            return 0
        steps = sorted((path for path in cfg.checkpoint_dir.iterdir() if path.is_dir() and path.name.isdigit()),
                       key=lambda path: int(path.name))
        if not steps:
            raise ValueError("openpi 训练未生成 checkpoint")
        checkpoint = steps[-1]
        normalization_binding = bind_checkpoint_normalization(checkpoint, evidence)
        hashes = checkpoint_hashes(checkpoint)
        record = {"status": "trained_unvalidated", "openpi_commit": revision,
                  "base_checkpoint": str(args.base_checkpoint.resolve()), **evidence,
                  "config": getattr(cfg, "name", CONFIG_NAME), "finetune_mode": args.finetune_mode,
                  "steps": args.steps, "batch_size": args.batch_size,
                  "checkpoint_dir": str(checkpoint), "checkpoint_sha256": hashes,
                  **normalization_binding,
                  "training_log_sha256": digest(args.work_dir / "training.log")}
        (args.work_dir / "training_record.json").write_text(json.dumps(record, ensure_ascii=False, indent=2), encoding="utf-8")
        print(json.dumps(record, ensure_ascii=False, indent=2))
        return 0
    except (ValueError, FileNotFoundError, KeyError, OSError) as error:
        print(f"拒绝：{error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
