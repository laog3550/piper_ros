"""已核验双臂 checkpoint 的离线推理入口；不连接 ROS/CAN。"""
import dataclasses
import json
from pathlib import Path

from piper_pi05_openpi import OPENPI_COMMIT, build_config, check_openpi, checkpoint_hashes, digest


def verify_evidence(checkpoint, record_path, evaluation_dir):
    checkpoint, record_path, evaluation_dir = map(Path, (checkpoint, record_path, evaluation_dir))
    integrity_path = evaluation_dir / "integrity.json"
    integrity = json.loads(integrity_path.read_text())
    evaluation = json.loads((evaluation_dir / "evaluation.json").read_text())
    record = json.loads(record_path.read_text())
    if (record.get("arm_mode") != "BIMANUAL" or record.get("openpi_commit") != OPENPI_COMMIT
            or not record.get("adapter", "").startswith("AlohaInputs(adapt_to_pi=False)")):
        raise ValueError("训练记录不是当前支持的双臂原始位置契约")
    if (integrity.get("status") != "integrity_passed"
            or evaluation.get("status") != "offline_validation_completed"
            or evaluation.get("integrity_sha256") != digest(integrity_path)
            or integrity.get("training_record_sha256") != digest(record_path)
            or any(Path(item.get("checkpoint", "")).resolve() != checkpoint.resolve()
                   for item in (integrity, evaluation))
            or Path(record["checkpoint_dir"]).resolve() != checkpoint.resolve()):
        raise ValueError("checkpoint、训练记录与独立离线评估未正确绑定")
    if checkpoint_hashes(checkpoint) != integrity.get("checkpoint_sha256"):
        raise ValueError("checkpoint 文件摘要不匹配")
    asset = Path(integrity["normalization"])
    if (not asset.resolve().is_relative_to((checkpoint / "assets").resolve())
            or digest(asset) != integrity["normalization_sha256"]
            or digest(asset) != record["train_only_normalization"]["sha256"]):
        raise ValueError("归一化资产未绑定 checkpoint")
    from piper_pi05_openpi import normalization_stats
    normalization_stats(asset, dim=14)
    asset_id = str(asset.relative_to(checkpoint / "assets").parent)
    return record, asset_id


def load_bimanual_policy(openpi_root, checkpoint, record_path, evaluation_dir, *, seed=0):
    """加载保留原始混合精度的策略。评估绑定只证明离线可加载，不代表闭环验收。"""
    checkpoint = Path(checkpoint)
    record, asset_id = verify_evidence(checkpoint, record_path, evaluation_dir)
    check_openpi(Path(openpi_root), checkpoint)
    from openpi.models.pi0_config import Pi0Config
    from openpi.models import model as model_api
    from openpi.policies.policy import Policy
    from openpi import transforms
    import jax

    model_config = Pi0Config(**record["model"])
    if not model_config.pi05 or model_config.action_dim != 32 or model_config.action_horizon != 16:
        raise ValueError("双臂入口要求 π0.5、32 维内部动作及 16 步窗口")
    config = build_config(asset_id, checkpoint, Path(record_path).parent, 1, 1, "BIMANUAL",
                          gripper_space="raw", asset_id=asset_id, assets_dir=str(checkpoint / "assets"))
    config = dataclasses.replace(config, model=model_config)
    dc = config.data.create(checkpoint / "assets", model_config)
    model = model_config.load(model_api.restore_params(checkpoint / "params", dtype=None),
                              remove_extra_params=False)
    model.eval()
    policy = Policy(model,
                  transforms=[*dc.data_transforms.inputs,
                              transforms.Normalize(dc.norm_stats, use_quantiles=dc.use_quantile_norm),
                              *dc.model_transforms.inputs],
                  output_transforms=[*dc.model_transforms.outputs,
                                     transforms.Unnormalize(dc.norm_stats, use_quantiles=dc.use_quantile_norm),
                                     *dc.data_transforms.outputs],
                  sample_kwargs={"num_steps": 10}, metadata=config.policy_metadata)
    # 固定版本 Policy 对 rng 使用 Python 的 or；typed key 不能作布尔转换。
    policy._rng = jax.random.key(seed)
    return policy


def main():
    import argparse
    import numpy as np
    parser = argparse.ArgumentParser(description="双臂 π0.5 离线推理，不连接 ROS/CAN")
    parser.add_argument("--profile", type=Path, required=True, help="checkpoint 与评估绑定配置")
    parser.add_argument("--observation", type=Path, required=True, help="包含 state、三路 RGB 和 prompt 的 NPZ")
    parser.add_argument("--output", type=Path, required=True, help="新建动作 NPZ，不覆盖已有文件")
    args = parser.parse_args()
    profile = json.loads(args.profile.read_text())
    if args.output.exists():
        parser.error("输出文件已存在")
    with np.load(args.observation, allow_pickle=False) as source:
        obs = {"state": source["state"], "prompt": str(source["prompt"].item()),
               "images": {name: source[name] for name in ("top_rgb", "left_wrist_rgb", "right_wrist_rgb")}}
    from piper_pi05_adapter import PiperInputs
    PiperInputs("bimanual", gripper_space="raw")(obs)
    policy = load_bimanual_policy(**profile)
    actions = policy.infer(obs)["actions"]
    with args.output.open("xb") as stream:
        np.savez(stream, actions=actions, left_actions=actions[:, :7], right_actions=actions[:, 7:14])
    print(f"离线推理完成：{actions.shape}；左臂与右臂动作已保存至 {args.output}")


if __name__ == "__main__":
    main()
