#!/usr/bin/env python3
"""Piper π0.5 的纯离线状态、图像和绝对动作适配；运行：python3 tools/vla_contract/piper_pi05_adapter.py --self-test。"""

import argparse
import numpy as np
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from piper_control_schema import control_spec


ACTION_SPACE = "absolute_joint_position_7"
JOINT_NAMES = tuple(f"joint{i}" for i in range(1, 7)) + ("gripper",)
STATE_DIM = ACTION_DIM = 7
MODEL_ACTION_DIM = 32
ACTION_HORIZON = 16


def _vector(value, *, sequence=False, gripper_space="zero-corrected", dim=7, control_mode='position', effort_action_source='follower_next_state'):
    if gripper_space not in ("raw", "zero-corrected"):
        raise ValueError("gripper_space 必须为 raw 或 zero-corrected")
    array = np.asarray(value, dtype=np.float32)
    if sequence:
        if array.ndim != 2 or array.shape[1] != dim or array.shape[0] != ACTION_HORIZON:
            raise ValueError(f"Piper action 必须为 {ACTION_HORIZON}×{dim} 的绝对目标")
    elif array.shape != (dim,):
        raise ValueError(f"Piper state 必须为 {dim} 维：位置使用 rad/m，新增夹爪力矩使用 N·m")
    if not np.isfinite(array).all():
        raise ValueError("Piper 状态或动作含非有限数")
    position_dim = dim if control_mode == 'position' else dim // 8 * 7
    if gripper_space == "zero-corrected" and np.any(array[..., 6:position_dim:7] < 0):
        raise ValueError("旧版零点校正空间中的夹爪开口为负")
    low, high = (-32.768, 32.767) if effort_action_source == 'follower_next_state' else (0.,5.)
    if sequence and control_mode == 'position_effort' and np.any(
            (array[..., position_dim:] < low) | (array[..., position_dim:] > high)):
        raise ValueError(f'夹爪动作力矩须在 {low}～{high} N·m 内，且来源语义必须明确')
    return array


def _image(value, *, truncate=False):
    array = np.asarray(value)
    if array.shape == (3, 480, 640):
        array = np.transpose(array, (1, 2, 0))
    if array.shape != (480, 640, 3):
        raise ValueError("Piper 图像必须为 640×480 RGB")
    if np.issubdtype(array.dtype, np.floating):
        if not np.isfinite(array).all() or array.min() < 0 or array.max() > 1:
            raise ValueError("浮点图像必须在 [0,1] 内")
        array = ((array * 255) if truncate else np.rint(array * 255)).astype(np.uint8)
    elif array.dtype != np.uint8:
        raise ValueError("图像 dtype 必须是 uint8 或 [0,1] 浮点数")
    return array


class PiperInputs:
    """LeRobot 观测或同名推理输入到 openpi 模型输入，保留绝对位置语义。"""

    def __init__(self, arm="left", *, gripper_space="zero-corrected", control_mode='position', effort_action_source='follower_next_state'):
        if arm not in ("left", "right", "bimanual"):
            raise ValueError("arm 必须为 left/right/bimanual")
        if gripper_space not in ("raw", "zero-corrected"):
            raise ValueError("gripper_space 必须为 raw 或 zero-corrected")
        self.dim = control_spec(control_mode, ('left', 'right') if arm == 'bimanual' else (arm,), effort_action_source)['state_action_dim']
        self.control_mode = control_mode
        self.effort_action_source = effort_action_source
        self.arm = arm
        self.gripper_space = gripper_space

    def __call__(self, data):
        if set(data) - {"images", "state", "actions", "prompt", 'action_mask'}:
            raise ValueError("Piper 输入含未知字段")
        if not {"images", "state", "prompt"} <= set(data):
            raise ValueError("Piper 输入缺图像、状态或任务文本")
        images = data["images"]
        if self.arm == "bimanual":
            if set(images) != {"top_rgb", "left_wrist_rgb", "right_wrist_rgb"}:
                raise ValueError("双臂 Piper 需要 top_rgb、left_wrist_rgb 和 right_wrist_rgb")
            top = _image(images["top_rgb"], truncate=True)
            left_image = _image(images["left_wrist_rgb"], truncate=True)
            right_image = _image(images["right_wrist_rgb"], truncate=True)
        else:
            if set(images) != {"top_rgb", "wrist_rgb"}:
                raise ValueError("单臂 Piper 需要 top_rgb 和 wrist_rgb")
            top, wrist = _image(images["top_rgb"]), _image(images["wrist_rgb"])
            left_image = wrist if self.arm == "left" else np.zeros_like(top)
            right_image = wrist if self.arm == "right" else np.zeros_like(top)
        prompt = data["prompt"]
        if isinstance(prompt, bytes):
            prompt = prompt.decode("utf-8")
        if not isinstance(prompt, str) or not prompt.strip():
            raise ValueError("任务文本必须非空")
        left = self.arm in ("left", "bimanual")
        right = self.arm in ("right", "bimanual")
        result = {
            "state": _vector(data["state"], gripper_space=self.gripper_space, dim=self.dim, control_mode=self.control_mode),
            "image": {"base_0_rgb": top, "left_wrist_0_rgb": left_image,
                      "right_wrist_0_rgb": right_image},
            "image_mask": {"base_0_rgb": np.True_, "left_wrist_0_rgb": np.bool_(left),
                           "right_wrist_0_rgb": np.bool_(right)},
            "prompt": prompt,
        }
        if "actions" in data:
            actions = data['actions']
            if self.control_mode == 'position_effort':
                if 'action_mask' not in data:
                    raise ValueError('位置/力矩训练必须提供 action_mask，旧数据须重新转换')
                mask = np.asarray(data['action_mask'])
                if (mask.shape != (ACTION_HORIZON, self.dim) or not np.isin(mask, (0, 1)).all()
                        or not np.all(mask[:, :self.dim // 8 * 7])):
                    raise ValueError('action_mask 必须与动作窗口同形、仅含 0/1，且位置维有效')
                actions = np.where(mask, np.asarray(actions), 0.)
                result['action_mask'] = np.pad(mask.astype(bool), ((0, 0), (0, MODEL_ACTION_DIM-self.dim)))
            result["actions"] = _vector(actions, sequence=True, gripper_space=self.gripper_space,
                                        dim=self.dim, control_mode=self.control_mode, effort_action_source=self.effort_action_source)
        return result


class PiperOutputs:
    """按契约提取 7/14 维位置动作，或末尾追加力矩的 8/16 维动作。"""

    def __init__(self, arm="left", *, gripper_space="zero-corrected", control_mode='position', effort_action_source='follower_next_state'):
        contract = PiperInputs(arm, gripper_space=gripper_space, control_mode=control_mode, effort_action_source=effort_action_source)
        self.dim = contract.dim
        self.control_mode = control_mode
        self.effort_action_source = effort_action_source
        self.gripper_space = gripper_space

    def __call__(self, data):
        actions = np.asarray(data["actions"], dtype=np.float32)
        if actions.shape != (ACTION_HORIZON, MODEL_ACTION_DIM) or not np.isfinite(actions).all():
            raise ValueError("模型动作必须为有限的 16×32")
        return {"actions": _vector(actions[:, :self.dim], sequence=True,
                                   gripper_space=self.gripper_space, dim=self.dim, control_mode=self.control_mode,
                                   effort_action_source=self.effort_action_source)}


def self_test():
    image = np.zeros((480, 640, 3), dtype=np.uint8)
    state = np.zeros(7, dtype=np.float32)
    actions = np.zeros((ACTION_HORIZON, ACTION_DIM), dtype=np.float32)
    result = PiperInputs()({"images": {"top_rgb": image, "wrist_rgb": image},
                            "state": state, "actions": actions, "prompt": "抓取香蕉"})
    assert result["state"].shape == (7,) and result["actions"].shape == (16, 7)
    right = PiperInputs("right")({"images": {"top_rgb": image, "wrist_rgb": image},
                                  "state": state, "prompt": "放下香蕉"})
    assert right["image_mask"]["right_wrist_0_rgb"] and not right["image_mask"]["left_wrist_0_rgb"]
    assert PiperOutputs()({"actions": np.zeros((16, 32))})["actions"].shape == (16, 7)
    np.testing.assert_array_equal(_vector([0] * 6 + [-0.0018], gripper_space="raw"),
                                  np.array([0] * 6 + [-0.0018], dtype=np.float32))
    for invalid in (np.full(7, np.nan), np.zeros(6)):
        try:
            _vector(invalid)
        except ValueError:
            continue
        raise AssertionError("无效状态未被拒绝")
    print("通过：Piper 形状、单位契约和拒绝路径")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Piper π0.5 纯离线动作适配检查")
    parser.add_argument("--self-test", action="store_true", required=True)
    parser.parse_args()
    self_test()
