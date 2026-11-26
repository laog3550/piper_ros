# 双臂 π0.5 推理适配

当前入口为 `tools/vla_contract/piper_pi05_bimanual.py`，配置为 `config/pi05_bimanual_checkpoint1199.json`。加载最终 checkpoint `1199`，校验训练记录、独立评估、逐文件摘要与 checkpoint 内归一化资产，保留冻结参数和可训练参数的原始混合精度。此入口只做离线推理，不发布 ROS 话题或发送 CAN 指令。

## 输入输出约定

- `state`：float32、形状 `(14,)`，依次为左臂 joint1..joint6、左夹爪、右臂 joint1..joint6、右夹爪；关节单位 rad，夹爪单位 m。
- `images`：必须同时包含 `top_rgb`、`left_wrist_rgb`、`right_wrist_rgb`，分别进入模型 base、left_wrist、right_wrist 槽位，三个 mask 均为真。支持 `(480,640,3)` 或 `(3,480,640)` RGB，uint8 或 `[0,1]` 浮点；双臂浮点转 uint8 与训练路径一样采用截断。
- `prompt`：非空任务文本。
- `actions`：输出 `(16,14)` 绝对目标；`[:, :7]` 为左臂，`[:, 7:14]` 为右臂。内部 32 维 padding 不进入输出。不翻转关节符号、不加夹爪偏移、不裁剪原始负夹爪值。

`PiperInputs`、`PiperOutputs` 新增 `arm="bimanual"`，双臂原始位置使用 `gripper_space="raw"`。`build_config` 支持 `BIMANUAL`、独立 `asset_id` 与 `assets_dir`。既有单臂默认行为保持不变。旧单臂训练来源门禁与 `load_validated_policy` 不接收本次实验记录；当前权重必须使用上述双臂入口，不能复用旧单臂加载函数。

## 使用

在项目根目录执行。NPZ 观测文件包含 `state`、`top_rgb`、`left_wrist_rgb`、`right_wrist_rgb`、标量字符串 `prompt`，不使用 pickle。

```bash
PYTHONPATH=/home/mips/.codex/worktrees/f8fc/piper_ros/.offline/lerobot-v3/lib/python3.11/site-packages:/home/mips/piper_ros/tools/vla_contract \
JAX_PLATFORMS=cuda XLA_PYTHON_CLIENT_PREALLOCATE=false \
/home/mips/piper_tjp/data/toolchains/openpi-215abfb217db/.venv-piper/bin/python \
  /home/mips/piper_ros/tools/vla_contract/piper_pi05_bimanual.py \
  --profile /home/mips/piper_ros/config/pi05_bimanual_checkpoint1199.json \
  --observation /绝对路径/observation.npz \
  --output /绝对路径/actions.npz
```

输出包含 `actions`、`left_actions` 和 `right_actions`。Python 调用可使用 `load_bimanual_policy(**profile).infer(obs)`，其中 profile 为上述 JSON；策略应加载一次后复用。

## 验证范围

单元测试覆盖双臂顺序、原始夹爪、三相机槽位、错误维度、缺失相机、非有限数、双侧零点校正检查及浮点图像转换。另执行既有单臂和归一化门禁回归测试。

真实权重验证脚本与结果位于 `/home/mips/pi05_datas/evaluations/pi05_bimanual_adapter_20261124`：从四条留出 Episode 各取一帧，对比新旧完整预处理；共享已加载权重、固定扩散噪声，对比新旧推理输出。该验证证明适配一致性，不重新评估模型质量。

此前评估中首动作与夹爪仍弱于保持当前状态基线。适配完成不等于实机闭环通过；ROS 实时观测采集、控制器执行与实机成功率不在此离线入口范围内。

2026-11-24 验证结果：38 项相关测试通过（单臂适配 8 项、双臂 5 项、归一化门禁 17 项、真实 OpenPI 环境 LoRA 8 项）。四条留出 Episode 的样本均通过完整预处理比较，输出均为有限的 `(16,14)`；新旧输出统一为 float32 后逐元素相等，与原反归一化高精度输出的最大舍入差为 `2.94e-8`。本次训练更新数和机器人指令数均为 0。
