# 从臂夹爪实测力矩的采集、转换与训练

## 当前契约

默认采用 `control_mode=position_effort`、`effort_action_source=follower_next_state`。学习的是从臂下一时刻的**实测力矩目标**，单位 N·m，保留正负号。它不是主臂发送的力矩参数，也不是指尖夹持力 N。

| 索引（从 0 开始） | `observation.state` | `action` |
| --- | --- | --- |
| 0～5 | 左臂当前关节位置，rad | 左臂下一状态关节位置，rad |
| 6 | 左夹爪当前开口，m | 左夹爪下一状态开口，m |
| 7～12 | 右臂当前关节位置，rad | 右臂下一状态关节位置，rad |
| 13 | 右夹爪当前开口，m | 右夹爪下一状态开口，m |
| 14 | 左夹爪当前实测力矩，N·m | 左夹爪下一状态实测力矩目标，N·m |
| 15 | 右夹爪当前实测力矩，N·m | 右夹爪下一状态实测力矩目标，N·m |

双臂实际数据和输出为 16 维；单臂为 8 维。π0.5 内部仍为 32 维，通过 padding 保持预训练参数形状不变。动作块仍为 16 步，双臂的模型内部张量为 `(batch,16,32)`，适配器输出为 `(16,16)`。32 是内部容量，不是机器人有效动作数量。

共用契约为 `tools/piper_control_schema.py`。默认力矩版本为 `piper_gripper_effort/2`，动作来源为 `follower_next_state_0x2A8`，语义为 `desired_measured_effort_nm`，顺序为 `positions_then_efforts`。有符号 int16 的编码范围为 `−32.768～32.767 N·m`；该范围只是数据解码范围，不能作为硬件执行上限。

`action_source` 继续独立决定位置动作来源。默认位置也使用 `follower_next_state`，力矩目标和下一状态夹爪位置取自同一条原始 `0x2A8` 帧；当前观测的开口与力矩也来自同一条反馈帧。10 Hz 数据使用下一采样时刻作为动作参考，观测不会混入未来反馈。转换器核对接口、Header、原始字节、解码字段、使能、故障及时间窗口。

显式 `--effort-action-source command` 保留旧的指令标签模式，来源为主臂 `0x159`，范围 `0～5 N·m`。该模式与默认实测目标的语义不同，清单、独立证据、统计和运行配置不能混用。

## 采集与时间对齐

仓库配置 `config/episode_recorder.pi05.json` 已设置：

```json
{
  "control_mode": "position_effort",
  "action_source": "follower_next_state",
  "effort_action_source": "follower_next_state"
}
```

实际使用的 `/tmp` 等自定义配置也需要同步这两个新字段，并重启录制器和控制台。旧进程不会热加载修改。省略 `control_mode` 的旧配置保留纯位置行为。

默认模式要求录制从臂原始反馈。启动门禁检查连续新鲜、已落盘的有效夹爪反馈，不要求主臂重发力矩指令。主臂指令仍可作为参考录制，不决定实测力矩标签有效性。

连续片段只由图像与位置来源决定，力矩标签另行核验。缺少下一状态力矩、反馈失能、故障或超窗时，相关力矩维保存占位值 0 并设置 `action_mask=0`；有效位置维仍为 1。占位 0 不表示物理零力矩。原始字节与解码字段冲突仍作为来源损坏拒绝。

旧 `command` 模式按各臂独立的最后一条有效夹爪指令锁存标签，并要求期间存在连续健康反馈。未观察到初始指令、反馈中断或失能会使标签未知，直到重新建立有效指令锚点；不会把一条指令当作每 100 ms 必须重发的连续状态流。

## LeRobot 转换与审计

使用已安装 `rosbags==0.11.7`、`lerobot==0.4.4` 的环境。完整任务示例：

```bash
python tools/episode_recorder/to_lerobot.py INPUT_EPISODES NEW_DATASET \
  --repo-id local/piper_effort --arm-mode BIMANUAL --input-format can-vector \
  --control-mode position_effort --action-source follower_next_state \
  --effort-action-source follower_next_state --gripper-space raw \
  --gripper-calibration config/gripper_collection_calibration.20261112.json \
  --fps 10 --max-age-ms 100 --max-can-skew-ms 30 \
  --max-camera-skew-ms 40 --max-source-skew-ms 40 --purpose complete_task

python tools/episode_recorder/audit_real_data.py DATA_ROOT \
  --episode-root INPUT_EPISODES --purpose complete_task \
  --control-mode position_effort --action-source follower_next_state \
  --effort-action-source follower_next_state \
  --gripper-calibration config/gripper_collection_calibration.20261112.json \
  --max-camera-skew-ms 40 --max-source-skew-ms 40 --output NEW_AUDIT.json
```

旧袋可显式指定新模式，从保存的原始反馈重新生成标签，不改写原始 Episode。此前按主臂指令转换的数据不能只修改元数据后使用，必须重新转换并计算统计。

`conversion_manifest.json` 记录有效维度、字段名称、力矩来源、语义及掩码契约。LeRobot 增加与动作同形的 `action_mask`；`source_timestamps.jsonl` 单独保留当前和目标夹爪反馈时间，不把未来动作时间混入当前图像/状态的同步跨度。`source_quality.gripper_effort` 记录各臂有效数、未知数、原因、最小值、最大值及是否恒定。

原有相机、标定、完整任务阶段、完成帧、成功标注和场景组划分门禁继续适用。有效连续帧不等于已具备成功训练资格。静止尾检查只比较位置，不用力矩噪声充当运动。

## 归一化与训练

训练入口为 `tools/vla_contract/piper_pi05_openpi.py`，支持 full 和 LoRA。使用新的空工作目录和新统计：

```bash
python tools/vla_contract/piper_pi05_openpi.py \
  --openpi-root OPENPI_ROOT --base-checkpoint BASE_CHECKPOINT \
  --dataset NEW_DATASET --evidence SOURCE_EVIDENCE.json --audit-report NEW_AUDIT.json \
  --work-dir NEW_STATS_WORKDIR --lerobot-v3-site-packages LEROBOT_V3_SITE_PACKAGES \
  --finetune-mode lora --prepare-normalization --normalization-version piper_measured_effort_v2
```

统计经独立核验并更新证据后，再启动训练：

```bash
python tools/vla_contract/piper_pi05_openpi.py \
  --openpi-root OPENPI_ROOT --base-checkpoint BASE_CHECKPOINT \
  --dataset NEW_DATASET --evidence TRAIN_EVIDENCE.json --audit-report NEW_AUDIT.json \
  --work-dir NEW_TRAIN_WORKDIR --lerobot-v3-site-packages LEROBOT_V3_SITE_PACKAGES \
  --finetune-mode lora --train
```

门禁要求转换清单、实际 LeRobot 特征、逐 Episode 来源审计与独立证据一致，包含 `effort_action_source`、`gripper_effort`、`action_mask` 等完整契约。每种任务仍至少需要 10 条训练示教、3 条测试示教，并保持场景组独立。

`piper_masked_training.py` 在固定 OpenPI 版本上提供本地扩展，不修改上游源码。数据加载器把逐维掩码送入模型；训练只计算有效维度的 flow matching 损失，再按每步有效维数取平均。未知标签不通过加噪输入泄漏任意占位值，内部 padding 维也不参与监督。仅添加掩码列、继续用上游无掩码损失是不够的。

归一化只读 train，每个动作维独立排除掩码为 0 的值。统计保存 `masking.schema_version=piper_action_mask/1` 及每维有效计数，有效样本少于 2 则拒绝。来源凭据和 checkpoint 资产绑定新契约、统计版本及 SHA-256。旧 14 维统计或旧指令力矩统计不能复用。

32 维参数布局保持兼容，为已有权重迁移提供形状基础；基础训练入口仍校验官方基础权重指纹。新增的 `continue_pi05_effort.py` 支持从已固定指纹的历史 LoRA 权重启动新优化器续训，保留原始权重，详见 [本次续训说明](PI05_EFFORT_CONTINUE_TRAINING_20261127.md)。原有 14 维模型不会因采集配置变化而自动获得力矩预测能力。

## 推理与反馈执行

完整实现见 `docs/PI05_GRIPPER_POSITION_EFFORT_20261127.md`。16 维运行配置须明确声明新控制契约，并使用重新训练、独立核验的模型及 16 维统计。只读实时观测新增与夹爪位置同帧的两维有符号反馈；输出适配器保留两维力矩目标。

执行时显式启用 `--gripper-feedback-control` 并提供经实机标定的 `--gripper-closing-sign LEFT RIGHT`。执行层进行方向映射和有界反馈跟踪，将实测力矩目标转换为非负的 `0x159` 参数。不能直接把反馈目标取绝对值当作指令参数。已有运行配置仍使用 14 维模型和固定力矩，未自动切换或猜测符号。

## episode 92 只读复核

对 `2afaa1f9e5cd426db51074a788b77e94` 的同一原始袋、网格和阈值重新对照：纯位置和新实测力矩方案均为 491/492 帧、1 个 491 帧连续片段，额外位置丢帧为 0。唯一排除帧为起始左臂 Header 超出录制区间。

左右各 491 个力矩标签全部有效，左侧约 `−1.560～0.500 N·m`，右侧约 `−0.600～0.262 N·m`，均非恒定。原始数据的大小、mtime 和元数据摘要保持不变。该次只读复核时缺少 `task_complete` 标注；随后按用户确认补记了最后顶部帧，但该完成帧不在连续有效来源片段内，仍未纳入本次完整任务续训。

复核证据位于 `.offline/episode_000092_effort_diagnosis/measured_feedback/`。离线回归覆盖真实 rosbag/LeRobot 往返、缺失掩码、统计排除、掩码损失及梯度、full/LoRA 变换、16 维模拟 CAN 单块与连续执行。实物夹持跟踪效果仍待标定验收。
