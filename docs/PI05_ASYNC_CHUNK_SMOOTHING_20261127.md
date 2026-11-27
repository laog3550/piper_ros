# π0.5 限时真机推理的异步动作块与减半关节速度

本次针对第 10000 步权重（配置中的 `checkpoint_index=9999`）真机推理出现的机械臂上下起伏，调整两处运行时行为：关节速度上限减半，以及推理与动作交接解耦并在跨动作块处平滑接入。模型权重、归一化资产、静态关节限幅和驱动读回限位均未改动。

## 问题定位

当前默认门禁 `pi05_timed_guard.v3.json` 的关节速度上限为数据集极值 `260.164045°/s`。这一上限远高于模型动作块内常见的每秒几十度变化，因此连续控制器实际上几乎不做减速。与此同时，旧推理循环在提交一个动作块后等待执行器确认，再取下一帧推理；动作块约每 200～230 ms 才更新一次。执行器收到新块后立即按新块的参考时刻取动作点，新旧块在同一时刻的目标差异直接成为下发目标的跳变，只由速度限幅吸收。关节速度上限较高时，这种跳变会表现为明显的上下起伏。

## 修改内容

### 1. 关节速度上限减半

新增 `config/pi05_timed_guard.v4.json`，并将 `pi05_timed_guard.py` 的默认门禁切换为 v4：

| 参数 | v3 | v4 |
| --- | ---: | ---: |
| `joint_velocity_deg_s` | 260.164045 | 130.082022 |
| `joint_velocity_scale` | 无 | 0.5 |
| `chunk_transition_seconds` | 无 | 0.3 |
| `command_limit_margin_deg` | 无 | 0.2 |
| `feedback_limit_tolerance_deg` | 无 | 0.2 |
| 夹爪速度、关节/夹爪位移上限 | 数据集极值 | 与 v3 相同 |
| 关节/夹爪越界投影容差 | 数据集派生 | 与 v3 相同 |
| `tracking_deviation_deg` | 20.813124 | 与 v3 相同 |

v4 仍通过 `motion_statistics` 的 SHA-256 绑定 `config/pi05_dataset_motion_bounds.v1.json`。加载时按 `joint_velocity_scale` 重算关节速度并与配置值逐项核对；同时校验 `chunk_transition_seconds` 位于 0～0.5 秒，`command_limit_margin_deg` 与 `feedback_limit_tolerance_deg` 位于 0～0.5°。只改配置里的数值而不改缩放比例会被拒绝。

`command_limit_margin_deg` 让 `Limiter` 的下发目标停在静态限位内侧 0.2°；`feedback_limit_tolerance_deg` 允许实测姿态因关节跟随过冲最多超出指令限位 0.2°。2026-11-27 13:38 的运行在 `joint5` 实测到 `70.104°`、指令上限 `70.000°`，仅超出 `0.104°` 就被零容差检查停止；现在下发目标最多到 `69.8°`，实测允许到 `70.2°`。下发目标仍不会超过驱动读回限位。

`state_deviation_limit_deg()` 仍取 `min(state_deviation_deg, joint_velocity_deg_s × 观测年龄)`。由于关节速度上限减半，400 ms 观测年龄下的状态差上限由 `104.065618°` 降为 `52.032809°`；这是运行时派生上限，不是配置字段变化。

### 2. 异步推理

新增 `pi05_async_inference.py`，`run_pi05_real_timed.py` 改为两个线程协作：

- **推理线程**持续读取最新新鲜观测并推理。每完成一块就写入“最新待交接槽”；新结果会覆盖尚未交接的旧结果，因此不会排队执行过期动作。
- **交接线程**按执行器确认顺序提交动作块：只有收到上一块的 `accepted.json` 后才写下一块的 `request.json`，保证序号连续；提交前检查观测年龄不超过 350 ms、推理完成年龄不超过 100 ms，超过则丢弃并等待更新结果。
- 推理不再等待执行器确认，执行器执行当前块时下一块已经在生成；动作块的文件、请求证据和推理耗时仍逐块保存。
- 第一块观测仍执行原有“偏离平均初始姿态不超过 1°”检查；观测流退出、摘要不匹配、推理输出非有限值等错误仍会中止并停止控制器。

### 3. 跨动作块平滑接入

`execute_pi05_timed.py` 在收到新动作块时不再直接跳到新块当前时刻的目标，而是：

1. 计算新块在当前时刻的插值目标 `D_new`；
2. 记录切换瞬间“上一次下发位置 `P` 到 `D_new` 的偏置” `offset = P − D_new`；
3. 在 `chunk_transition_seconds`（v4 为 0.3 秒）内按 `(1 − u)²` 把偏置衰减到零，`u` 为过渡进度。

因此切换瞬间的期望目标等于上一次下发位置，之后连续收敛到新块轨迹。全局 `Limiter` 的速度、位移和关节限位仍然生效，且不会因跨块而重置。实际下发目标仍由同一个 `Limiter` 从上一周期位置继续限速，过渡期间也不会突破 v4 的 130.082022°/s。

### 4. 长时长运行稳定性

- 相机发布者身份检查改为启动时重试，最多 1 秒。ROS 刚启动时发现信息可能短暂不完整，之前会把瞬时的不完整发现误判为“发布者身份不符”。运行中每 5 秒复核一次，失败时报告实际节点身份；只有持续不符才终止。
- 相机报告、动作请求和控制器之间增加单调时钟字段。观测年龄、推理输出年龄、动作块参考时刻和控制器调度改为使用 `CLOCK_MONOTONIC`；NTP 校时不再造成 30 秒或 132 秒运行被误停。旧请求缺少单调字段时仍回退到墙钟计算。
- 控制器先写 `controller/result.json`，再写大体积 `controller/trajectory.json`；同时把停止原因打印到 `controller.log`。此前 132 秒运行的真实错误在轨迹写入期间被 SIGINT 打断而丢失，模型只能报“动作交接确认超时”。
- 模型侧检测到 `controller/result.json` 已生成就停止提交，并把控制器错误合并进最终 `result.json`，不再把控制器提前停止误报成单纯的交接超时。
- 控制周期停顿阈值由 80 ms 放宽到 250 ms，并在结果中记录 `max_control_dt_ms`。长时间运行中一次磁盘或调度抖动不再直接终止测试；超过 250 ms 的停顿仍会停止。

## 新增证据字段

`controller/result.json` 与 `controller/trajectory.json` 新增：

- `chunk_transition_seconds`：本次使用的过渡时长；
- `max_chunk_seam_offset_deg`：所有动作块切换中最大的关节偏置（度）；
- `blended_chunk_count`：带非零偏置的切换次数；
- `blended_cycles`：处于过渡衰减中的控制周期数；
- `accepted_chunks[*].seam_offset_deg`：每个动作块的切换偏置；
- `trajectory[*].chunk_desired`：未加过渡偏置的模型插值目标；
- `trajectory[*].transition_weight`：当前周期的过渡权重。

`result.json` 新增 `async_inference`、`handed_off_chunks`、`dropped_stale_chunks` 和 `chunk_transition_seconds`。其中 `dropped_stale_chunks` 表示因超过交接时效被丢弃的推理结果数量。

## 离线验证

本次没有执行新的真机运动。以下离线测试全部通过：

```bash
cd /home/mips/piper_ros/tools/vla_contract
python3 -m unittest \
  test_pi05_chunk_guard.py test_pi05_timed_guard.py test_pi05_timed.py \
  test_pi05_async_inference.py test_pi05_initial_pose.py \
  test_pi05_left_hold.py test_pi05_prediction_diagnostics.py
```

当前工作区的 π0.5 测试全部通过，覆盖：v4 只把关节速度上限减半、其余阈值与 v3 一致、缩放/过渡参数篡改被拒绝、过渡目标在切换瞬间等于锚点并收敛到新块、交替反向动作块在速度和位移上限内连续执行、异步交接序号连续且优先最新结果、过期结果不提交、推理异常向交接线程传播、观测中断与过期首帧拒绝、超过 10 秒的运动时长按请求执行。

## 使用

命令不变，自动加载 v4 门禁；第二个参数为运动秒数，可为任意不小于 0.1 秒的数值（支持小数）：

```bash
# 10 秒
bash /home/mips/piper_ros/tools/vla_contract/pi05_real_timed.sh 180 10

# 30 秒
bash /home/mips/piper_ros/tools/vla_contract/pi05_real_timed.sh 240 30
```

第一个参数是总超时秒数，必须至少比运动时长多 90 秒，用于覆盖权重加载、预热和控制预备。观测流时长会自动设为 `ceil(运动时长) + 20` 秒，不再固定 30 秒。启动前会按三路 RGB 约 3 MB/帧预估磁盘占用：若可用空间不足“观测流预估 + 1 GB”，程序会在加载权重前直接拒绝运行。长时间运行仍会持续写入相机帧，建议在运行前清理 `.offline/real9999` 下的历史目录。

运动时长不设上限（下限 0.1 秒），但以下门禁仍按整次运行生效，不会随时长自动放宽：单次测试的关节/夹爪位移上限、关节速度上限、观测与推理交接时效、动作块 1.6 秒有效期。若长时任务累计位移接近 226.268°，控制器会按原逻辑停止。

运行后重点检查：

- `controller/result.json` 的 `guard.joint_velocity_deg_s` 应为 `130.082022`；
- `max_chunk_seam_offset_deg` 反映模型相邻块的实际差异；
- `dropped_stale_chunks` 若持续增长，说明推理或交接慢于时效窗口；
- `velocity_limited_cycles` 与 `blended_cycles` 可区分“速度限幅”与“跨块过渡”各自起作用的程度。

如需进一步降低速度，复制 v4 为新的配置文件，同时修改 `joint_velocity_scale` 与 `joint_velocity_deg_s`（后者必须等于数据集最大关节速度乘缩放比例），并通过 `--guard-profile` 指定；不要直接修改 v4 的单个字段，否则摘要绑定校验会拒绝加载。

本次调整只验证了离线数值与调度行为，不能替代真机任务成功率验收。实际起伏是否改善仍需在真机上观察，并根据上述证据字段决定是否继续降低速度或延长过渡时间。
