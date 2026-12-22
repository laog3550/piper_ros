# π0.5 支撑臂保持与夹爪锁存实现

2026-12-13。按[盒子保持晃动诊断](PI05_BOX_HOLD_SHAKING_DIAGNOSIS_20261213.md)的 P0 方案，在左臂抓取流程 `released` 之后增加右臂支撑保持，并在保持期间冻结右夹爪的位置和力矩载荷。本次只做离线实现、单元/模拟控制器验证和已有轨迹回放，未连接 ROS/CAN，未发送真实机械臂指令。

## 行为

### 触发

仅在以下条件同时满足时锁存，且只在抓取流程进入 `released` 后检查：

| 条件 | 判据 |
| --- | --- |
| 支撑夹爪已稳定接触 | 夹爪反馈使能、无故障；开口在 `0.5 s` 内峰峰值不超过 `1.5 mm`；实测力矩中位数绝对值不低于 `0.08 N·m` |
| 另一臂有任务动作 | 另一臂当前模型块 1.6 秒末的净位移中位数不低于 `5°`，持续 `0.3 s` |
| 支撑臂目标没有大幅移动 | 支撑臂最后一条已下发关节目标在 `0.5 s` 内峰峰值不超过 `12°` |
| 持续确认 | 上述三条持续 `0.5 s` |

若另一臂已被显式保持（左臂回撤等待保持或阶段保持），`hold_when_other_held: true` 允许在支撑夹爪稳定接触且支撑臂目标稳定时锁存，不再要求另一臂预测有动作。

锁存目标是**最后一条已下发指令**：六关节位置、夹爪 CAN 开口计数和实测力矩目标。目标只锁存一次，不随观测、反馈或后续动作块刷新。锁存时清除该臂当前跨块过渡的偏置，保证保持期间只执行锁定目标。

### 保持

- 六关节位置、夹爪位置和力矩目标固定。
- 夹爪实测力矩 PI 暂停更新：`MeasuredEffortControl.command(freeze=True)` 只推进时间戳，不更新输出和积分误差。
- 锁定的 `0x159` 载荷在每个控制周期重复发送；位置和力矩字节不变。
- 支撑臂的接触位置补偿在该侧暂停。
- 轨迹、抓取进度和结果记录 `support_hold` 状态、就绪标志、锁定目标、锁定开口/力矩和释放事件。

### 释放

| 释放条件 | 确认 |
| --- | --- |
| 模型对支撑臂给出持续大位移意图 | 当前模型块末端的支撑臂关节目标相对锁定目标最大偏差超过 `8°`，持续 `0.5 s`，且已保持至少 `1 s` |
| 夹爪接触失稳 | 开口偏离锁定值超过 `2 × 1.5 mm`，或实测力矩低于 `0.04 N·m`，持续 `0.5 s` |
| 最长保持 | 连续保持达到 `60 s` |

释放后从最后保持位置和零速度，用现有 `VelocityContinuousTransition` 平滑接入当前模型动作；夹爪 PI 恢复正常更新，`last` 时间戳在冻结期间持续刷新，不会因周期中断而拒绝。

## 代码与配置

| 文件 | 修改 |
| --- | --- |
| `tools/vla_contract/pi05_support_hold.py` | 新增 `SupportArmHold` 状态机、配置校验、记录与元数据 |
| `tools/vla_contract/execute_pi05_timed.py` | 在 `grasp_flow.phase == 'released'` 后更新并应用支撑保持；`effective_motion` 纳入保持目标；锁存时清除该臂过渡偏置；释放时建立恢复过渡；保持期间向夹爪控制传 `freeze=True` |
| `tools/vla_contract/pi05_gripper_control.py` | `GripperControl.command` / `MeasuredEffortControl.command` 增加 `freeze`；冻结时保持位置/力矩载荷不变，PI 只推进时间戳 |
| `tools/vla_contract/pi05_grasp_flow.py` | 校验 `support_hold` 配置；禁止支撑侧与抓取侧相同；`metadata()` 输出 `support_hold`，供推理端/控制器就绪核对 |
| `config/pi05_grasp_flow_banana.gripper.v1.json` | 增加 `support_hold`，右臂支撑、启用、冻结夹爪；当前文件 SHA-256 为 `2b6ea3b3aae512b70351bb9c9e700b490143682ec7adb9df5f3dfae4bd5ccc58` |
| `tools/vla_contract/test_pi05_support_hold.py` | 新增 9 项状态机与配置校验测试 |
| `tools/vla_contract/test_pi05_timed.py` | 新增 2 项模拟控制器集成测试：锁存并冻结载荷、模型意图释放并恢复 PI |

支撑保持配置位于抓取流程文件内，因此推理入口和执行器读取同一份文件、使用同一 SHA-256；不需要新增命令行参数。原来的启动命令保持不变，只要使用 `config/pi05_grasp_flow_banana.gripper.v1.json` 即可。把 `support_hold.enabled` 改为 `false` 可完全关闭。

当前支撑侧为 `right`，与抓取侧 `left` 不同；若以后改为右臂抓取，需要把 `support_hold.side` 改为 `left` 并重新核验接触标定。

## 离线回放

使用 `timed_20261213_114758` 的 339 份动作块和 2176 个控制周期回放 `SupportArmHold`，只读取记录，不重算模型或机械臂：

| 释放阈值 | 锁存/释放事件 | 保持周期 |
| --- | --- | --- |
| `6° / 0.3 s` | 28.54 s 锁存，30.43 s 模型意图释放，31.95 s 再锁存 | 819/1591（51.5%） |
| `8° / 0.5 s` | 28.54 s 锁存，之后保持到运行结束 48.03 s | 888/1591（55.8%） |

因此实际配置采用 `8° / 0.5 s`，减少模型噪声造成的反复释放。回放只能验证触发时序和保持目标，不模拟“如果当时真的保持住”之后的机械臂反馈，不能替代真机抖动改善验收。

## 测试

相关 199 项测试通过：

```bash
cd /home/mips/piper_ros/tools/vla_contract
PYTHONPATH=.:../../src/piper python3 -m unittest \
  test_pi05_support_hold test_pi05_gripper_control test_pi05_grasp_flow \
  test_pi05_timed test_pi05_left_hold test_pi05_return_hold \
  test_pi05_motion_handoff test_pi05_chunk_guard test_pi05_timed_guard \
  test_pi05_gripper_contact test_pi05_pregrasp_motion
```

新增集成测试验证：

- `released` 后左臂持续有动作、右夹爪稳定接触时，右臂六关节和夹爪目标逐周期不变；
- 保持期间右夹爪 `0x159` 载荷完全相同，`support_hold_frozen=true`；
- 模型给出持续大位移意图后释放，夹爪 PI 恢复且运行不中断；
- 阶段保持、回撤等待、原抓取流程和夹爪力矩控制的既有行为不回归。

完整 `test_pi05_*.py` 在系统 Python 下运行时，`test_pi05_bounded_restore` 与 `test_pi05_first_action_repair` 因系统 Python 未安装 `jax` 而导入失败，与本次修改无关；其余测试通过，另有 2 项跳过。

## 真机 A/B 验收建议

1. 同一场景、同一权重，先跑当前基线，再跑启用 `support_hold` 的配置；只改这一层。
2. 观察 `controller/grasp_flow_state.json` 和 `controller/trajectory.jsonl`：
   - `grasp_flow.support_hold.active` 是否在右夹爪夹住盒子后变为 `true`；
   - `support_hold.target` 是否在保持期间不变；
   - `gripper_command[1].support_hold_frozen` 是否为 `true`；
   - 是否出现非预期的 `model_intent` / `contact_lost` 释放。
3. 量化对比：
   - 被保持右臂 10 秒内实际关节峰峰值，目标 ≤ `0.5°`；
   - 右工具 Z 峰峰值，目标 ≤ `2 mm`；
   - 右夹爪位置指令峰峰值，目标 ≤ `0.5 mm`；
   - 左臂翻盖是否不再因盒子高度漂移中断；
   - 活动左臂跟踪误差和任务耗时没有明显变差。
4. 若右夹爪实测力矩在夹住盒子时接近零，当前 `contact_effort_nm=0.08 N·m` 可能无法触发。此时应先核对右夹爪力反馈标定或夹持姿态，不能只靠调低阈值，否则可能在空夹爪上误锁存。

## 限制

- 只在抓取流程 `released` 后生效；如果晃动发生在香蕉释放前，本规则不会介入。
- 保持目标是最后一条已下发指令，不是实测反馈；这避免锁定瞬时的跟随误差，但也不补偿保持期间的机械漂移。
- 支撑臂的接触检测依赖右夹爪实测力矩。右臂没有像左臂那样的接触标定，若力反馈不可用，需要补充标定或改用可核验的接触代理。
- 保持期间冻结夹爪载荷；如果盒子在保持中滑动，接触失稳判据会释放，但释放后仍由原模型控制，不保证自动恢复抓取。
- 保持会阻止支撑臂低于 `8°` 的慢速移动；如果任务需要支撑臂慢速平移，应降低 `release_delta_deg` 或通过 `enabled: false` 关闭，否则可能等到偏差超过阈值或 `60 s` 上限才恢复。
- 抓取流程配置 SHA-256 已因新增字段变化；历史记录中的旧 SHA 保留为历史证据，新运行应使用当前文件 SHA。

## 证据

- 诊断与数据：`.offline/pi05_box_hold_shaking_20261213/`
- 支撑保持回放：`.offline/pi05_box_hold_shaking_20261213/replay_support_hold.py`、`support_hold_replay.json`
- 原始轨迹：`.offline/real9999/timed_20261213_114758/`、`.offline/real9999/timed_20261209_130703/`
- 本次测试与回放：`tools/vla_contract/test_pi05_support_hold.py`、`tools/vla_contract/test_pi05_timed.py`
- 相关诊断：[盒子保持晃动诊断](PI05_BOX_HOLD_SHAKING_DIAGNOSIS_20261213.md)、[空闲臂阶段保持](PI05_STAGE_HOLD_AND_HANDOFF_20261208.md)、[左臂回撤等待保持](PI05_LEFT_RETURN_WAIT_HOLD_20261208.md)
