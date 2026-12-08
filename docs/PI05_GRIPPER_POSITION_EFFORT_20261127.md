# π0.5 推理夹爪的位置与力矩混合控制

## 核查结论

Piper V2 夹爪支持在同一条 `0x159` 指令中携带位置和力矩。官方 SDK 的接口为 `GripperCtrl(gripper_angle, gripper_effort, gripper_code, set_zero)`；力矩字段范围为 `0～5000`，单位为 `0.001 N·m`，即 `0～5 N·m`。本机安装的 SDK 与[官方字段定义](https://github.com/agilexrobotics/piper_sdk/blob/master/piper_sdk/piper_msgs/msg_v2/transmit/arm_gripper_ctrl.py)一致。

| 接口 | 位置 | 力矩 |
| --- | --- | --- |
| SDK `GripperCtrl` / CAN `0x159` | Byte 0～3，int32，`0.001 mm` | Byte 4～5，uint16，`0.001 N·m` |
| ROS `JointState` 订阅回调 | `position[6]`，m | `effort[6]`，N·m；现有节点钳位至 `0.5～3`，缺省为 `1.0` |
| ROS `PosCmd` 订阅回调 | `gripper`，m | 消息没有力矩字段；现有节点固定发送 `1.0 N·m` |
| 修改前的 π0.5 单块/连续执行器 | 模型夹爪目标经零点换算与限幅 | **没有遗漏字段**，但固定发送 `500`，即 `0.5 N·m` |

对应代码为 `src/piper/piper/piper_ctrl_single_node.py`、`piper_ctrl_single_node_new.py`、`src/piper_msgs/msg/PosCmd.msg` 以及 `tools/vla_contract/execute_pi05_chunk.py`、`execute_pi05_timed.py`。

现有固定运行配置的模型动作是 `(16,14)`，每侧为六个关节位置和一个夹爪位置，没有力矩输出。提高或调整夹持力矩应在执行参数中明确指定，不能从模型位置值推断出物理夹持力。

## 执行行为

新增共用模块 `tools/vla_contract/pi05_gripper_control.py`，为单块和连续推理执行器生成位置与力矩混合指令：

1. 模型位置继续经过已有的插值、速度、位移和范围约束。
2. 模型 raw 位置使用左 `−1.8 mm`、右 `−1.1 mm` 的闭合参考，通过 `gripper_command_counts()` 换算，CAN 开口范围为 `0～100 mm`。2026-11-30 修正运行时坐标：在线 CAN 反馈先加上同一闭合参考，转换到模型 raw 位置，供推理、插值、跨块过渡和右臂保持使用；下发再减去该参考。训练数据和模型归一化资产保持原样。
3. 力矩由 `--gripper-effort-nm` 指定：一个值用于双侧，两个值依次用于 `left`、`right`。范围为 `0～5 N·m`，按 `0.001 N·m` 四舍五入。非有限值、越界值及错误数量会在加载模型或连接 CAN 前拒绝。
4. 位置和所选力矩每周期同帧发送；Byte 6 固定为 `0x01`，Byte 7 固定为 `0x00`。单块执行结束后的保持也使用相同力矩，连续执行跨动作块保持同一配置。
5. 14 维固定参数模式默认双侧 `0.5 N·m`；2026-11-30 按用户要求，16 维实测力矩反馈模式默认双侧上限和初值调整为 `1.0 N·m`。显式传入的 `--gripper-effort-nm` 优先。`left_hold_right` 中右臂位置继续保持固定，右夹爪力矩使用本次指定的右侧值。
6. 推理进程把力矩参数传给独立执行器，并核对 `ready.json` 中返回的配置后才提交模型动作。

这里的混合控制是设备原生的“位置目标＋力矩参数”：执行层把力矩参数用作位置跟随时的力矩限额，由设备固件执行。接口没有额外的夹爪混合模式选择位。14 维模式的反馈力矩用于记录。新增的 16 维实测力矩模型可显式启用下述反馈跟踪；实际限力与跟踪效果须通过对应固件和负载的实机测试确认。`N·m` 不等于指尖夹持力 `N`，缺少机构标定时不提供两者的换算或恒定指尖力承诺。

## 参数用法

以下是实际运动入口，执行时沿用已有的机械臂状态、录制器空闲、互斥锁、限位和时效检查。以下三个示例使用 14 维固定参数模式。

```bash
# 单动作块：双侧均设为 0.5 N·m
bash tools/vla_contract/pi05_real_control.sh infer 180 --gripper-effort-nm 0.5

# 单动作块：左侧 0.5 N·m、右侧 0.8 N·m
bash tools/vla_contract/pi05_real_control.sh infer 180 --gripper-effort-nm 0.5 0.8

# 连续执行 10 秒：左侧 0.5 N·m、右侧 0.8 N·m
bash tools/vla_contract/pi05_real_timed.sh 180 10 --gripper-effort-nm 0.5 0.8
```

直接调用 `run_pi05_real_once.py`、`run_pi05_real_timed.py`、`execute_pi05_chunk.py`、`execute_pi05_timed.py` 时使用相同参数。

## 记录与验证

`controller/ready.json` 和 `controller/result.json` 增加 `gripper_control`，记录模式、左右顺序和实际下发分辨率下的力矩值。`controller/trajectory.json` 每周期增加：

- `gripper_command`：左右夹爪的 CAN 目标开口 `position_m` 与下发力矩 `effort_nm`。
- `gripper_feedback`：本周期下发前采样的开口、反馈力矩及状态码。反馈力矩从 `0x2A8` 的 int16 解码，保留正负号；不代表本周期新指令执行后的测量结果。

成功结束时 `final_gripper_feedback` 保存最终反馈。反馈通过共用的 `GripperSession` 读取，要求完整的 8 字节帧，并继续执行 80 ms 时效检查。原始 `frames.jsonl` 保留逐帧证据。

离线测试覆盖 SDK 独立解码、位置单位和闭合参考、默认载荷一致性、左右不同力矩、零力矩与协议上限、参数量化与拒绝、模型加载前的参数验证、负反馈力矩、截断反馈与时效、右臂保持、块后保持、跨块连续执行、动作门禁、异步推理及回位回归：

```bash
PYTHONPATH=src/piper:tools/vla_contract python3 -m pytest -q \
  tools/vla_contract/test_pi05_gripper_control.py \
  tools/vla_contract/test_pi05_left_hold.py \
  tools/vla_contract/test_pi05_timed.py \
  tools/vla_contract/test_pi05_chunk_guard.py \
  tools/vla_contract/test_pi05_timed_guard.py \
  tools/vla_contract/test_pi05_async_inference.py \
  tools/vla_contract/test_pi05_return.py
```

两个 shell 入口的语法及 `--help` 参数透传已验证。全部验证均使用模拟 CAN 或只读帮助入口，没有加载模型执行推理，也没有发送真机运动指令；实际物体的夹持效果尚未验收。

## 16 维实测力矩目标反馈跟踪

新数据默认用从臂下一状态的 `0x2A8` 有符号力矩监督第 14、15 维，详见 [采集转换与训练说明](PI05_GRIPPER_EFFORT_DATA_TRAINING_20261127.md)。这两维表示期望实测值，不能作为 `0x159` 的 uint16 原样发送，也不能无条件取绝对值。

运行配置必须声明 `control_mode=position_effort`、`effort_action_source=follower_next_state`，并绑定经过核验的新权重及 16 维归一化资产。实时采集用 `--control-mode position_effort` 读取同帧的反馈力矩。加载器、单次和连续推理、动作包门禁、插值及限速器均保留 16 维；与控制模式不一致会在运动前拒绝。

显式 `--gripper-feedback-control` 启用 `MeasuredEffortControl`。还须提供 `--gripper-closing-sign LEFT RIGHT`，各值为 −1 或 1，表示本机各夹爪闭合受力时的反馈符号。必须经实机确认，不使用默认猜测。未确认符号时，保持既有 14 维固定力矩入口。

反馈跟踪按该方向映射计算目标与实测误差，通过有界增量 PI 调整非负指令参数：默认 `kp=0.3`、`ki=0.5`，可用 `--gripper-feedback-kp`、`--gripper-feedback-ki` 调整。`--gripper-effort-nm` 在此模式表示左右指令硬上限，2026-11-30 调整为默认各 1.0 N·m；`--gripper-effort-slew-nm-s` 限制参数变化速率，默认 1 N·m/s。控制器初值为本次指定的上限，之后根据反馈调整；饱和输出不会累积隐藏积分。旧命令中显式指定的 `0.5 0.5` 仍会覆盖默认值，使用新参数时应改为 `1.0 1.0`。

模型力矩目标也独立限速至 1 N·m/s。方向差异比较最终经过限幅、量化的 CAN 开口与 CAN 原始反馈，使用 0.3 mm 容差；不再直接拿模型 raw 位置与 CAN 反馈相减。2026-11-30 的空载标定测到 0.6～0.9 mm 往返滞后；`timed_20261130_104219` 中右侧力矩误差仍在 0.30 N·m 内，却被位置差与力矩符号的启发式判据停止。因此，方向差异改为只记录诊断，连续超过 0.30 秒标记为持续差异，不再独立触发停机；差异消失立即清除该侧计时。实测力矩符号不能直接当作运动方向或接触异常的判据。

力矩闭环继续执行。2026-11-30 按用户要求移除力矩跟踪误差的幅度与持续时间停机门槛：误差仍用于有界 PI 调节，并在每周期记录目标、反馈、有符号误差与绝对误差；不再因误差本身停止发送目标。原有 0.30 N·m／1 秒门禁已不生效。反馈故障、失能、过期、非有限数值、有符号反馈协议越界和控制周期中断仍拒绝。开口范围、驱动限位、指令力矩上限和限速逻辑保持原样。各臂的所有强制检查先通过，再发送本周期运动指令。强制检查停止本进程继续下发，设备是否保持最后目标由固件决定，并不等价于硬件急停。

运行时坐标版本为 `piper_model_raw_can_opening/1`，写入夹爪控制配置和观测记录。在线观测文件中 `state` 为派生的模型坐标，`can_feedback_state` 保留原始 CAN 坐标；控制器轨迹的 `actual` 使用模型坐标，`gripper_feedback.position_m` 保留 CAN 原始位置。两种坐标下的关节和有符号力矩数值都不改变。例如左侧 CAN 反馈 `0.4 mm` 对应模型位置 `−1.4 mm`，保持目标编码后仍为 `0.4 mm`。

控制配置记录 `tracking_error_handling=control_and_log_only`，不再包含 `tracking_tolerance_nm` 和 `tracking_timeout_s`。周期记录中的 `tracking_error_nm` 与 `tracking_error_abs_nm` 分别为有符号误差和绝对误差。方向配置仍为 `direction_handling=diagnostic_only`、`direction_tolerance_mm`、`direction_persistence_s`；每个成功周期记录 `direction_conflict`、`direction_conflict_seconds`、`direction_persistent`。这些字段是控制与诊断数据，不是可达性验收。历史记录中的 `direction_timeout_s`、`tracking_tolerance_nm`、`tracking_timeout_s` 属于此前的停机逻辑，不能当作当前配置。移除误差停机门槛不会提高物理跟踪能力，也不保证模型力矩目标都能达到。

单块和连续入口透传相同参数。在 `left_hold_right` 模式，右夹爪位置与实测力矩目标均锁定为执行器接收动作时的反馈值；反馈调节生成的右侧指令参数可随误差改变。

轨迹的 `gripper_command` 额外记录 `target_measured_effort_nm`、`actual_measured_effort_nm`、`closing_sign`、`tracking_error_nm`；`effort_nm` 始终表示实际发出的非负 CAN 参数。现有 14 维运行配置没有被替换，本次没有发送真机运动指令或验收实物跟踪效果。N·m 与指尖力 N 的换算仍需要独立机构标定。

## 1.0 N·m 参数下的位置与力矩协同检查

`execute_pi05_timed.py` 现在在结束时把 `gripper_coordination` 写入 `controller/result.json`，主程序最终结果的 `controller.gripper_coordination` 也保留同一汇总。成功、异常停止均尽量保留统计，空轨迹不宣称测量有效。统计在停止下发并释放 CAN 接口后计算，不改变运行门禁。

每侧分别记录位置绝对误差的均值和 95% 分位数、实测力矩目标与反馈中位数、力矩绝对误差的均值/中位数/95% 分位数、实际驱动力矩参数范围及上限饱和比例。另外按开口误差不超过 1 mm 的周期分组，单独报告这些周期的力矩误差；1 mm 只用于统计分组，不是新停机条件，也不代表抓取验收要求。

反馈是在本周期下发之前读取的，与目标之间含运动和通信延迟。这些统计不能单独区分空载、摩擦和香蕉接触，也不能把位置接近目标、闭环未报错或指令达到 1.0 N·m 当作已经抓取成功。

```bash
bash /home/mips/piper_ros/tools/vla_contract/pi05_real_timed.sh 420 300 \
  --profile /home/mips/piper_ros/config/pi05_checkpoint19999_runtime.json \
  --gripper-feedback-control --gripper-closing-sign -1 -1 \
  --gripper-effort-nm 1.0 1.0
```

该调整只提高反馈闭环的参数上限和初始值；没有增加基于力矩误差的位置补偿。历史反馈固定的离线回放只能核对新参数的编码、上限与位置目标一致性，实际跟踪改善必须用新的 1.0 N·m 真机记录确认。
