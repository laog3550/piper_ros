# π0.5 双臂回位的夹爪验收修正

> 说明：本文描述的 `initialize_pi05_pose.py` 已于 2026-11-27 重写为 `pi05_return.py`，参数与入口以 `docs/PI05_RETURN_REWRITE_20261127.md` 为准。

本次修正 `initialize_pi05_pose.py` 的夹爪插值和验收零点换算，并完善 `real_control.py` 的双臂回位进度与失败提示。回位流程仍按左臂、右臂顺序执行，任一侧真实验收失败时中止。

## 问题与换算

2026 年 11 月 27 日 10:40:22 的左臂回位记录中，关节最大误差为 0.818°，已满足 1°容差。夹爪数据目标为 −1.74 mm，经左夹爪闭合参考 −1.8 mm 换算后，实际 CAN 指令目标为 0.06 mm，最终 CAN 反馈为 0.10 mm。原验收直接把反馈与数据目标相减，得到 1.84 mm，因而将左臂判为失败，右臂回位没有开始。

修正后的计算为：

```text
CAN 目标开口 = gripper_command_counts(数据原始目标, 臂序号) × 1e-6 m
夹爪验收误差 = abs(CAN 反馈开口 − CAN 目标开口)
```

左、右闭合参考分别沿用 −1.8 mm、−1.1 mm。目标换算复用现有 `gripper_command_counts()`；CAN 开口范围仍为 0～100 mm。夹爪插值也在该开口空间进行：起点为当前 CAN 反馈限制到可指令范围后的值，终点为换算后的目标，不再在反馈起点额外叠加闭合偏移。

关节验收容差仍为 1°，夹爪验收容差仍为 0.3 mm，夹爪回位速度仍为 2 mm/s。关节回位速度、位移检查、驱动读回限位、状态和时效检查沿用原逻辑。最终验收前再次检查反馈有效性。

## 结果与进度信息

回位结果新增 `gripper_command_goal_m`、`gripper_command_goal_counts`、`gripper_feedback_m`、`gripper_error_space=can_opening`、`joint_passed`、`gripper_passed` 和 `failure_reasons` 等字段。数据原始目标仍由 `gripper_raw_goal_m` 保存。兼容保留的 `initial_gripper_raw_m` 与 `final_gripper_raw_m` 字段仍保存 CAN 反馈；新增的 `initial_gripper_feedback_m` 与 `final_gripper_feedback_m` 明确其含义。

失败结论分别列出超差关节及角度、夹爪目标和反馈开口及毫米误差。双臂入口会打印每侧开始与验收通过信息；左臂失败时明确提示“右臂回位尚未开始”，不再把夹爪失败统一描述为“未通过 1°容差”。

## 验证与使用

20 项离线测试通过，覆盖上次左臂误判、右侧闭合参考、开口插值速度和边界、真实关节与夹爪超差、非有限反馈、验收临界值、单侧初始化入口，以及左臂通过后继续右臂和真实失败时中止的流程。测试替换 CAN 传输、写入锁、录制器通信及子进程启动，没有执行真机运动。

用保存的 `initialize_left_104022/result.json` 复算得到左夹爪误差 0.04 mm、关节最大误差 0.818°，两项均通过。该复核只检查历史反馈的验收结果，新的双臂实际回位仍需运行以下命令确认：

```bash
bash /home/mips/piper_ros/tools/vla_contract/pi05_real_control.sh initial
```

双臂均打印回位验收通过后，再启动限时推理：

```bash
bash /home/mips/piper_ros/tools/vla_contract/pi05_real_timed.sh 180 10
```
