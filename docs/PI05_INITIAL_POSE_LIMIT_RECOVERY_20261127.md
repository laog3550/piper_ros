# π0.5 回位起点小幅越界的恢复

> 说明：本文描述的 `initialize_pi05_pose.py` 已于 2026-11-27 重写为 `pi05_return.py`，参数与入口以 `docs/PI05_RETURN_REWRITE_20261127.md` 为准。

2026 年 11 月 27 日 11:16:03 与 11:16:42 的两次左臂回位都在发出第一帧前中止：`Refused: joint2 当前姿态超出指令限位`。实测 joint2 为 -2.073°，硬编码表与驱动 flash 读回的下限都是 -2.0°，只差 0.073°。

## 落位过程

- 11:15:33 那次回位已通过预检、读回六个关节限位，并发出 25 个控制周期做原位保持。运行到 t=2.311 s 时收到 `0x2A1 = 01 05 01 00 00 00 00 37`：`arm_status = 0x05` 关节通信异常，会话按状态检查中止。
- 中止后约 30 s 内左臂失去保持并落位到 j1 -1.882°、j2 -2.073°、j3 1.849°、j4 -1.102°、j5 22.305°、j6 5.126°，只有 joint2 越界。
- 11:16:03 与 11:16:42 两次各 300 帧反馈全部为 -2.073°，原始计数完全相同，说明已静止在机械下限上，不是继续下沉。六个驱动状态字均为 0x40，`0x2A1 = 01 00 01 00 00 00 00 00`，臂本身状态正常。
- 驱动限位没有变化：10:51:17 成功回位时 0x473 读回 joint2 仍是 max 180.0° / min -2.0°。因此既不是限位表过期，也不是验收容差问题。
- 这与 `piper_feedback.py` 中 2026-09-23 放宽 joint2 下限的记录属于同一类问题：重力落位停在机械下限，而 flash 限位按"比实测极值留 0.1° 余量"的规则设定，落点就可能落在可指令范围之外。

## 改动

- `piper_can_session.Session` 新增类属性 `limit_tolerance_deg`，默认 0。只有 `Initializer` 覆写为 0.5°；执行脚本沿用严格检查。
- `Initializer.target()` 先把目标钳到读回限位：越界不超过 0.5° 时下发钳位值并记录，超过 0.5° 仍以 `初始化目标超出读回限位` 拒绝。
- 0.1° 指令增量检查改为比较钳位后的目标，避免恢复时把 0.073° 的钳位误判为调度延迟。
- `result.json` 新增 `limit_recovery_deg`，逐关节记录第一次出现钳位时的 `commanded_deg`（原落位）、`clamped_deg`（实际下发）与 `overshoot_deg`。验收通过时 `结论` 追加钳位说明。
- 钳位只发生在预检、限位读回、夹爪反馈校验都通过之后；钳位后的目标仍经过限位、路径范围、指令增量和最终 1°验收。

## 边界

- 恢复幅度上限为 0.5°，实际运动不超过该值；回位插值速度不变（2°/s，位置速度模式为 10%）。
- 超过 0.5° 的越界仍直接拒绝，不自动尝试更大动作，也不写驱动 flash。落位继续加深时需要现场处理：支撑后抬臂，或按 2026-09-23 的方式调整该臂 flash 下限。
- 目标钳位只针对已读回限位的六个关节；限位读回不完整时入口已提前拒绝。`encode_joint_targets` 自身的越界拒绝不变。

## 离线验证

- 回位测试 23 项通过（原 18 项 + 新增 5 项）：默认会话仍拒绝 -2.073°；回位会话接受 -2.073° 与边界 -2.5°、拒绝 -2.501°；原落位钳到 -2000 counts 且只记录一次；超容差目标一帧不发；`result.json` 与 `结论` 含钳位信息。
- `test_pi05_timed`、`test_pi05_timed_guard`、`test_pi05_chunk_guard`、`test_pi05_left_hold` 同时通过。
- 未执行真机运动。

## 使用

先跑左臂单侧：

```bash
PYTHONPATH=/home/mips/piper_ros/src/piper:/home/mips/piper_ros/tools/vla_contract \
/usr/bin/python3 /home/mips/piper_ros/tools/vla_contract/initialize_pi05_pose.py \
  --side left --joint-control-mode position-velocity --send
```

通过后再跑双臂：

```bash
bash /home/mips/piper_ros/tools/vla_contract/pi05_real_control.sh initial --joint-control-mode position-velocity
```

检查 `result.json` 的 `limit_recovery_deg`、`final_deg`、`passed` 与 `结论`。右臂使用同一容差，没有落位时不会产生钳位条目。
