# π0.5 回位控制模式与 joint5 静差排查

> 说明：本文描述的 `initialize_pi05_pose.py` 已于 2026-11-27 重写为 `pi05_return.py`，参数与入口以 `docs/PI05_RETURN_REWRITE_20261127.md` 为准。

## 已确认的事实

保持关节初始化验收及推理启动检查的 1°要求。

两次左臂回位 `initialize_left_110745`、`initialize_left_110809` 的最终 joint5 分别为 22.753°、22.748°，目标均为 21.504°，误差分别为 1.249°、1.244°。后一条记录在最后约 5 秒保持期间，joint5 始终为 22.748°。单纯重复发送相同目标尚未使其继续收敛。

原始 CAN 记录确认发送到 `0x157` 的 joint5 目标为 21504 counts，`0x2A7` 的最后反馈为 22748 counts，二者单位均为 0.001°。没有发现报告换算错误。六个驱动状态字均为 `0x40`，处于使能状态，CAN 错误帧数为零。

每个控制周期发送的 `0x151` 载荷为 `01 01 64 AD 00 00 00 00`。手动先发位置速度模式也会被原回位循环再次覆盖为 `0xAD`。这一覆盖行为已由代码及保存的发送帧确认；控制模式是否导致静差，仍需实机对比，不能由现有日志直接确定。

## 显式模式对比入口

`initialize_pi05_pose.py` 与 `pi05_real_control.sh initial` 新增 `--joint-control-mode`：

| 选项 | 每周期 `0x151` 载荷 | 说明 |
| --- | --- | --- |
| `high-follow` | `01 01 64 AD 00 00 00 00` | 既有默认模式 |
| `position-velocity` | `01 01 0A 00 00 00 00 00` | 位置速度模式，10% 速度比例 |

官方 SDK 将 `0xAD` 说明为高跟随模式，并注明高跟随模式下速度比例无效；`0x00` 为位置速度模式。参见[官方双臂控制说明](https://github.com/agilexrobotics/piper_sdk/blob/master/assets/double_piper.MD)及[官方接口定义](https://github.com/agilexrobotics/piper_sdk/blob/master/piper_sdk/interface/piper_interface.py)。

两种模式均沿用相同目标、2°/s 的关节插值峰值限制、每周期 0.1°目标增量检查、初始化路径范围、驱动限位与 1°最终验收。夹爪仍为 2 mm/s，验收容差仍为 0.3 mm。推理执行器的默认模式仍为既有的高跟随模式。

模式与实际下发的载荷会保存在本次回位 `result.json` 的 `joint_control_mode`、`motion_ctrl_2_payload` 字段中。新入口不会自动重置、使能或解除急停。

## 模式切换的准备条件

本机官方 SDK 示例 `/home/mips/.local/lib/python3.10/site-packages/piper_sdk/demo/V2/piper_ctrl_reset.py` 注明，从 MIT/高跟随或示教模式切到位置速度模式前需要重置。`ResetPiper()` 对应 `0x150#0200000000000000`；官方接口明确说明该操作会立即失能并可能使机械臂下坠，参见上方官方接口定义中的 `ResetPiper`。

因此，不能将下面的模式对比命令直接当作已经完成模式切换的证明。实机对比前，应停止控制程序、保持主臂断电，并对被操作的从臂进行可靠支撑，再由操作者手动完成该侧的重置、重新使能与 CAN 模式回读。`0x471` 为总线广播，同一总线上的所有上电机械臂均会受到影响。

先单独验证左臂，避免一次重置两只需要支撑的从臂。以下步骤均由操作者执行，本次排查没有发送这些指令。

1. 可靠支撑左从臂后，重置左侧。此步会失能。

   ```bash
   cansend can_left 150#0200000000000000
   ```

2. 等待复位完成，再重新使能左侧并读回验证；输出须为 `ENABLED`。

   ```bash
   PYTHONPATH=/home/mips/piper_ros/src/piper /usr/bin/python3 -m piper.piper_arm_enable --enable --send --port can_left
   ```

3. 选择位置速度模式并读回。`0x2A1` 首两字节须为 `01 00`，末两字节为 `00 00`。此状态帧只能确认 CAN 控制和正常状态，不能单独确认 `0xAD/0x00` 子模式；子模式由重置准备及本轮发送载荷共同留痕。

   ```bash
   cansend can_left 151#01010A0000000000
   timeout 2s candump -n 1 can_left,2A1:7FF
   ```

4. 完成上述准备后，以位置速度模式进行左臂回位对比，仍按 1°验收。

   ```bash
   PYTHONPATH=/home/mips/piper_ros/src/piper:/home/mips/piper_ros/tools/vla_contract \
   /usr/bin/python3 /home/mips/piper_ros/tools/vla_contract/initialize_pi05_pose.py \
     --side left --joint-control-mode position-velocity --send
   ```

两侧都分别完成相同模式准备后，双臂入口为：

```bash
bash /home/mips/piper_ros/tools/vla_contract/pi05_real_control.sh initial --joint-control-mode position-velocity
```

## 离线验证

46 项测试通过，覆盖每个控制周期保持选定模式、joint5 目标编码仍为 21504 counts、未知模式在打开 CAN 前拒绝、模式参数传递到两臂、既有推理载荷、原回位验收及限时控制回归。历史反馈重新验收时，1.244°偏差仍被拒绝，没有将其当作新的通过结果。

本轮完成的是日志排查、对比入口开发及离线验证，尚未取得位置速度模式下的实机结果。静差根因以及该模式能否满足 1°要求仍需上述对比结果确认。
