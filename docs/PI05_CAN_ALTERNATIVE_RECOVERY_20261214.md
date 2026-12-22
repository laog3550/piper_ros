# 2026-12-14 双臂 CAN 的其他恢复路径

用户已撤销 12 月 13 日的设备恢复操作限制，`AGENTS.md` 与两份旧故障记录已同步。
本轮找到并在双侧验证了新的软件恢复路径：单个适配器的 USB 运行时挂起/恢复。
09:37 的右侧验证实际经历 `suspended → active`，随后 5 秒收到 15,286 帧，
20 类核心反馈 ID 全部出现，TX 为 0。此前“没有已验证的软件恢复入口”的结论
已被该结果更新；对应固件内部变量仍未直接读取，不能将成功恢复当作已证明唯一根因。

09:44 左侧采用同一方法也恢复：5 秒 15,282 帧，20 类核心反馈完整。
双臂只读采集随后启动，10 秒内左右各 500 条反馈全部有效，最大源帧龄分别约
10.37 ms / 10.90 ms。三路 RGB、CameraInfo、原内参及六路发布者 GID 通过生产采集器复核。
8 秒取得 40 组位置与图像同步观测，最大源帧龄 124.23 ms、最大跨源偏差 39.75 ms，
分别满足 150 ms / 40 ms 门槛；未发送控制指令。

09:45 通信恢复时，完整 `position_effort` 预检被设备运行状态阻断：双臂 `ctrl=0`、六电机状态均为
`0x00`，夹爪 `0x2A8` 状态也为 `0x00`，即待机、未使能；机械臂状态和故障字均为 0。
这是通信恢复后读到的实际运行状态，不能把位置同步通过等同于当前模型已可执行。
该通信恢复阶段未执行使能或回位，需按真机准备流程完成相关操作后重新验收。

09:52 用户明确要求完成真机初始化后，已执行既有 `recover --side both` 流程：
使能、切 CAN 高跟随模式、夹爪准备及低速回位。左、右关节最大误差分别为
0.394° / 0.264°，均通过 1° 门槛；左夹爪偏差 0.340 mm 按既有规则记为警告。
随后双臂 `ctrl=1`、六电机及夹爪均 `0x40`，无故障位，完整 16 维
`position_effort` 输入预检通过。未启动模型推理，未修改模型的独立验证标记。
证据见 `.offline/real_initialization_20261214_0951/result.json`。

## 新发现与证据边界

两路 USB 配置描述符均为 `fw_7d59b2f_%as`。之前仅检查 `bcdDevice=0000`
和 `ethtool`，漏查了 `/sys/bus/usb/devices/<端口>/configuration`。
这是设备自报的构建线索，不能据此证明厂商二进制与上游完全一致。

| 角色 | USB 接口 | 序列号 | 维护接口 |
| --- | --- | --- | --- |
| 左路 | `1-13:1.0` | `004B00395443570F20393433` | `1-13:1.1`，DFU runtime |
| 右路 | `1-4:1.0` | `004C003B5443570F20393433` | `1-4:1.1`，DFU runtime |

截至本轮检查，两路仍为 `UP / ERROR-ACTIVE / 1 Mbps`，RX/TX 均为 0。
操作员已确认双侧主从臂均已上电、未急停，两个适配器接收灯闪烁。
灯状态不单独证明报文完整或主机已收到数据。

## 首选试验：单路 USB 运行时挂起/恢复

[7d59b2f 对应固件源码](https://github.com/candle-usb/candleLight_fw/blob/7d59b2f/src/usbd_gs_can.c)
中，`USBD_GS_CAN_ResumeCallback` 会执行 `hcan->TxState = 0` 并清除挂起标记。
因此，若现场停收确实与 USB 发送忙状态有关，真实 suspend/resume 有可能恢复；
这是一项根据源码提出的假设，尚未读到现场 MCU 的 `TxState`。

[Linux USB 电源管理文档](https://www.kernel.org/doc/html/latest/driver-api/usb/power-management.html)
说明，未支持 autosuspend 的接口驱动可能需要先解绑，设备才可进入运行时挂起。
本机 `gs_usb` 驱动没有设置 `supports_autosuspend`，仅修改 `power/control`
不能作为已发生挂起的证据。

已新增 `tools/vla_contract/recover_can_runtime_pm.py`：

1. 默认只输出计划，不操作设备。
2. 执行前核对端口、序列号、VID/PID、自报构建、正常模式和位时序，取得现有推理锁及本路 CAN 控制锁。
3. 仅将目标 CAN down，解绑该设备的 `gs_usb` 接口；不解绑父 USB 设备或 Hub。
4. 临时设置本设备 autosuspend，必须实际观察 `runtime_status=suspended`；随后恢复并观察 `active`。
5. 无论该步骤成功或失败，尝试恢复原电源策略、驱动绑定及本路 1 Mbps 配置，逐项记录清理错误。
6. 被动监听 5 秒，核对 20 类从臂核心反馈 ID。它不会执行使能、回位或推理。

先试右路的命令：

```bash
sudo /usr/bin/python3 -I /home/mips/piper_ros/tools/vla_contract/recover_can_runtime_pm.py --side right --apply
```

该试验会暂时移除并重建 `can_right`。不发送 CAN 帧，不调用 USB reset，
不修改 Hub/根总线/PCI 控制器，不进入 DFU，也不写固件。
由于这台主机有共享 xHCI 故障史，执行后仍需检查内核日志和三路实际出帧；
不能把作用目标是单设备等同于主机绝无连带故障风险。

五项离线测试已通过：目标身份错误时不操作、失败后恢复绑定与电源策略、
仅操作目标接口、控制锁互斥，以及接收路径不发送数据。真实计划预检通过。
右侧现场恢复另有下述真实报告，不能用离线测试替代现场证据。

右侧证据：`.offline/can_runtime_pm_20261214_093728_right/result.json`。
恢复前 2 秒为 0 帧，恢复后 5 秒为 15,286 帧；接口编号从 5 变为 11，
原端口、序列号、自报构建与原电源策略保持一致。期间没有新增 xHCI 错误日志。

左侧证据：`.offline/can_runtime_pm_20261214_094434_left/result.json`。
通信及同步输入验收：`.offline/readiness_verified_20261214_0945/`。

## 其他候选方法

| 方法 | 评价 |
| --- | --- |
| 单设备 USB reset 或重新配置 | 可以评估，但历史已经出现失败；其作用不等于触发本方案所需的固件 ResumeCallback，优先级较低。 |
| DFU runtime 进入 bootloader，再返回原应用 | 两路都有入口，属于另一条 MCU 重启候选路径；旧版 `dfu.c` 未在跳入 bootloader 前清除重入标记，返回路径可能受具体 bootloader 行为影响，不能直接当作可靠的一键重启。 |
| 匹配硬件后更新固件 | 上游存在主机重启后卡死问题及修复；需先确认板型、MCU、引脚与原镜像备份，不能仅凭 VID/PID 或自报提交号选镜像。 |
| 端口真正断电 | 需确认实际 VBUS/外部供电是否切断；根 Hub 历史检查不支持可靠的单端口断电，软件端口禁用不能当作真正掉电。 |
| 整个 xHCI 重绑 | 会影响三路相机、双路 CAN 与键鼠，且历史曾引发整条总线掉线，当前不具备优于单路方案的证据。 |

DFU 源码依据：[旧版启动逻辑](https://github.com/candle-usb/candleLight_fw/blob/7d59b2f/src/dfu.c)、
[当前版本对重入标记的清理](https://github.com/candle-usb/candleLight_fw/blob/master/src/dfu.c)。
ST 的 [AN3156](https://www.st.com/resource/en/application_note/an3156-usb-dfu-protocol-used-in-the-stm32-bootloader-stmicroelectronics.pdf)
描述了 Set Address Pointer 和 Leave DFU，实际返回仍取决于芯片与固件启动实现。
固件问题对照：[issue #46](https://github.com/candle-usb/candleLight_fw/issues/46)、
[修复讨论 #94](https://github.com/candle-usb/candleLight_fw/pull/94)。
端口供电边界见 [uhubctl 文档](https://github.com/mvp/uhubctl#faq)。

现场快照、预检计划与核对源码保存在 `.offline/can_alternative_recovery_20261214_0927/`。
当前仍需以恢复后真实反馈完整性、时效和三路相机来源复核判定推理条件。
