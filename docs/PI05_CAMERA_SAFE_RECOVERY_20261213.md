# 2026-12-13 相机停流与受限恢复记录

> 2026-12-14 更新：用户已撤销此前 USB-CAN 和相机恢复的操作限制，要求检查
> 其他修复方法。下文的操作禁令及单一路径要求属于 2026-12-13 的历史记录，
> 不作为现行操作约束；当前授权见根目录 `AGENTS.md`。实际出帧、固定内参、
> 来源身份和推理时效仍按既有验收标准核对。

> 后续状态（20:00 之后）：顶部 D455 已在**不拔插、不复位 USB** 的情况下恢复，左腕持续正常；右腕仍未出帧。下面 19:xx 的“等待操作员单台拔插”保留为历史记录，当前结论以文末“20:00 之后”一节为准。

## 故障及影响范围

`timed_20261213_192551` 在等待首组完整观测时失败。双腕 RGB 接收数均为0，
缺少两路 CameraInfo；顶部收到297帧，双臂状态各收到452条。模型已加载和预热，
但真机观测推理与动作提交均为0，CAN执行器未启动。

另一次恢复记录显示：先各切换一次双腕彩色流，未恢复；随后退出并重启双腕进程。
19:32:20，内核报告 `xHCI host not responding to stop endpoint command`、
`HC died; cleaning up`，共享控制器 `0000:00:14.0` 下的USB设备整体掉线。
这解释了键鼠、CAN和相机一起中断；不能将其报告为仅相机节点故障。

19:55的主控制器重绑属于此前单独授权的历史操作。本轮没有执行或重复该操作。
本轮开始时USB设备均已重新枚举，但三个相机进程未运行，双臂CAN接口为DOWN。

## 本轮改进

1. `start_cameras.launch.py` 显式支持 `orbbec_uvc_backend`，腕部默认改为 `v4l2`，
   通过内核UVC接口采集。当前仍沿用640×480、双腕15 fps、顶部30 fps、固定曝光、
   `standalone` 与既有时间域。没有修改标定快照或降低来源门槛。
2. 恢复按单台进行，系统用户服务均为 `Restart=no`；实际出帧验证通过后再推进。
   节点存在、设备可枚举、`Pipeline start done` 均不能单独视为恢复成功。
3. `run_pi05_real_timed.py` 在加载模型前先只读采集一组完整同步观测，检查三路RGB、
   CameraInfo、双臂状态、来源绑定与时效。失败时约10秒退出，不加载权重或创建控制器。
   成功时预检子进程退出；模型加载后重新启动连续采集，仍执行全部来源与时效检查，
   不复用预检旧观测。
4. 根目录 `AGENTS.md` 增加相机恢复约束，禁止将单台停流自动升级为USB设备、Hub、
   根总线或主控制器复位，禁止循环重开失败设备。

厂商提供 [V4L2与LibUVC后端说明](https://orbbec.github.io/OrbbecSDK_v2/docs/tutorial/performance_tuning.html)
和 [ROS启动参数说明](https://orbbec.github.io/OrbbecSDK_ROS2/en/source/camera_devices/4_application_guide/launch_parameters.html)。
切换后端只是在当前环境减少直接USB接口接管的处理路径，不能证明主控制器故障已根治。
未按文档中的其他建议修改系统缓冲、重启系统或重新插拔全部设备。

## 现场进展

- 左腕 `CV27561000MR`：单次启动恢复，8秒取得118张新鲜图像及121条CameraInfo，
  固定内参匹配；随后45秒取得674张新鲜图像及676条CameraInfo，图像实测约14.99 fps，
  最大接收帧龄37.34 ms，无规格或内参拒绝；继续保持运行。
- 右腕 `CV275610002H`：可识别，V4L2正常启动后仍没有首帧；两次被动观察均未收到图像。
  已停止该轮进程，没有继续重启或复位设备。
- 顶部 `338122301303`：正常启动后仍无帧，驱动明确报告 `Frames Timeout`。
  已停止该轮进程，没有继续重启或复位设备。
- 请求操作员分别只拔插右腕及顶部相机自身的USB连接，保持安装位置不变；
  不拔Hub、USB-CAN或机械臂供电。等待现场完成后继续验证。
- 双臂CAN接口在此前USB整体重新枚举后为DOWN。本轮尚未重启CAN服务。
  后续若需要恢复，只能先确认没有推理、回位或控制会话，再使用既有
  `sudo systemctl restart piper-can-up` 入口；不能直接操作底层接口。

在右腕和顶部重新出帧前，不能生成“已恢复”结论，也不能沿用旧相机GID直接推理。
三路恢复后须重新核对设备身份、严格匹配固定内参、生成新的会话来源，并完成连续只读观测验证。

## 验证与证据

- 相机后端配置、来源绑定、启动超时、预检先于模型加载、录制服务门禁等40项相关测试通过。
- 真实 `--inference-only` 入口在约10秒的输入预检阶段退出，未进入权重加载，
  未创建控制器；保留了当前缺失源和原始接收计数。
- 本轮没有执行USB/PCI重绑、`usbreset`、CAN测试帧、机械臂动作或主机重启。
- 证据目录：`/home/mips/piper_ros/.offline/camera_safe_recovery_20261213/`。
  主要文件为 `started.json`、`left_stage.json`、`wrist_stage_delayed.json`、
  `top_stage.json`、`preflight_missing_input/status.json` 及对应用户服务日志。
- 历史整条USB掉线证据：`.offline/wrist_stream_recovery_20261213_1930/kernel_usb_failure.log`。
  历史主控制器恢复证据：`.offline/usb_host_recovery_20261213/rebind_result.json`。

## 20:00 之后：右腕底层定位与停流检测/恢复改进

顶部 D455 在未拔插、未复位 USB 的情况下恢复出帧；左腕继续稳定运行。右腕保持原状：USB `2-7` 已重新枚举，8 个 UVC 接口、彩色节点 `/dev/video22` 与 `/dev/video24`、640×480 YUYV、15 fps 均正常；但没有任何相机进程运行时，直接 V4L2 采集仍无帧。本轮没有再次执行 USB 复位、拔插、Hub/根总线重绑或失败设备的循环重试。

### 同步模式核对

此前“切自由运行模式仍无效”需要修正一个概念：

- 右腕探针读到 `syncMode=2`。Orbbec 的同步模式是位标志，`2` 对应 `OB_MULTI_DEVICE_SYNC_MODE_STANDALONE`，不是 secondary，也不是 free-run。
- Gemini 305 的 `supportedSyncModes` 只包含 STANDALONE、PRIMARY、SECONDARY_SYNCED、SOFTWARE_TRIGGERING、HARDWARE_TRIGGERING、SOFTWARE_SYNCED，**不包含 FREE_RUN**。因此 `right_free_run_probe.cpp` 设置 `OB_MULTI_DEVICE_SYNC_MODE_FREE_RUN` 不是 G305 支持的“自由运行”等价操作；8 秒 `frames=0` 不能证明 sync mode 是根因。
- 探针已把原配置恢复为 STANDALONE（`restored_original_sync=true`）。在该模式下直接采集仍无帧，说明问题不在同步模式，而在更底层的设备流端点或 USB 端点状态。

### 底层证据

- `right_device_readonly.log`：SDK 报 `Failed to query USB device serial number`，但仍能按 SN 读取同步配置、预设；`syncMode=2`、`triggerOut=0`、`framesPerTrigger=1`。
- `/dev/video22` 的 `v4l2-ctl --all` 可正常读取驱动、格式、裁剪、15 fps 和 UVC 控制项；USB `2-7` 为 `authorized=1`、`bConfigurationValue=1`、`bNumInterfaces=8`、`speed=5000`、`runtime_status=active`。
- 历史 `kernel_usb_failure.log`：19:32:20 `xhci_hcd 0000:00:14.0: xHCI host not responding to stop endpoint command`、`HC died; cleaning up`，共享控制器下相机、USB-CAN、键鼠一起掉线。此前日志还有 `usbfs: ... did not claim interface 5 before use`。这与“设备枚举正常但 UVC 流端点不出帧”的表现一致，不能排除设备固件/端点状态在主机控制器恢复后仍未恢复。
- 结论边界：现有软件证据只能把问题定位到 ROS 以下、UVC 流端点/设备内部状态；尚未证明可由纯软件重置恢复。没有操作员明确授权时，不进行拔插、断电、USB 复位或主控制器重绑。

### 新增的停流检测与受限恢复

1. `tools/episode_recorder/camera_stream_health.py`
   - 按角色分别统计 RGB 与 CameraInfo 的首帧、最后接收时间、最大间隔和实测帧率。
   - 状态：`no_frames`、`image_stalled`、`info_missing`、`info_stalled` 为硬故障；`low_fps` 为降级，不自动停流。
   - 默认首帧超时 8 秒、RGB 停流 2 秒、CameraInfo 停流 2 秒、最低帧率比例 0.5；均可显式覆盖。
2. `tools/vla_contract/capture_pi05_live.py`
   - 在原有同步观测等待中加入同一健康状态；每 0.5 秒把 `stream_health`、`stream_fatal_roles`、`stream_message` 写入 `input_status.json`。
   - 某路出现硬故障时立即以 `RuntimeError('相机停流：...')` 退出，不再等满 25 秒；不重启相机、不操作 USB。
   - 每帧 `capture.json` 也记录 `stream_health`，便于追溯停流发生在哪一路。
3. `tools/episode_recorder/camera_watchdog.py`
   - 被动订阅指定角色，持续写 `camera_health.json`；只报告，不重启或复位设备。
   - 适合在推理/录制之外独立运行，提前发现单路停流。
4. `tools/episode_recorder/safe_camera_recovery.sh`
   - 单台、一次启动：先拒绝已有同角色进程，启动所选角色，随后用 `camera_watchdog.py` 做有时限的真实出帧观测。
   - 通过则保持运行；失败则只结束本次启动的进程组，写 `result.json`，**不复位 USB、不自动重试、不影响其他相机**。
   - 未在本次运行中执行右腕恢复；保留当前状态，由操作员决定是否进行这一次软件级尝试。

### 本轮只读验证

- `camera_watchdog.py --roles left_wrist top --seconds 6`：`overall=ok`，左腕约 14.3 fps、顶部约 33.2 fps，均无硬故障。证据：`.offline/camera_stream_health_20261213/left_top_watchdog.json`。
- `camera_watchdog.py --roles right_wrist --seconds 5 --first-frame-timeout-s 3`：3.1 秒报 `right_wrist：启动后 3.1 s 仍无 RGB 首帧`，退出码 1。证据：`.offline/camera_stream_health_20261213/right_wrist_watchdog.json`。
- `capture_pi05_live.py` 以 `--first-frame-timeout-s 3` 做只读预检：3.1 秒以 `相机停流：right_wrist：启动后 3.1 s 仍无 RGB 首帧` 退出；顶部和左腕在同一份 `input_status.json` 中均为 `ok`，右腕 `no_frames`。未加载模型、未创建控制器、未发送机械臂指令。证据：`.offline/camera_stream_health_20261213/capture_preflight/input_status.json`。

### 使用方式

```bash
# 被动查看当前三路（只读，不重启）
source /opt/ros/humble/setup.bash
python3 tools/episode_recorder/camera_watchdog.py \
  --profile config/camera_source_profile.pi05_runtime_20261213_v1.json \
  --roles left_wrist right_wrist top --seconds 10 \
  --output .offline/camera_health_current.json

# 仅对右腕做一次软件级启动与出帧验证；失败会自动停止本次进程，不复位 USB
bash tools/episode_recorder/safe_camera_recovery.sh right_wrist 12
```

在右腕真正出帧前，不生成“已恢复”结论，不沿用旧相机 GID 直接推理，也不把节点存在或 `Pipeline start done` 当作恢复成功。若这次单台软件启动仍无帧，下一步只能由操作员按设备安全流程决定是否对右腕单独断电/拔插；软件侧不再循环重试。

## 20:23 右腕单台软件恢复结果

按单台、一次、不碰 USB 的流程执行：

```bash
bash tools/episode_recorder/safe_camera_recovery.sh right_wrist 12
```

结果：12 秒内没有 RGB/CameraInfo 首帧，脚本只停止了本次启动的进程组，`usb_reset=false`、`retry=false`；左腕和顶部未受影响。证据：`.offline/camera_recovery_20261213_202335_right_wrist/`。

`launch.log` 的关键序列：

1. SDK 识别到 `CV275610002H`，固件 `1.0.70`，同步模式 `OB_MULTI_DEVICE_SYNC_MODE_STANDALONE`。
2. `Pipeline start done!`，开始采集 `/dev/video22`（640×480 YUYV 15 fps）。
3. 约 8 秒后：`set xu failed, errno: Connection timed out`。
4. 约 13 秒后：再次 `set xu failed`，随后
   `Protocol.cpp(66) Request failed, statusCode: 8, msg: Device response size(0) < response header size(10), propertyId: 1037`，类型 `IO`、状态 `1004`。

`propertyId: 1037` 是 `OB_STRUCT_DEVICE_TIME`。连设置设备时间这样的 vendor XU 控制都超时，说明设备侧 vendor 控制通道已经无响应；`/dev/video22` 能打开、格式能读，不代表流端点能出帧。

SDK 源码中的“故障自动重启设备”分支：

- `VendorPropertyAccessor::executeAndCheck()` 只在 `autoRebootEnabled_` 且状态为 `HP_STATUS_DEVICE_RESPONSE_IO_ERROR` 时重试并调用 `triggerReboot()`。
- 源码注释明确写明：该分支 **只对 LibUVC 生效**；V4L2/WMF 平台不会产生该状态，因此当前 V4L2 路径不会自愈。
- `triggerReboot()` 通过 vendor XU 发送 `OB_PROP_DEVICE_RESET_BOOL=1`，让设备自行重启；它不执行 USB reset、unbind/bind 或 Hub/根总线复位。

另有一条次要配置问题：launch 日志报 `color gain value is out of range[16,248]`，当前 `orbbec_color_gain` 默认 0。左腕在相同配置下仍能出帧，因此这不是右腕无帧的原因；后续可把腕部增益改为有效值（如 16）并单独复核，但本轮不改。

### 待决策

已准备 `.offline/camera_safe_recovery_20261213/device_reboot_probe.cpp` 与同名二进制。它默认是 dry-run，只有显式传 `--confirm` 才会调用一次 `Device.reboot()`：

```bash
.offline/camera_safe_recovery_20261213/device_reboot_probe \
  .offline/camera_safe_recovery_20261213/sdk_readonly.xml --confirm
```

该动作是设备级软件重启，会让右腕 USB 断开并重新枚举；在共享 xHCI 控制器曾经整条掉线的背景下，不自动执行、不循环重试。是否尝试由操作员明确决定。

## 操作员单独恢复右腕后的验证流程

你已选择由操作员只对右腕 `CV275610002H` 单独断电/拔插，不触碰 Hub、USB-CAN 或机械臂供电。重连后按以下顺序验证；不要沿用旧会话的发布者 GID 直接推理。

```bash
# 1. 只读确认右腕仍在原端口、序列号正确，且其他设备没有被牵动
lsusb -t
cat /sys/bus/usb/devices/2-7/serial        # 应为 CV275610002H
journalctl -k --since '-5 min' --no-pager | grep -E 'usb 2-7|xhci|uvc' | tail -30

# 2. 只启动右腕一次，并用真实出帧验证；失败会停止本次进程，不复位 USB
bash tools/episode_recorder/safe_camera_recovery.sh right_wrist 15 \
  config/camera_source_profile.pi05_runtime_20261213_v1.json 12

# 3. 三路被动健康检查
source /opt/ros/humble/setup.bash
python3 tools/episode_recorder/camera_watchdog.py \
  --profile config/camera_source_profile.pi05_runtime_20261213_v1.json \
  --roles left_wrist right_wrist top --seconds 10 \
  --output .offline/camera_health_after_right_recovery.json

# 4. 三路都出帧后，生成新的推理会话来源（右腕重启后 GID 会变化）
python3 tools/episode_recorder/refresh_runtime_camera_profile.py \
  --confirm-installation --seconds 8
```

第 4 步会做三件事：

- 用当前发布者 GID、设备序列号和固定内参生成新的 `runtime_identity.json`；
- 生成新的 `config/camera_source_profile.pi05_runtime_<时间>_v1.json`，不覆盖旧文件；
- 用生产加载器 `capture_pi05_live.local_profile` 复核新文件，并写 `result.json`。

生成新来源后，推理命令需要显式使用它：

```bash
# 给 run_pi05_real_timed.py 增加 --camera-source-profile <新文件>
# 或把 checkpoint runtime 配置里的 camera_source_profile 字段指向新文件
```

旧 `camera_source_profile.pi05_runtime_20261213_v1.json` 仍绑定右腕旧 GID，右腕重启后会按设计拒绝，不能改旧文件绕过。

如果第 2 步仍无帧：

- 保留 `launch.log`、`watchdog.log` 和内核日志；
- 不重复执行同一恢复步骤，不再尝试 LibUVC 自动重启；
- 回到操作员侧检查右腕单独供电/USB 连接或设备本体，而不是复位整条 USB。

## 20:28 右腕恢复成功

操作员仅对右腕 `CV275610002H` 单独断电/拔插后，V4L2 启动恢复出帧：

- 约 `15.009 fps`，12 秒内 164 张 RGB、167 条 CameraInfo，最大接收间隔约 133 ms；
- 进程保持运行：`ros2 launch` PID `970515`，相机节点 PID `970525`；
- USB 仍为 `2-7`，序列号 `CV275610002H`，未执行 USB 复位、未自动重试；
- 证据：`.offline/camera_recovery_20261213_202822_right_wrist/`。

已生成并验证新的推理会话来源：

- 新来源：`config/camera_source_profile.pi05_runtime_20261213_202905_v1.json`
  - SHA-256：`27ab82ef9335ee7671ce00f3c1b3cc682fae4244a667645cec4acf766e9b9da8`
- 新身份：`.offline/camera_runtime_refresh_20261213_202905/runtime_identity.json`
  - SHA-256：`3a2f18a2d8a93d97540c3f10315ba20bd7a9f3246b10541f6aa5dcf577985316`
- 生成时三路帧数：left_wrist 117、right_wrist 103、top 261；三路 CameraInfo 均收到；
- `config/pi05_checkpoint20499_banana83_runtime.json` 的 `camera_source_profile` 已指向新来源；
- 生产加载器 `capture_pi05_live.local_profile` 复核通过，6 路发布者 GID 绑定。
- 本次生成过程 `robot_commands=0`、`can_frames_sent=0`、`usb_reset=false`、`camera_restart=false`。

## 当前剩余阻塞：CAN 接口仍为 DOWN

三路相机已恢复后，`capture_pi05_live.py` 只读预检仍不能组成完整观测：

- 三路 RGB/CameraInfo 均 `ok`；
- `/piper_vector/{left,right}/slave_feedback` 有 50 Hz 消息在进，但源时间戳约为 58 分钟前，全部按 150 ms 时效被丢弃；
- `can_left`、`can_right` 均为 `state DOWN`、`can state STOPPED`，RX/TX 计数为 0。这是 19:32 USB 整条掉线后留下的状态；
- 因此推理仍不能开始，和相机无关。

按项目约束，恢复只能使用 `sudo systemctl restart piper-can-up`，且执行前须确认没有推理、回位或控制会话；禁止 loopback、USB 复位/重绑、发送试验 CAN 帧。`piper-can-up` 会同时重启左右两路。是否现在执行由操作员确认；本轮没有执行。

### CAN 重启执行状态

已确认没有 `execute_pi05_timed`、`run_pi05_real*`、`pi05_return`、`real_control` 或遥操作控制会话；只有 11:22 启动的只读 CAN 采集进程仍在运行。随后尝试 `sudo -n systemctl restart piper-can-up`，因当前会话没有免密 sudo 而返回“password is required”，接口未变化。该命令需要操作员在当前终端输入密码执行：

```bash
sudo systemctl restart piper-can-up
ip -details link show can_left  | head -8
ip -details link show can_right | head -8
```

期望两路均为 `state UP`，`can state ERROR-ACTIVE`，波特率 1 Mbps。接口恢复后若 `/piper_vector/*` 仍是旧时间戳，需要重启 11:22 启动的只读 CAN 采集进程，使其重新订阅；这不会发送控制帧。

### CAN 接口已 UP，但总线无帧

操作员执行 `sudo systemctl restart piper-can-up` 后：

- `can_left`、`can_right` 均为 `state UP`、`can state ERROR-ACTIVE`、`bitrate 1000000`、sample-point 0.750；
- 两路 RX/TX 计数均为 0；
- 被动 `candump can_left` / `candump can_right` 在 3 秒内没有任何帧；
- `/piper_vector/{left,right}/slave_feedback` 仍在发布约 59 分钟前的缓存，`header_age_ms` 约 3.54e6 ms，`valid=False`。

这说明接口配置已恢复，但总线上没有机械臂反馈帧。当前没有推理/回位/遥操作控制会话，也没有发送试验帧。下一步是现场确认双臂供电和 CAN 总线连接/终端电阻；在 RX 计数增加前，重启只读采集或推理都不会产生新鲜状态。

若双臂上电后 `ip -s link show can_*` 的 RX packets 开始增加，但 `/piper_vector` 仍保持旧时间戳，再重启 11:22 启动的只读采集进程（PID 863306）使其重新绑定 SocketCAN；该重启只读，不发送控制帧。

### 用户反馈“一切正常”后的只读复核

相机侧仍正常，但 CAN 侧复核结果未变化：

- `can_left`、`can_right` 保持 `UP`/`ERROR-ACTIVE`/1 Mbps，但 RX packets 仍为 0；
- `/piper_vector/{left,right}/slave_feedback` 的 header age 约 3,596,958 ms（约 60 分钟），`valid=False`，仍是缓存数据。

因此完整同步观测仍不能组成，推理会继续因双臂状态过期而失败。需要在现场确认双臂供电、急停状态、CAN 线及终端电阻；在 `ip -s link show can_*` 的 RX packets 增长前，不重启只读采集或推理，也不发送试验帧。

### CAN “接口正常”与“总线有帧”的区分

用户确认双臂已上电、无急停、CAN 正常后，只读复核仍为：

- `can_left`/`can_right`：`UP`、`ERROR-ACTIVE`、1 Mbps，但 RX/TX packets 均为 0；
- 被动 `candump can_left` / `can_right` 3 秒无帧；
- `/piper_vector` 仍为约 60 分钟前的缓存，`valid=False`。

当前三路 gs_usb 适配器映射：

| 接口 | USB 端口 | 序列号 | 状态 |
| --- | --- | --- | --- |
| `can_left` | `1-13` | `004B00395443570F20393433` | UP / ERROR-ACTIVE / RX 0 |
| `can_right` | `1-4` | `004C003B5443570F20393433` | UP / ERROR-ACTIVE / RX 0 |
| `can1` | `1-7.2` | `0028002C4148570B20343133` | DOWN（第三路/备用） |

`ip link` 为 UP 只说明接口已配置，不证明机械臂反馈到达适配器。需要用 `candump` 或 RX 计数确认；若 RX 仍为 0，应检查机械臂 CAN 线是否插在上述两个适配器上、机械臂 24V 是否真正输出，以及第三路 `can1` 是否被误接。未发送任何试验帧或使能帧。
