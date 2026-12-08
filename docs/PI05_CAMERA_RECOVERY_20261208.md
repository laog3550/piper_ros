# 2026-12-08 顶部相机停流恢复记录

`timed_20261208_090310` 因缺少 `top` 和 `top_info` 观测停止。双腕图像和双臂状态正常，输入拒绝数为空，顶部图像接收数为零。本次模型推理次数及动作块提交数均为 0，控制器未启动。

## 原因及处理

顶部 D455 的旧节点仍在 ROS 图中，发布者数量为 1，但实际未出图。旧日志在 2026-12-07 18:43:08 连续记录 `/dev/video0` 等设备 `Permission denied`，随后记录 `The device has been disconnected!` 并关闭深度及彩色流。这是本次观测缺失的直接证据，不能仅凭节点存在判断相机工作正常。

排查时，D455 仍在 USB 3 端口，`/dev/video0～5` 的用户 ACL 已允许 `mips` 读写。账号未加入 `video` 组；本轮未修改系统权限，尚不能确认昨晚权限变化的触发原因。权限再次丢失时仍可能复发，软件重启不等于永久修复系统权限。

录制服务确认为 `idle` 后，仅退出旧顶部相机进程并沿用原启动参数重启：`camera:=top enable_depth:=true camera_sync:=standalone top_fps:=30 top_fps_lock:=false`。两路腕部相机及其发布者保持原进程。未调用相机硬件重置、标定写入、机械臂控制或模型推理。

## 本次相机来源

重新在线核对三台相机的设备序列号、USB 序列号、六路图像及 CameraInfo 发布者 GID，并查看三路原始画面，角色与当前装置一致。安装沿用 12 月 7 日操作员“没有移动，也没有改过标定”的确认，本轮没有新增现场人工确认。

连续 CameraInfo 样本中，双腕参数与前版一致；顶部仅 K/P 焦距项变化，其余字段一致。顶部 `fx` 从 `388.4529113769531` 变为 `388.1363525390625`，`fy` 从 `387.8886413574219` 变为 `387.57257080078125`，约为共同下降 0.0815%。本次进程内连续样本稳定，另存独立快照，没有覆盖前版或原训练快照，也没有放宽 `1e-6` 内参匹配容差。

- 来源配置：`config/camera_source_profile.pi05_runtime_20261208_v1.json`。
- 内参快照：`config/collection_camera_info_snapshot.pi05_runtime_20261208_v1.json`。
- 来源配置 SHA-256：`5b9ced688a2adea116161ed46cf03700c2b3b3b144714cf60865cfc3037c9854`。
- 29999 运行配置已引用上述来源，原推理命令可沿用。若命令显式指定旧版 `--camera-source-profile`，应更新为本版。

该记录仅验证当前原始 RGB 推理来源，不授予几何控制或训练数据验收资格。相机进程再次重启后仍须只读复核 GID 与内参。

## 只读验证结果

连续采集约 20 秒取得 169 组完整观测，包含三路 RGB、双臂状态及夹爪实测力矩，状态为 16 维。输入拒绝数为 0，最大来源时差 `39.917443 ms`，最大来源年龄 `149.620515 ms`，满足原有 `40 ms` / `150 ms` 门槛。相对既有初始姿态的关节最大偏差约 `0.204°`，通过既有 `1°` 检查。

机器人指令数、控制发布者数及模型推理次数均为 0。接触标定、抓取流程、模型权重及归一化未修改，未自动启动下一轮真机推理。

证据位于 `/home/mips/piper_ros/.offline/observation_recovery_20261208_v1/`，主要文件为 `verification.json`、`runtime_identity.json`、`review_camera_session.log`、`verified_stream/` 和 `top_previous_log_tail.txt`。

只读自检命令如下，输出目录须尚不存在：

```bash
source /opt/ros/humble/setup.bash
source /home/mips/piper_ros/install/setup.bash
PYTHONNOUSERSITE=1 \
FASTRTPS_DEFAULT_PROFILES_FILE=/home/mips/piper_ros/config/collection_fastdds.xml \
FASTDDS_DEFAULT_PROFILES_FILE=/home/mips/piper_ros/config/collection_fastdds.xml \
/usr/bin/python3 /home/mips/piper_ros/tools/vla_contract/capture_pi05_live.py \
  --camera-source-profile /home/mips/piper_ros/config/camera_source_profile.pi05_runtime_20261208_v1.json \
  --control-mode position_effort \
  --output-dir "/home/mips/piper_ros/.offline/pi05_observation_check_$(date +%Y%m%d_%H%M%S)"
```
