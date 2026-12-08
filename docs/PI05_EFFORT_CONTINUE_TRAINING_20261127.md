# 2026-11-27 从臂夹爪实测力矩续训

## 数据与参数

本次使用 Asia/Shanghai 日期为 2026-11-27 的采集数据继续训练。起点为 2026-11-26 已训练 10000 次更新的 `9999` 权重目录，模型编号从 0 开始；不使用 `17999`。

- 今日共有 21 条保存成功的 Episode。按用户明确确认，9 条缺少完成标注的条目已经补记录制区间内最后一帧顶部相机画面，记录实际复核时间，来源为 `post_collection_backfill`。
- 原 `episode.json` 已逐条备份至 `.offline/effort_training_20261127/backfill/`；原始 rosbag 保持只读。
- 14 条、7212 帧通过完整任务、原始来源及连续性门禁，全部用于 train。
- 保留原模型的 `scene_02` 留出来源：13 条、6535 帧，仅用于 test。场景组不跨划分，新统计只使用今日 train。
- 7 条暂未进入本次训练：`86/87/92/101/102` 的完成帧不属于连续有效片段；`94/95` 缺少 `perturbation_id`。补记视觉完成确认不会消除来源同步问题。

动作使用 `control_mode=position_effort` 和 `effort_action_source=follower_next_state`，左右各增加一维有符号从臂实测力矩目标。实际状态/动作为 16 维，π0.5 内部仍为 32 维，动作块为 16 步。

训练参数为 batch 16、追加 10000 次更新，累计编号从 10000 到 20000，最终目录编号预期为 `19999`。沿用原 LoRA 参数及冻结规则；新增力矩监督和归一化统计后，重新初始化 Adam 状态。学习率使用 100 步 warmup、峰值 `5e-5`、10000 步 cosine decay 到 `5e-6`。

每 2000 步保存检查点，保留最近一个完整检查点；保存时可能同时占用新旧两份空间。新目录独立于来源权重。训练完成后仍须离线验证，训练进程不连接 ROS/CAN。

## 实现

`tools/vla_contract/continue_pi05_effort.py` 校验来源指纹、采集日期、独立审计、场景划分、16 维特征和 train 统计，使用本地掩码损失扩展继续训练。来源权重的参数集合、逐文件 SHA-256、OpenPI 版本及双分支 LoRA 形状都须匹配。

转换器新增 `--split-groups`，用于显式保留既有 `scene_01=train`、`scene_02=test`；它不能遗漏或引入未知场景组。`--audited-preflight` 复用同来源、同阈值、同力矩契约和 SHA-256 的审计预检，写出时仍重新逐帧核验。`--image-writer-threads` 启用并行无损图像写入。

固定上游 `normalize.save` 只保存数值统计，会省略掩码有效计数。最终检查点绑定时先核对数值统计与已核准资产完全一致，再补回原掩码统计证据；不允许用该步骤掩盖数值或已有证据不一致。

## 任务位置

- 数据集：`/home/mips/pi05_datas/lerobot/banana_effort_bimanual_20261127_v1`
- 准备与启动目录：`/home/mips/pi05_datas/training_setup/banana_effort_continue_9999_add10000_b16_20261127`
- 新训练目录：`/home/mips/pi05_datas/training_runs/banana_effort_continue_9999_add10000_b16_20261127`
- 阶段状态：准备目录的 `job_status.json`
- 训练日志：准备目录的 `training.log`
- 步数和 loss：训练目录的 `progress.json`
- 最终来源、参数和检查点摘要：训练目录的 `training_record.json`

启动脚本 `launch_training.sh` 固定 CUDA/OpenPI 环境。LeRobot v3 使用独立的 CPU Torch，`LD_LIBRARY_PATH` 将其同版本库放在旧运行环境的 Torch 库之前，避免 Python 接口与扩展库混用。GPU 检查已确认 `jax==0.5.3`、`cuda:0`、batch 16 动作/掩码形状 `(16,16,32)`。

`pipeline.py` 在数据转换完成后自动启动训练，失败写明原因。准备阶段清理了本会话合成测试临时文件和已结束旧训练可重新生成的 Hugging Face 读取缓存，以腾出转换和检查点空间。

## 实际启动核验

数据、来源和统计门禁均已通过。训练进程 PID 为 `1643220`，已观察到累计 `10021`、新增 `21` 次更新，最近日志 loss 为 `0.2987`。该值为启动核验快照，实时状态以训练目录的 `progress.json` 为准。

第一次参数更新因设备内进度回调要求 CPU backend 而停止，没有产生检查点；已保留首次日志，复用经再次核验的统计重新启动。当前进度由上游主机日志提取，不在 JIT 中执行回调。后续入口在跟踪组件初始化完成后安装主机日志记录器。

固定来源摘要的复用只接受文件 inode、大小、mtime、ctime 均未变化且早于已核验审计边界的来源；发生变化则重新读取字节并核对 SHA-256。临时 repo 别名解析为同一真实数据目录以共用读取缓存。训练结束时再次核对数据与证据，并将掩码统计计数绑定到最终检查点。
