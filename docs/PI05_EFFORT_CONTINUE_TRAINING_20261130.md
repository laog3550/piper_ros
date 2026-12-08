# 2026-11-30 从 checkpoint19999 续训

用户授权：只使用本次新采集的 26 条 Episode；缺少完成标记的条目统一补到最后一帧；从 checkpoint19999 追加 10000 次更新，batch_size=16；验证集和测试集不再使用旧 scene_02，改为从本批数据随机抽取完整 Episode。

## 来源与补标

本批来源为 `/home/mips/pi05_datas/banana_task_complete_episodes/episode_000111` 至 `episode_000136`，采集日期均为 Asia/Shanghai 的 2026-11-30，原始场景标识均为 scene_01。已有 10 条完成标记保持不变，另外 16 条按用户复核确认补记录制逻辑区间内最后一帧顶部 RGB 的真实 Header。

补标来源为 `post_collection_backfill`，依据为 `user_confirmed_last_recorded_top_frame`，记录实际复核时间。原始元数据逐条保存在 `.offline/effort_training_20261130/backfill/`，原始 rosbag 保持只读。

有些最后顶部图像不能单独构成三相机同步的训练输入。新参数 `--allow-confirmed-last-frame` 只允许把用户确认的最后实际顶部图像作为完成标签，且其时间必须落在转换器已核验的连续有效来源段内。它不会把该未同步图像强行加入训练样本；实际导出的每帧仍须通过原有 RGB、状态与下一时刻动作同步门禁，完整任务开头、中途连续性与最小窗口要求不变。错误图像、非末帧、未确认标注和来源中断不能通过此例外。

该完成标签策略在独立审计、转换清单和训练证据中同时绑定为 `user_confirmed_last_top_frame_in_contiguous_segment/1`，不是默认启用的来源门禁放宽。

## 随机划分

使用源 Episode ID 加固定种子 20261130 做 SHA-256 排序，抽取 3 条验证、3 条测试，其余用于训练。若 26 条全部合格，则为 train=20、validation=3、test=3。若有来源质量不合格，先排除并记录原因，再对合格来源随机划分；至少保留 10 条训练与各 3 条独立留出来源。

原场景标识不会被改写。同一源 Episode 的全部帧及片段属于同一集合，禁止跨集合泄漏。审计、转换与训练均核对同一份随机计划和来源摘要。本轮评估是同场景的 Episode 留出评估，不作为跨 scene 泛化证明。

## 训练契约

- 来源运行配置：`config/pi05_checkpoint19999_runtime.json`；继续使用双分支 LoRA、π0.5、内部 32 维、16 步动作窗口。
- 有效状态和动作仍为 16 维：14 维双臂绝对位置及左右从臂下一时刻有符号实测夹爪力矩。
- 不将力矩取绝对值；未知目标由 action_mask 排除。
- 新归一化统计只使用本轮 train 集，验证与测试均不参与参数更新或统计计算。
- 新训练目录与来源检查点分离。只加载来源权重，使用新的 Adam 状态；100 步 warmup、峰值 5e-5、10000 步 cosine decay 至 5e-6。
- 累计步数从 20000 开始，到 30000 结束，最终检查点目录编号预计为 29999。
- 每 2000 步保存，沿用源权重的冻结规则；训练过程不连接 ROS/CAN。

## 文件位置

- 准备与阶段状态：`/home/mips/pi05_datas/training_setup/banana_effort_continue_19999_add10000_b16_20261130`
- 转换数据：`/home/mips/pi05_datas/lerobot/banana_effort_bimanual_20261130_v1`
- 新训练目录：`/home/mips/pi05_datas/training_runs/banana_effort_continue_19999_add10000_b16_20261130`
- `job_status.json` 记录当前审计、转换或训练阶段。
- 训练期间，`job_status.json` 同时同步 `global_step`、`new_updates`、`target_new_updates`、`target_global_step`、`loss`、`elapsed_seconds` 和 `new_updates_percent`。`training_status`、`progress_updated_at_unix_ns` 与 `progress_file` 标明来源状态和更新时间。同步程序每 2 秒检查一次；训练源进度每 20 步更新一次。
- `source_selection_result.json` 记录实际入选、排除原因及三个集合的 Episode 名单。
- `split_plan.json`、`source_audit.json` 和 `conversion_manifest.json` 绑定实际随机划分。
- 训练开始后，训练目录的 `progress.json` 记录实际累计步数、新增更新数与 loss。

新权重不会自动替换当前真机运行配置。训练结束、检查点指纹与归一化绑定完成后，才有可供后续独立验证的新模型。

## 本次实际准备结果

26 条来源全部通过独立审计，无排除项；16 条缺标记录的原元数据备份与补标后摘要均逐条匹配。新来源的 Episode ID 与 checkpoint19999 的训练来源不重叠。

固定种子随机划分结果为 train=20、validation=3、test=3。验证来源为 `episode_000124、episode_000129、episode_000134`，测试来源为 `episode_000126、episode_000130、episode_000132`，其余本批条目均为训练来源。

准备回归共 68 项测试通过，另有 21 个子项通过；包括真实 rosbag 到 LeRobot 三划分的 16 维数据与负力矩读回。GPU 预检为 JAX 0.5.3、cuda:0，batch16 的动作与掩码形状均为 `(16,16,32)`。

后台全流程已启动，源数据审计已完成并进入数据转换。后续阶段和训练是否已经开始以准备目录 `job_status.json` 及训练目录 `progress.json` 为准，不将数据准备阶段视为已完成参数更新。

当前运行已进入训练。为正在运行的进程增加了独立状态同步，不重启或修改训练进程；后续启动的流程也会在等待训练时自动合并上述进度字段。流程原有的划分、PID、错误与完成检查点字段继续保留。
