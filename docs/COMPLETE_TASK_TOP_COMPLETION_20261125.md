# 完整任务完成帧统一绑定顶部相机

完整任务的 `task_complete` 统一引用 `/camera_top/D455/color/image_raw` 的实际 `header.stamp`。桌面、网页和录制器后端均执行此规则；原子技能的 `skill_complete` 仍可选择对应相机。

## 相机帧与同步参考时刻

三路 RGB 并非硬件同步，顶部帧的真实 Header 可以比完整因果图像组参考时刻早几十毫秒。因此分别记录：

- `source_topic` 与 `header_stamp_ns`：顶部相机中可以逐帧定位的真实图像。
- `alignment_reference_timestamp_ns`：经核验的三路 RGB、双臂反馈因果图像组参考时刻。若省略，沿用 `header_stamp_ns`。

参考时刻不得早于顶部 Header，二者偏差不得超过 40 ms。转换器必须在实际 rosbag 中找到绑定顶部帧，并验证该图像确实属于指定参考时刻选出的图像组。单纯修改话题名、伪造 Header 或只填写参考时刻均不能通过此检查。

完整任务的数据截止、状态与下一时刻动作选择、连续片段和窗口覆盖使用已核验的图像组参考时刻。重新绑定相机不会移动原有完成事件，也不会裁掉已经确认的任务末段。自动停止后保存成功时，只确认经过顶部帧绑定和来源校验的候选；同步或连续性不通过时仍须复核，不退回腕部标记。

## 2026-11-25 已有数据迁移

范围为 `/home/mips/pi05_datas/banana_task_complete_episodes` 内的 36 条已保存完整任务：

- 原先 12 条绑定顶部，保持原样。
- 17 条腕部完成标记已改为原完成图像组中对应的顶部真实 Header。
- 7 条原先没有完成标记，保持缺失：`episode_000031`、`episode_000033`、`episode_000040`、`episode_000041`、`episode_000042`、`episode_000056`、`episode_000064`。

29 个现有完成标记均已在实际 rosbag 中逐一找到对应顶部图像。17 条迁移记录的顶部 Header 比旧腕部 Header 早 0.097422～25.334285 ms，原完成参考时刻、逻辑截止和连续窗口数保持一致。原始 rosbag 使用只读方式打开，文件集合、大小与修改时间保持一致。

备份与逐条迁移清单位于 `/home/mips/pi05_datas/validation/completion_top_rebind_complete_20261125_153534`：

- `backup/`：36 条原始 `episode.json` 的逐字节备份。
- `migration_plan.json`：17 条变更的新旧 SHA-256、Header 与验证结果。
- `migration_result.json`：写入后检查、29 个真实顶部帧匹配及缺失标记清单。
- `collection_restart.json`：空闲状态下重启采集服务与界面，加载新规则的记录。

每条变更元数据保留 `completion_binding_migrations` 历史及 `binding_migration` 来源，便于审阅和恢复。若需回滚，应先确认当前元数据 SHA-256 仍等于清单中的新摘要，再恢复对应备份，避免覆盖后续人工修改。

本次修改使 17 条原始元数据的来源摘要发生变化。历史训练使用的导出数据集、归一化资产、checkpoint 与训练记录保持原样；其来源旧快照可以由本次备份追溯。后续重新导出须使用迁移后的元数据重新审计并生成摘要。

## 验证

相关回归测试覆盖完整任务采集、停止、成功保存、缺少顶部相机拒绝、腕部完整任务标记拒绝、原子技能兼容，以及异步顶部帧绑定后所有采样时间、状态、动作和窗口数一致。网页合成 ROS 流测试确认，即使请求选中腕部，完整任务完成标记仍绑定顶部。测试使用独立 ROS domain，不向实体机械臂发送指令。

## 后续缺失标记补标

2026-11-25 16:02，按用户明确指示，将上述 7 条原先缺失完成标记的 Episode 补标到已保存结束区间内最后一帧实际顶部 RGB。原始录制、停止、保存时间不变，补标使用 `annotation_origin=post_collection_backfill`，通过 `reviewed_at_unix_ns` 与 `annotations_updated_at_unix_ns` 记录本次实际复核时间，不将补标时间回填成旧录制时间。

本次检查目录已有 37 条保存数据，全部具有唯一顶部完成标记。补标中的 `episode_000031`、`episode_000040`、`episode_000042` 通过完成帧来源校验；`episode_000033`、`episode_000041`、`episode_000056`、`episode_000064` 未通过，保留 `sft_frame_gate_failed` 及实际失败原因。补标没有放宽来源、同步、连续性或训练资格检查，也没有将绑定帧换成更早的合格帧。

备份、逐条图像 Header、消息编号及图像摘要位于 `/home/mips/pi05_datas/validation/completion_last_top_backfill_20261125_155908`，其中 `backup/` 为原始 7 条元数据，`补标报告.txt` 与 `backfill_result.json` 为本轮结果。
