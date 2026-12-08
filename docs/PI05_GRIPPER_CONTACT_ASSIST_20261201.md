# 29999 夹爪接触位置补偿

已实现显式可选的夹爪位置补偿。夹紧阶段不再只调节驱动力矩参数，还可以在实测接触范围内小幅调整开口；释放时撤销补偿。现有左侧香蕉 v1 标定仅覆盖约 41.7～42.7 mm，未覆盖随后运行中的实际接触过程；该模式默认关闭，不能把离线测试当成抓取成功验收。

## 实现与限制

- 继续使用 29999 的 16 维动作、原有归一化和有符号力矩目标。原模型目标、原有 PI 及其力矩参数上限分别记录；辅助位置环只使用标定覆盖的力矩增量，不悄悄把模型目标改成常数。
- 接触标定得到可用的开口区间、最小已测指令开口、闭合速度、噪声死区及闭合响应。没有三个合格接触点、响应非单调、反馈仍明显运动、触点过于接近机械闭合端或噪声过大时，不生成配置。
- 标定配置绑定来源结果的 SHA-256。父子进程同时核对配置摘要、闭合符号、驱动参数及坐标约定；不能用旧空载记录直接启用。
- 补偿只在已测开口窗口和位置修正权限内生效。接触区内指令速度不超过标定速度；最终量化后的指令仍受本次执行速度、整次位移范围和 0～100 mm 开口限制。
- 反馈故障、失能、过期及无有效控制区间仍拒绝。没有恢复先前已移除的力矩误差幅度／持续时间停机门槛。
- `left_hold_right` 模式明确禁用右夹爪位置补偿；未标定侧继续使用原来的反馈控制。
- `contact_phase` 区分 `approach`、`contact`、`holding`、`bounded_contact`、`bounded_no_contact`、`releasing`、`inactive`、`disabled`。这些是位置和力矩代理状态，不能单独证明抓住香蕉。超过辅助标定力矩范围时记录饱和，不宣称已经达到原模型目标。
- 位置补偿模式本身不自动暂停六关节、改变抬升时序或重训。2026-12-06 新增的显式可选抓取流程将建立接触、持续夹持和稳定后放行接入连续执行器，使用前仍需要覆盖实际抓取部位的新标定及放置区域配置，详见 [抓取流程说明](PI05_GRASP_FLOW_20261206.md)。不能仅凭负力矩把所有动作当作夹持。

当前固定开口换算仍为模型 raw 左侧加 1.8 mm、右侧加 1.1 mm 得到 CAN 开口。对本次 2745 组真实观测的数值核对通过，关节和力矩未改动；它不能替代物理零点和相同物体触物开口的核对，因此未自动修改这两个偏置或硬件零点。

## 第一步：接触标定

先停止其他推理或采集程序，让机械臂在便于观察的位置静止。把同一硬质假香蕉固定在夹爪内，起始开口稍大于接触宽度，确认尚未接触、手已离开夹爪工作区。程序只从当前反馈开口缓慢闭合，不自动移动六关节，也不自动张开到指定位置。

如果当前已经夹着香蕉，先让香蕉有支撑、机械臂静止、手离开夹爪，再做有限松开准备。例如只让左夹爪从当时实测开口增加 1 mm，速度 0.5 mm/s：

```bash
/usr/bin/python3 /home/mips/piper_ros/tools/vla_contract/calibrate_pi05_contact.py \
  --send --side left --fixed-object \
  --release-mm 1 --speed-mm-s 0.5 --command-effort-nm 1.0
```

此入口只允许开口增大或保持，发送层拒绝反向夹紧；不发送六关节、模式或零点指令。最多允许增加 5 mm，并始终限制在 0～100 mm。它允许从已有预紧状态卸载，因此不套用闭合标定的 0.8 N·m 起始上限，但没有改变后续闭合标定的上限。

结果状态为 `release_preparation_completed`，使用独立的 `piper_gripper_release_preparation/1` 记录类型，不能用于生成接触配置，也不会自动接着闭合。输出中的 `physical_clearance_verified=false` 表示仍需操作员观察是否已留出间隙。省略 `--send` 只打印计划，不连接 CAN。

有限松开后，再只读检查双臂当前状态及模型 raw 开口换算：

```bash
/usr/bin/python3 /home/mips/piper_ros/tools/vla_contract/calibrate_pi05_contact.py --inspect
```

准备好后，操作员执行左夹爪接触标定。例如最多从当前开口闭合 3 mm、速度 0.5 mm/s、驱动参数 1.0 N·m：

```bash
/usr/bin/python3 /home/mips/piper_ros/tools/vla_contract/calibrate_pi05_contact.py \
  --send --side left --closing-sign -1 \
  --fixed-object --start-clear \
  --max-close-mm 3 --speed-mm-s 0.5 \
  --command-effort-nm 1.0 \
  --profile-output /home/mips/piper_ros/config/pi05_gripper_contact_banana.v1.json
```

`3 mm` 是本次明确允许的接近行程，不是香蕉宽度；起始间隙必须落在该行程内，且留出后续接触保持点的余量。无接触时到达行程末端就停止并保留证据，不自动扩大行程。若失败，先读输出原因再调整起始开口或行程；不将失败记录升级为标定成功。

每个 0.2 mm 保持点持续 0.8 秒，忽略前 0.3 秒后要求至少 40 帧反馈。默认闭合方向力矩增量至少 0.15 N·m，局部标定实测力矩绝对值超过 0.8 N·m 就停止继续闭合；这是标定过程的实际负载边界，不是恢复运行时的力矩跟踪误差门禁。允许用 `--max-measured-effort-nm` 显式调整，最多 1.0 N·m；不能凭提高此值替代固定负载与响应核对。

只允许发送 `0x159`、`enable=1`、`set_zero=0`，不发送六关节、使能恢复、模式切换或硬件零点设置。双侧反馈持续检查，关节漂移超过 0.5°或反馈失效即停止。结束后不自动松开物体，固件可能保持最后目标。Ctrl+C 停止继续发送；现有软件急停入口也已识别新的标定进程。

合格后才会新建上面指定的配置文件，已有文件不会覆盖。原始结果位于打印的 `.offline/gripper_contact_<时间>/`，保留逐点反馈和双侧原始 CAN 日志。只有左侧标定时，配置也只启用左侧补偿。

如需右侧同类标定，独立执行 `--side right` 并保存至另一文件。已有结果可只读复核、合并配置：

```bash
/usr/bin/python3 /home/mips/piper_ros/tools/vla_contract/calibrate_pi05_contact.py \
  --build-profile /绝对路径/左侧标定/result.json /绝对路径/右侧标定/result.json \
  --profile-output /home/mips/piper_ros/config/pi05_gripper_contact_both.v1.json
```

不要删除或修改已绑定的标定结果。物体、指爪、真实零点或接触宽度变化后，应重新标定；此配置不是跨物体通用参数。

### 原始反馈负值与标定起点

未采样侧只监听，原始编码器在闭合零点附近可能是小负值；保留其符号，不把它当成负开口指令，也不因此阻止另一侧标定。该侧仍须通过反馈时效、使能、故障和六关节检查。采样侧起始开口仍必须大于 0 且不超过 100 mm，所有实际发送指令仍限制在 0～100 mm，未改变驱动限位或硬件零点。

采样侧若起始实测力矩已超过本次上限，会在第一条指令前拒绝，不能把已经夹持或预紧的状态当作尚未触物的基线。`--start-clear` 是操作员声明，不能覆盖实际读数检查。先解除原来的夹持／预紧，让物体与指爪留小间隙，再重新执行标定。

预检失败也会保存 `preflight_feedback` 和 `last_feedback`，分别报告左右侧原始开口、力矩、状态和采样角色。`selected_start_checks` 只表示数值检查，`physical_clearance_verified=false` 表示程序没有自行证明物体间隙。

## 第二步：显式启用优化模式

标定成功生成配置后，使用现有命令增加 `--gripper-contact-profile`：

```bash
bash /home/mips/piper_ros/tools/vla_contract/pi05_real_timed.sh 420 300 \
  --profile /home/mips/piper_ros/config/pi05_checkpoint29999_runtime.json \
  --gripper-feedback-control \
  --gripper-closing-sign -1 -1 \
  --gripper-effort-nm 1.0 1.0 \
  --gripper-contact-profile /home/mips/piper_ros/config/pi05_gripper_contact_banana.v1.json
```

标定文件缺失、被修改、符号或力矩参数不匹配时，在模型加载或 CAN 执行之前拒绝。省略这个参数仍是原模式，不会自动启用未经标定的位置补偿。

下一次运行同时保存 `controller/trajectory.jsonl`：后台线程每 0.2 秒 flush、每 1 秒 fsync，控制线程不等待磁盘同步。正常退出还会保存原有 `trajectory.json` 和 `result.json`。强制杀死进程仍可能丢失最后缓冲，应按原始 CAN 计数核对，不能把残留行数当作完整动作时长。

新的逐周期记录包含原模型 raw 开口、原基础 CAN 开口、最终 CAN 开口、位置补偿量、原目标与实际力矩、辅助力矩增量、饱和与接触状态。运行状态中的 checkpoint 编号也改为实际配置编号，避免 29999 被显示为固定 9999。

## 离线验证

测试覆盖模拟固定物体的闭环响应、未触物、不可达目标、释放、过大力矩时撤销补偿、正负闭合符号、CAN 量化、完整限幅、右臂保持、配置篡改、默认不连接硬件及日志截断恢复；并保留原异步交接、300 秒虚拟运行和旧标定回归。

真实记录回放仅用于输入、接线和边界检查。模拟标定参数没有写出可供真机使用的配置，固定历史反馈不能证明补偿后的真实力矩或抓取成功率。

产物：`/home/mips/piper_ros/.offline/gripper_contact_assist_20261201_v1/`，其中 `tests.log` 是测试日志，`offline_verification.json` 是数值坐标核对与 21 个真实候选的静态接线回放。此次开发发送机械臂指令 0 条，权重、训练数据、归一化和驱动限位配置未修改。
