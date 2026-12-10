# 连续真机控制的 CAN 接收延迟诊断与后台日志

本次在连续执行器 `execute_pi05_timed.py` 中补充 CAN 接收与控制阶段耗时诊断，并将双臂高频 `frames.jsonl` 的 JSON 编码、写入、flush、fsync 移至后台线程。原有 CAN 帧年龄上限 `80 ms`、未来时间容差 `5 ms`、反馈完整性、故障及运动门禁继续生效；过期帧仍立即拒绝，不通过丢弃旧帧或放宽阈值继续运动。

本次没有启动新的真机运动。

## 背景与修改范围

`timed_20261209_130703` 在约 116 秒、5395 个完整控制周期后因 `原始 CAN 帧时间无效或过期：0.083s` 停止。该次运行三次插值已启用，异步交接过期丢弃与拒绝均为 0，未记录 CAN 错误帧。双臂各有约 38.6 万条 CAN 日志，原来每条日志都在控制线程同步编码和写文件。

旧代码在保存超龄帧之前抛出异常，最终日志无法确定是哪一帧、处理时是否出现接收调用间隔异常，也不足以将该次停止归因于磁盘。此次修改为后续运行补齐现场，并移出一项高频同步 I/O。

只有连续执行器的 `ControlledArm` 默认启用后台 CAN 日志；回位、标定和单块工具继续使用原来的同步日志方式。公共 `Session` 增加诊断能力，直接调用 `process(frame)` 的工具不会伪造 `recv` 返回时刻。

## 后台 CAN 日志

新增 `pi05_can_journal.py`，每臂使用独立的 `CanFrameJournal`：

- 控制线程仅构造记录并调用非阻塞入队；后台线程完成 JSON 编码和写盘。
- 队列容量为 `8192` 条；每批最多写 `256` 条，保持单臂日志的 FIFO 顺序。
- 后台每约 `0.2 s` flush、每约 `1 s` fsync；正常关闭时排空队列并同步文件。
- 队列满会明确拒绝继续运动；后台写入失败会在后续入队或状态检查时报告，不静默丢弃记录。
- 每个日志线程收尾最多等待 `1 s`。未完成写入、同步失败或计数不一致时，本次控制结果不能报告成功。
- 原始停机原因保留在 `error`；收尾遇到的附加日志错误分别保留在 `trajectory_log_error`、`can_log_error` 或具体日志汇总中，不覆盖原始 CAN 停机原因。

小体积的请求确认、拒绝回复及抓取状态原子文件仍沿用原有同步发布顺序。大体积轨迹原有的后台日志与运动结束后汇总方式继续使用。

`controller/result.json` 新增 `can_frame_journals.left/right`：

| 字段 | 含义 |
| --- | --- |
| `submitted_events` | 成功入队的事件数 |
| `written_events` | 已写入文件缓冲的事件数 |
| `durable_events` | 已经 fsync 的事件数 |
| `failed_events` | 因队列满而未能入队的事件数 |
| `queue_capacity`、`queue_high_water` | 队列容量及观测到的高水位 |
| `writer_finished`、`error` | 收尾是否完成及日志错误 |

强制结束进程仍可能丢失尾部缓冲，不能将残留 JSONL 行数当作完整控制周期或完整 CAN 事件数。

## 接收延迟字段

连续执行器改用 `Session.receive()`。它在调用 `bus.recv()` 前、返回后，以及开始处理帧时分别取时；原始时效门禁仍按开始处理时的来源年龄判断。

结果保存在 `controller/result.json.can_diagnostics.left/right`，也会随推理入口的 `controller` 字段汇总：

| 字段 | 含义 |
| --- | --- |
| `last_rejected_frame` | 最后因年龄无效被拒绝的帧及完整时序现场 |
| `max_ms` | 来源年龄、接收调用间隔、调用耗时、处理延迟等观测最大值 |
| `recent_frames` | 最后 32 个已进入处理函数的帧，包含被拒绝帧 |
| `slow_frames` | 最近 16 个满足诊断阈值或年龄无效的帧 |
| `last_poll` | 最近一次接收调用的起止时间与间隔，即使未收到帧也更新 |
| `max_send_call_ms` | `bus.send()` 调用的最大耗时 |

每个完整帧现场包含 `port`、`id`、`data`、错误帧/扩展帧/远程帧标记，以及以下时间信息：

| 字段 | 含义 |
| --- | --- |
| `source_timestamp_ns` | SocketCAN 帧的墙钟来源时间戳，由 `python-can` 的浮点时间戳换算 |
| `received_monotonic_ns` | `recv()` 返回后的单调时间 |
| `processed_monotonic_ns` | 开始处理该帧的单调时间 |
| `receive_age_ms` | `recv()` 返回时，来源时间戳已经过去的时间 |
| `source_age_ms` | 开始处理时的来源年龄，也是原有时效检查依据 |
| `poll_gap_ms` | 上一次接收调用返回到本次调用开始的间隔 |
| `recv_call_ms` | 本次接收调用耗时，包含可能发生的线程调度延迟 |
| `receive_to_process_ms` | 接收返回到开始处理该帧的间隔 |
| `processing_gap_ms` | 两次帧处理开始之间的间隔 |
| `source_gap_ms` | 同一 CAN ID 相邻来源时间戳的间隔 |
| `wall_clock_step_ms` | 相邻处理时刻的墙钟增量与单调时钟增量之差 |
| `receive_timing_available` | 是否确实通过带接收计时的接口收到该帧 |
| `age_valid` | 是否通过原有来源时效检查 |

这些字段不能单独测量纯总线传输延迟。来源年龄还包含内核排队、Python 接收和线程调度时间。

`frames.jsonl` 保留原有 `t`、`direction`、`id`、`data`、`error` 等字段。正常 RX 帧增加来源时间、处理时间及紧凑的延迟字段；来源年龄达到 `40 ms`，或接收调用间隔、调用耗时、接收后处理延迟达到 `20 ms` 时，保存完整诊断现场。以上 `40 ms`、`20 ms` 仅用于诊断取样，不是新的停机阈值。TX 记录增加 `send_call_ms`、`sent_monotonic_ns`。

## 控制阶段耗时

`controller/result.json.control_timing` 在正常结束和异常停止时均保存：

- `active_phase`、`active_phase_elapsed_ms`：停止现场所在阶段及该阶段已经过去的时间。
- `cycle_elapsed_ms`、`max_cycle_elapsed_ms`：当前未完成周期及已观测运动周期的耗时；运动结束后的反馈观察和日志收尾不计入运动周期最大值。
- `current_cycle_ms`：当前周期已经执行的阶段耗时。
- `completed_phases`：各阶段已经完成的次数、累计时间、最大时间。

运行阶段包括 `request_read`、`packet_load_and_ack`、`feedback_check`、`trajectory_and_grasp`、`can_send`、`progress_publish`、`trajectory_enqueue`、`feedback_pump`。预备和最终反馈分别记为 `preparing`、`final_feedback`。

每条轨迹的 `control_timing_ms` 保存截至构建该条轨迹时的周期阶段耗时，不含之后的完整入队和反馈 pump；完整阶段最大值及停机现场以结果汇总为准。原有 `max_control_dt_ms` 现在在异常停止时也保留，但它按周期控制取样点计算，未完成周期中的停顿还应查看 `control_timing`。

## 下次超时如何判断

1. 查看 `last_rejected_frame` 的 CAN ID、载荷和 `source_age_ms`，确认真正触发门禁的帧。
2. `poll_gap_ms` 较大时，说明接收调用之间存在长间隔；结合控制阶段耗时检查计算、原子发布、发送或线程调度。`feedback_pump` 也包含正常轮询和等待，不能只因该阶段耗时接近一个控制周期就认定异常。
3. `recv_call_ms` 或 `receive_to_process_ms` 较大时，重点关注接收调用内或接收返回附近的调度停顿。
4. 接收调用保持及时但 `receive_age_ms` 持续增长时，检查接收队列积压及 CAN/USB 驱动链路；仍需结合 `source_gap_ms` 和其他系统证据，不能据单个值认定硬件断流。
5. 同时检查墙钟变化、日志队列高水位与日志错误。若 `wall_clock_step_ms` 出现突变，应单独排查时钟；若日志积压或失败，应检查磁盘与后台写入负载。

## 离线验证

本次完整相关回归共 281 项，全部通过；同时通过 Python 编译检查与 `git diff --check`。

测试覆盖 FIFO 与完整持久化、磁盘阻塞时控制线程可继续入队、队列满、写入及 fsync 失败、关闭超时、日志创建失败时释放 CAN 资源、后台日志失败后拒绝再发送目标、83 ms 超龄帧的现场留存、未来/非有限时间戳拒绝、墙钟跳变、接收与处理延迟区分、双臂日志收尾、未完成控制周期、原始停机原因保留及已有抓取/回位/插值回归。

主要测试命令：

```bash
cd /home/mips/piper_ros/tools/vla_contract
python3 -m unittest \
  test_pi05_can_journal test_pi05_can_diagnostics test_pi05_timed \
  test_pi05_gripper_control test_calibrate_pi05_contact test_pi05_return \
  test_pi05_motion_handoff test_pi05_return_hold test_pi05_grasp_flow \
  test_pi05_gripper_release test_pi05_trajectory_journal test_pi05_recorder_gate
```

以上验证不依赖真实 CAN 或机械臂。本次不能据此宣称历史的 83 ms 停机原因已被确定，或后续真机不再发生 CAN 超时。
