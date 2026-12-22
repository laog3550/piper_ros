# 2026-12-21 右爪盒壁未夹持与香蕉抓放耗时修复

本次针对 `timed_20261221_105433` 和 `timed_20261221_105005` 的离线记录完成修复，
未启动真机推理、未连接 ROS/CAN、未发送机械臂指令。配置、控制逻辑和离线测试已更新，
实际真机效果仍需现场核验。

## 现象与直接原因

### 1. 右臂 `right_lift` 未形成盒壁夹持并超时

`timed_20261221_105433` 中：

- 右爪在 27.4～29.6 秒从 75 mm 张开快速闭合时，右臂仍在向抓取位姿运动；
  28.68～29.56 秒工具点位置变化约 `y +11 mm、z +12 mm`，随后继续移动到
  `y≈120～135 mm、z≈15～18 mm`。示教中右爪是在右臂到达抓取位姿并基本静止后才闭合。
- 夹爪在运动中被盒壁边缘偏置挡住：位置指令降到 `2.89 mm`，实测开口停在
  `26.6 mm`，随后 55 秒仅缓慢压到 `22.7 mm`，实测闭合负载约 `-0.55 N·m`。
- 旧 `transport_grip` 正式夹稳条件只要求开口不小于 `min_contact_opening_mm=2 mm`
  且负载稳定，因而把 `26.6 mm` 的偏置顶推误判为 `holding`，冻结夹爪指令。
- 右臂随后长时间停留在原抓取位姿附近，`right_lift` 阶段 60 秒超时；
  顶部图与右腕图显示盒子仍在桌面、右爪未真正夹住盒壁。用户现场确认
  “根本没有夹持，夹爪一直闭合不上”。

### 2. 香蕉抓取闭合与放置耗时过长

`timed_20261221_105433` 香蕉从开始到松爪落盒约 20.03 秒：

- `await_closing=5.34 s`，`preclosing=1.89 s`，`acquiring=9.48 s`，
  之后因一次握力短时低于死区重新进入 `acquiring/await_fresh` 又约 1.27 秒；
- `acquiring` 主要受标定预紧速度 `0.5 mm/s` 限制，从指令 `43.0 mm` 到
  `38.7 mm` 的 4.3 mm 行程即耗时约 8.6 秒；
- 抬升门禁要等夹稳后才放行，模型随后才产生抬升与开爪预测。

`timed_20261221_105005` 则因香蕉接触截面不同，预紧位置指令已到标定闭合终点
`37.9 mm`，实测开口约 `40.4 mm`，实测闭合负载 `-0.848 N·m` 始终低于锁存目标
`-1.040 N·m`（误差超出约 `0.028 N·m` 死区）。由于不允许向 `37.9 mm` 以下外推，
锁存目标无法到达，等待 20 秒超时；画面和负载表明香蕉已被夹住，但控制器拒绝建立
稳定夹持。

## 修改内容

### 香蕉抓取速度与终点稳定判据

- `config/pi05_grasp_flow_banana_box.gripper.v1.json` 新增
  `acquire_speed_mm_s=2.0`。`pi05_grasp_flow.py` 在配置阶段校验其为
  “标定速度（0.5 mm/s）～3.0 mm/s”的有限值，并把接触后预紧速度提高至 2.0 mm/s；
  原标定闭合终点、负载上限、稳定时间、开口跨度、运动抬升门禁和释放门禁保持不变。
- 到达标定闭合终点（`previous_can_mm <= max(min_command_mm, bounds[0]) + 0.001`）
  时，若实测闭合负载稳定且不低于
  `max(contact_delta_nm, 0.5 * max_effort_delta_nm)`，允许把锁存目标调整为当前
  可稳定维持的闭合负载，避免因香蕉截面位置变化等待不可达目标直到超时。
- `holding/await_fresh` 阶段的负载误差容差取原死区的 2 倍，避免正常短时波动（如
  `105433` 中约 `0.039 N·m` 的一次跌落）反复打断已确认夹持；在 `acquiring`
  阶段仍保持原死区，失载或超过 `contact_delta_nm` 门槛的下限仍会重新确认。
- 新增 `acquire_speed_mm_s` 与终点负载锁存、保持阶段波动容忍的离线测试。

### 右爪盒壁夹持

- `pi05_transport_grip.py` 新增 `ApproachSettleGate`：
  `right_lift` 的 `await_open/await_contact` 阶段，模型给出闭合请求时先暂缓夹爪闭合，
  直到右臂实测与目标关节在 `0.3 s` 窗口内的最大跨度均不超过
  `4°/s × 0.3 s = 1.2°`，或暂缓达到 `2.0 s`；张开请求始终放行。放行后锁存本次
  抓取结果，避免右臂持续模型抖动导致夹爪永不闭合。
  `execute_pi05_timed.py` 接入该门禁，并在 `grasp_flow_state.json` 记录
  `right_approach_gate`（是否已放行/正在暂缓、暂缓时长、关节跨度）。
- 搬运夹持配置新增可选 `max_contact_opening_mm=12.0`，并纳入
  `pi05_transport_grip.validate_settings` 校验；首次盒壁接触确认（包括正式
  夹稳路径和接触预确认路径）要求实测开口不超过该上限，防止把 `26 mm` 这类
  单侧顶推误报为已夹稳。原 `min_contact_opening_mm=2 mm`、负载门槛、失稳保护和
  释放逻辑不变。
- 新增 `ApproachSettleGate` 单元测试（暂缓闭合、稳定后放行、最长等待放行、
  小开口噪声不误触发）以及 `max_contact_opening_mm` 边界和 `26.6 mm` 不锁存用例。
- `config/pi05_grasp_flow_banana_box.gripper.v1.json` 的 `说明` 同步补充以上行为和
  2.0 mm/s 预紧速度说明。

## 离线验证

- `test_pi05_grasp_flow.py`、`test_pi05_transport_grip.py`、
  `test_pi05_arm_sequence.py`、`test_pi05_release_retreat.py`：148 项通过。
- `test_pi05_timed.py -k "transport or natural_place or release_retreat or placement_handoff or placed_release"`：
  9 项通过（约 74 秒）。
- 生产配置、接触标定证据与 `validate_flow_evidence` 校验通过。
- 旧 `timed_20261221_102727` 的空爪闭合修复保持有效；本次未修改该路径的
  退出距离保护、夹爪力矩上限或释放确认规则。

以上结论均来自离线回放、代码分析和假 CAN 测试，不代表已经通过真机任务验收。
