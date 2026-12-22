"""带来源、故障、时效及写入互斥检查的从臂 CAN 会话；不自动使能或解除急停。"""
from collections import Counter
import json
import time
import can
from pi05_recorder_gate import RecorderStatusError,require_recorder_idle
from piper.piper_feedback import (HIGH_SPEED_CAN_IDS,JOINT_COMMAND_LIMITS_DEG,decode,
                                  decode_joint_angles,decode_joint_limit)
from piper.piper_two_can_align import encode_joint_targets
from pi05_can_journal import CanFrameJournal
from pi05_can_diagnostics import CanReceiveDiagnostics
from pi05_socketcan_receive import SocketcanNonblockingReader


class Refused(RuntimeError):
    pass


def recorder_idle():
    try:return require_recorder_idle()
    except RecorderStatusError as error:raise Refused(str(error)) from error


class Session:
    async_can_log = False
    fast_can_receive = False
    # 0x251~0x256 是每关节 200 Hz 的高速驱动信息帧；控制与安全守卫不使用。
    # 定时控制开启后仍会从 socket 读出这些帧，但跳过解码、诊断字典和逐帧日志，
    # 把接收预算留给角度、末端位姿、驱动状态和夹爪反馈。
    skip_high_speed = False
    MOTION_CTRL_2_PAYLOAD = bytes.fromhex('01 01 64 ad 00 00 00 00')
    # 当前反馈允许越过指令限位的余量，默认 0 即严格拒绝。回位初始化允许小幅恢复：
    # 失能或故障后整臂会落到机械限位上，落点可能比驱动 flash 的限位低零点几度，
    # 此时严格检查会让回位工具永远无法启动。限时执行另按门禁配置设置反馈容差；
    # 该容差不扩大下发目标的指令限位。
    limit_tolerance_deg = 0.0
    # 可按关节覆盖实测越限容差；未列出的关节沿用 limit_tolerance_deg。
    joint_limit_tolerances_deg = None

    def __init__(self, port, directory, delta=0.3, duration=4.0):
        self.bus = can.Bus(interface='socketcan', channel=port,
                           receive_own_messages=False)
        self._nonblocking_reader=(SocketcanNonblockingReader.from_bus(self.bus) if self.fast_can_receive else None)
        self.started = time.monotonic()
        self.counts = Counter()
        self.angles = {}
        self.angle_seen = {}
        self.motors = {}
        self.motor_seen = {}
        self.status = None
        self.status_seen = 0
        self.firmware = bytearray()
        self.limits = {}
        self.rows = []
        self.errors = 0
        self.high_speed_skipped = 0
        self.base = None
        self.delta = delta
        self.duration = duration
        self.last_target = None
        self.tx_count = Counter()
        self.port = port
        self.receive_diagnostics = CanReceiveDiagnostics(port)
        self._receive_context = None
        self.last_frame_source_monotonic = None
        self.max_send_call_ms = 0.
        try:
            self.log = (CanFrameJournal(directory / 'frames.jsonl') if self.async_can_log
                        else (directory / 'frames.jsonl').open('x'))
        except BaseException:
            self.bus.shutdown()
            raise

    def _log_frame(self, row):
        if isinstance(self.log, CanFrameJournal):
            try:self.log.append(row)
            except RuntimeError as exc:raise Refused(str(exc)) from exc
        else:
            self.log.write(json.dumps(row)+'\n')

    def receive(self, timeout=0.):
        """在 recv 返回处取时间，保留排队年龄和随后处理延迟的区别。"""
        began = time.monotonic()
        reader=getattr(self,'_nonblocking_reader',None)
        frame = reader.receive() if reader is not None and timeout==0 else self.bus.recv(timeout=timeout)
        finished = time.monotonic()
        wall = time.time()
        context = self.receive_diagnostics.poll(began, finished, wall)
        if frame is None:return False
        self._receive_context = context
        try:self.process(frame)
        finally:self._receive_context = None
        return True

    def diagnostics(self):
        return {**self.receive_diagnostics.snapshot(), 'max_send_call_ms': self.max_send_call_ms,
                'high_speed_skipped': self.high_speed_skipped,
                'python_can_version':getattr(can,'__version__','unknown'),
                'receive_backend':('socketcan_recvmsg_nonblocking' if getattr(self,'_nonblocking_reader',None) is not None else 'python_can')}

    def send(self, can_id, payload):
        began = time.monotonic()
        self.bus.send(can.Message(arbitration_id=can_id, data=payload,
                                  is_extended_id=False), timeout=0.05)
        finished = time.monotonic()
        call_ms = (finished-began)*1000
        self.max_send_call_ms = max(self.max_send_call_ms, call_ms)
        self.tx_count[f'0x{can_id:03X}'] += 1
        self._log_frame({'t':finished-self.started, 'direction':'tx', 'id':can_id,
                         'data':bytes(payload).hex(), 'send_call_ms':call_ms,
                         'sent_monotonic_ns':round(finished*1e9)})

    def process(self, frame):
        if self.skip_high_speed and frame.arbitration_id in HIGH_SPEED_CAN_IDS:
            # 仍保留接收计数，预备阶段的核心反馈完整性检查依赖这些计数。
            self.counts[frame.arbitration_id] += 1
            self.high_speed_skipped += 1
            return
        now = time.monotonic()
        wall = time.time()
        event = self.receive_diagnostics.record(frame, now, wall, receive=self._receive_context)
        source_age = None if event['source_age_ms'] is None else event['source_age_ms']/1000
        # 被拒绝的帧也入日志并留在内存诊断中，不能先抛异常丢掉现场。
        # 正常帧保留紧凑时序；慢帧保留完整现场，避免扩大高频日志的编码和存储开销。
        slow = (not event['age_valid'] or (event['source_age_ms'] or 0.) >= 40.
                or (event.get('poll_gap_ms') or 0.) >= 20. or (event.get('recv_call_ms') or 0.) >= 20.
                or (event.get('receive_to_process_ms') or 0.) >= 20.)
        row = dict(event) if slow else {key:event[key] for key in
              ('id','data','error','source_timestamp_ns','age_valid')}
        if not slow:
            for key in ('source_age_ms','poll_gap_ms','recv_call_ms','receive_to_process_ms'):
                value = event.get(key)
                if value is not None:row[key] = round(value,6)
        row.update(t=now-self.started-max(0., source_age or 0.), processed_t=now-self.started, direction='rx')
        self._log_frame(row)
        if not event['age_valid']:
            age_text = '非有限' if source_age is None else f'{source_age:.3f}s'
            raise Refused(f'原始 CAN 帧时间无效或过期：{age_text}（{self.port}，CAN ID=0x{frame.arbitration_id:03X}）')
        now -= max(0.0, source_age)
        self.last_frame_source_monotonic = now
        cid, data = frame.arbitration_id, frame.data
        if frame.is_error_frame:
            self.errors += 1
            raise Refused('收到 CAN 错误帧')
        if frame.is_extended_id or frame.is_remote_frame:
            raise Refused('收到非预期的扩展帧或远程帧')
        self.counts[cid] += 1
        if 0x150 <= cid <= 0x17F or cid in (0x470, 0x471):
            raise Refused(f'发现其他指令源 0x{cid:03X}')
        if 0x2B1 <= cid <= 0x2C8:
            raise Refused('发现另一套偏移反馈，主臂状态不符合断电前提')
        angles = decode_joint_angles(cid, data)
        if angles:
            self.angles.update(angles)
            self.angle_seen[cid] = now
        motor = decode(cid, data)
        if motor:
            self.motors[motor.joint] = motor
            self.motor_seen[motor.joint] = now
            if motor.status_code != 0x40:
                raise Refused(f'joint{motor.joint} 未使能或有故障：{motor.status_code:#x}')
        if cid == 0x2A1:
            if len(data) != 8 or data[0] != 1 or data[1] or int.from_bytes(data[6:8], 'big'):
                raise Refused(f'机械臂状态异常：{data.hex()}')
            self.status = data.hex()
            self.status_seen = now
        if cid == 0x4AF:
            self.firmware.extend(data)
        limit = decode_joint_limit(cid, data)
        if limit:
            self.limits[limit.joint] = vars(limit)

    def drain(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            frame = self.bus.recv(timeout=min(0.005, max(0, end-time.monotonic())))
            if frame:
                self.process(frame)

    def check(self):
        if isinstance(getattr(self,'log',None), CanFrameJournal):
            try:self.log.check()
            except RuntimeError as exc:raise Refused(str(exc)) from exc
        now = time.monotonic()
        if len(self.angles) != 6 or len(self.angle_seen) != 3:
            raise Refused('六关节角度不完整')
        if max(now-t for t in self.angle_seen.values()) > 0.08:
            raise Refused('关节反馈过期')
        if max(self.angle_seen.values())-min(self.angle_seen.values()) > 0.02:
            raise Refused('关节角度不同步')
        if len(self.motors) != 6 or max(now-t for t in self.motor_seen.values()) > 0.15:
            raise Refused('驱动反馈不完整或过期')
        if now-self.status_seen > 0.08:
            raise Refused('机械臂状态过期')
        for joint, angle in self.angles.items():
            low, high = JOINT_COMMAND_LIMITS_DEG[joint]
            if joint in self.limits:
                low = max(low, self.limits[joint]['min_angle_deg'])
                high = min(high, self.limits[joint]['max_angle_deg'])
            tolerance = self.limit_tolerance_deg
            if self.joint_limit_tolerances_deg:
                tolerance = self.joint_limit_tolerances_deg.get(joint, tolerance)
            if not low-tolerance <= angle <= high+tolerance:
                extra = f'（反馈容差 {tolerance:.3f}°）' if tolerance else ''
                raise Refused(f'{self.port} joint{joint} 当前姿态 {angle:.3f}° '
                              f'超出指令限位 {low:.3f}~{high:.3f}°{extra}')
        if self.base:
            for joint, angle in self.angles.items():
                cap = self.delta+0.18 if joint == 6 else 0.15
                if abs(angle-self.base[joint]) > cap:
                    raise Refused(f'joint{joint} 超过测试位移边界 {cap}°')

    def target(self, angles):
        self.check()
        self.last_target = dict(angles)
        # 默认沿用 MOVE_J 高跟随；回位对比可显式选择位置速度模式。
        self.send(0x151, getattr(self,'motion_ctrl_2_payload',Session.MOTION_CTRL_2_PAYLOAD))
        for cid, payload in encode_joint_targets(angles):
            self.send(cid, payload)

    def record(self, phase, target=None):
        self.check()
        self.rows.append({'t':time.monotonic()-self.started, 'phase':phase,
                          'actual_deg':dict(self.angles), 'target_deg':target})

    def hold(self, target, seconds, phase):
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            self.target(target)
            self.drain(0.02)
            self.record(phase, target)

    def ramp(self, start, goal, phase):
        began = time.monotonic()
        while True:
            u = min(1.0, (time.monotonic()-began)/self.duration)
            blend = 10*u**3-15*u**4+6*u**5
            target = {j:start[j]+(goal[j]-start[j])*blend for j in start}
            self.target(target)
            self.drain(0.02)
            self.record(phase, target)
            if u >= 1:
                break


class GripperSession(Session):
    """在既有 CAN 会话检查之外，完整读取同帧的开口、反馈力矩和状态。"""
    def __init__(self, port, directory):
        super().__init__(port, directory)
        self.gripper = None
        self.gripper_effort_nm = None
        self.gripper_status = None
        self.gripper_seen = 0

    def process(self, frame):
        super().process(frame)
        if frame.arbitration_id == 0x2A8:
            if len(frame.data) != 8:
                raise Refused('夹爪反馈帧必须为 8 字节，包含开口、力矩与状态')
            self.gripper = int.from_bytes(frame.data[:4], 'big', signed=True) * 1e-6
            self.gripper_effort_nm = int.from_bytes(frame.data[4:6], 'big', signed=True) * .001
            self.gripper_status = frame.data[6]
            source = getattr(self,'last_frame_source_monotonic',None)
            self.gripper_seen = source if source is not None else time.monotonic() - max(0., time.time() - frame.timestamp)

    def check(self):
        super().check()
        if self.gripper is None or time.monotonic() - self.gripper_seen > .08:
            raise Refused('夹爪反馈过期或缺失')
