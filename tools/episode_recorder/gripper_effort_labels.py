"""用原始指令锚点和连续使能反馈确定力矩标签，不按指令发送频率切段。"""
from bisect import bisect_right


class EffortLabels:
    def __init__(self, commands, feedback, max_feedback_age_ns):
        # command: (stamp, effort, enabled_without_reset)
        # feedback: (stamp, status)，来源字段和字节一致性由录制转换器先核对。
        self.commands = commands
        self.command_times = [row[0] for row in commands]
        self.feedback = feedback
        self.feedback_times = [row[0] for row in feedback]
        self.max_age = max_feedback_age_ns
        self.boundaries = []
        boundary = -1
        previous = None
        for stamp, status in feedback:
            if (status & 0x3f or not status & 0x40
                    or (previous is not None and (stamp - previous[0] > self.max_age
                                                  or (status ^ previous[1]) & 0x80))):
                boundary = stamp
            self.boundaries.append(boundary)
            previous = stamp, status

    def at(self, timestamp):
        ci = bisect_right(self.command_times, timestamp) - 1
        fi = bisect_right(self.feedback_times, timestamp) - 1
        proof = {'valid': False, 'command_stamp_ns': None, 'feedback_stamp_ns': None}
        if ci < 0:
            return 0., {**proof, 'reason': '尚无原始力矩指令锚点'}
        stamp, effort, valid = self.commands[ci]
        proof.update(command_stamp_ns=stamp, held_ns=timestamp - stamp)
        if not valid:
            return 0., {**proof, 'reason': '最近指令失能、清错、设置零点或力矩越界'}
        if fi < 0 or timestamp - self.feedback_times[fi] > self.max_age:
            return 0., {**proof, 'reason': '夹爪反馈缺失或过期'}
        feedback_stamp, status = self.feedback[fi]
        proof.update(feedback_stamp_ns=feedback_stamp)
        if status & 0x3f or not status & 0x40 or stamp <= self.boundaries[fi]:
            return 0., {**proof, 'reason': '反馈故障、失能、回零状态改变或中断后尚无新指令'}
        return effort, {**proof, 'valid': True, 'reason': '有原始指令锚点，连续使能反馈内保持设定'}
