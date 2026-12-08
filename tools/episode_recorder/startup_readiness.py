"""启动时核对真实来源与首批落盘覆盖；只读取 CDR Header，不解码图像像素。"""

import sqlite3
import struct
import time
from contextlib import closing
from camera_sync import CameraSyncMonitor


def header_ns(raw):
    if len(raw) < 12 or raw[0] != 0 or raw[1] not in (0, 1):
        raise ValueError('无效 CDR Header')
    sec, ns = struct.unpack_from('<iI' if raw[1] == 1 else '>iI', raw, 4)
    if sec < 0 or not 0 <= ns < 1_000_000_000 or sec * 1_000_000_000 + ns <= 0:
        raise ValueError('无效来源时间戳')
    return sec * 1_000_000_000 + ns


class StartupReadiness:
    def __init__(self, topics, vector_validator=None, *, camera_topics=(), max_camera_skew_ms=40,
                 camera_sync_startup_sec=5.0, effort_topics=(), effort_validator=None,
                 frame_validators=None):
        self.topics = tuple(topics)
        self.vector_validator = vector_validator
        self.effort_topics = tuple(effort_topics)
        self.effort_validator = effort_validator
        self.frame_validators = frame_validators or {}
        self.observations = {}
        self.persisted = {}
        self.last_error = '等待实际来源数据'
        self.camera_sync = CameraSyncMonitor(camera_topics, max_skew_ms=max_camera_skew_ms,
                                             startup_sec=camera_sync_startup_sec)

    def observe(self, topic, raw, *, wall_ns=None, monotonic_ns=None):
        wall_ns = time.time_ns() if wall_ns is None else wall_ns
        monotonic_ns = time.monotonic_ns() if monotonic_ns is None else monotonic_ns
        previous = self.observations.get(topic, {})
        try:
            if topic in self.effort_topics:
                anchor = self.effort_validator(raw)
                if anchor is None:
                    return  # 同话题的关节指令不能充当夹爪初始锚点。
                stamp = header_ns(raw)
                if not -10_000_000 <= wall_ns-stamp <= 500_000_000:
                    raise ValueError('初始夹爪指令过期或晚于主机时间')
                self.observations[topic] = {'count': 1, 'last_header_ns': stamp,
                                             'anchor': anchor, 'received_monotonic_ns': monotonic_ns}
                return
            if topic in self.frame_validators and self.frame_validators[topic](raw) is None:
                return
            stamp = header_ns(raw)
            max_age = 100_000_000 if topic.startswith('/piper_vector/') or topic in self.frame_validators else 500_000_000
            if not -10_000_000 <= wall_ns - stamp <= max_age:
                raise ValueError('来源 Header 已过期或晚于主机时间')
            if self.vector_validator and topic.startswith('/piper_vector/'):
                self.vector_validator(raw)
            if stamp <= previous.get('last_header_ns', 0):
                raise ValueError('来源 Header 未前进')
        except ValueError as error:
            self.observations[topic] = {'count': 0, 'error': str(error)}
            if topic in self.camera_sync.buffers:
                self.camera_sync.input_errors += 1
                self.camera_sync.recent.clear()
            return
        self.observations[topic] = {
            'count': previous.get('count', 0) + 1,
            'first_header_ns': previous.get('first_header_ns', stamp),
            'last_header_ns': stamp, 'received_monotonic_ns': monotonic_ns}
        self.camera_sync.observe(topic, stamp)

    def ready(self, bag_dir, *, wall_ns=None, monotonic_ns=None):
        wall_ns = time.time_ns() if wall_ns is None else wall_ns
        monotonic_ns = time.monotonic_ns() if monotonic_ns is None else monotonic_ns
        pending = []
        for topic in self.topics:
            row = self.observations.get(topic, {})
            if topic in self.effort_topics:
                if not row.get('count'):
                    pending.append(topic + '：等待初始有效夹爪力矩指令')
                continue  # 初始设定只要求已记录；静止主臂无需持续重发。
            limit = 100_000_000 if topic.startswith('/piper_vector/') or topic in self.frame_validators else 500_000_000
            if (row.get('count', 0) < 2 or
                    not 0 <= monotonic_ns - row.get('received_monotonic_ns', 0) <= limit or
                    not -10_000_000 <= wall_ns - row.get('last_header_ns', 0) <= limit):
                pending.append(topic + '：' + row.get('error', '等待连续新鲜数据'))
        # rosbag uses a write cache. Check actual committed rows as well as
        # fresh live sources, without demanding the whole cache be flushed.
        missing = set(self.topics) - self.persisted.keys()
        if missing:
            for path in sorted(bag_dir.glob('*.db3')):
                try:
                    with closing(sqlite3.connect(path.resolve().as_uri() + '?mode=ro', uri=True,
                                                 timeout=0.02)) as db:
                        topic_ids = dict(db.execute('SELECT name,id FROM topics'))
                        for topic in sorted(missing):
                            if topic not in topic_ids:
                                continue
                            if topic in self.effort_topics:
                                for received, raw in db.execute('SELECT timestamp,data FROM messages WHERE topic_id=? ORDER BY timestamp',
                                                               (topic_ids[topic],)):
                                    try:
                                        anchor = self.effort_validator(raw)
                                    except ValueError:
                                        continue
                                    if anchor is not None:
                                        self.persisted[topic] = {'header_ns': header_ns(raw),
                                                                  'receive_ns': received, 'anchor': anchor}
                                        break
                                continue
                            if topic in self.frame_validators:
                                rows=[]
                                for received,raw in db.execute('SELECT timestamp,data FROM messages WHERE topic_id=? ORDER BY timestamp',
                                                               (topic_ids[topic],)):
                                    try:
                                        if self.frame_validators[topic](raw) is None:continue
                                        header_ns(raw)
                                    except ValueError:
                                        continue
                                    rows.append((received,raw))
                                    if len(rows)==2:break
                            else:
                                rows = db.execute(
                                    'SELECT timestamp,substr(data,1,12) FROM messages '
                                    'WHERE topic_id=? ORDER BY timestamp LIMIT 2', (topic_ids[topic],)).fetchall()
                            if len(rows) != 2:
                                continue
                            stamps = [header_ns(raw) for _, raw in rows]
                            if stamps[1] <= stamps[0]:
                                continue
                            self.persisted[topic] = {
                                'first_header_ns': stamps[0], 'second_header_ns': stamps[1],
                                'first_receive_ns': rows[0][0], 'second_receive_ns': rows[1][0]}
                except (sqlite3.Error, ValueError):
                    continue
            missing = set(self.topics) - self.persisted.keys()
        pending.extend(topic + '：等待首批数据落盘' for topic in sorted(missing))
        self.camera_sync.advance(wall_ns)
        if not self.camera_sync.ready():
            pending.append('RGB 同步未就绪：' + (self.camera_sync.last_reason or
                           f'等待连续 {self.camera_sync.startup_samples / 10:g} 秒合格图像组'))
        self.last_error = '；'.join(pending)
        return not pending

    def evidence(self):
        return {'policy': 'live_fresh_sources_and_committed_preroll_v1',
                'live_sources': self.observations, 'recorded_sources': self.persisted,
                'master_freshness_required': False, 'camera_sync': self.camera_sync.summary(),
                'gripper_feedback_topics':list(self.frame_validators),
                'initial_gripper_commands': {topic: self.persisted.get(topic) for topic in self.effort_topics}}
