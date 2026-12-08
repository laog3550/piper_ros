"""验证启动门禁拒绝空发布者、旧帧、重复时间戳和未落盘来源。"""
import sqlite3
import struct
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).parent))
from startup_readiness import StartupReadiness

BASE = 1_800_000_000_000_000_000
IMAGE = '/camera_top/D455/color/image_raw'
VECTOR = '/piper_vector/left/slave_feedback'


def cdr(stamp):
    return b'\x00\x01\x00\x00' + struct.pack('<iI', *divmod(stamp, 10**9))


def bag(tmp_path, rows):
    directory = tmp_path / 'bag'
    directory.mkdir(exist_ok=True)
    with sqlite3.connect(directory / 'bag_0.db3') as db:
        db.execute('CREATE TABLE IF NOT EXISTS topics(id INTEGER PRIMARY KEY,name TEXT)')
        db.execute('CREATE TABLE IF NOT EXISTS messages(timestamp INTEGER,topic_id INTEGER,data BLOB)')
        db.executemany('INSERT OR IGNORE INTO topics VALUES(?,?)', [(1, IMAGE), (2, VECTOR)])
        db.executemany('INSERT INTO messages VALUES(?,?,?)', rows)
    return directory


def feed(monitor):
    for topic in monitor.topics:
        for i in (0, 1):
            monitor.observe(topic, cdr(BASE + i * 20_000_000),
                            wall_ns=BASE + 20_000_000, monotonic_ns=100 + i)


def test_fresh_live_messages_are_insufficient_without_committed_bag(tmp_path):
    monitor = StartupReadiness([IMAGE, VECTOR]);feed(monitor)
    directory = bag(tmp_path, [])
    assert not monitor.ready(directory, wall_ns=BASE + 30_000_000, monotonic_ns=110)
    assert '落盘' in monitor.last_error
    bag(tmp_path, [(BASE+i*20_000_000, tid, cdr(BASE+i*20_000_000)) for tid in (1,2) for i in (0,1)])
    assert monitor.ready(directory, wall_ns=BASE + 30_000_000, monotonic_ns=110)
    assert not monitor.evidence()['master_freshness_required']
    assert len(monitor.persisted) == 2


def test_initial_effort_requires_recorded_command_but_not_continuous_resending(tmp_path):
    topic='/piper_direct/left/master_target'
    def validate(raw):
        if raw[-1]==2:raise ValueError('失能')
        return {'effort_nm':1.} if raw[-1]==1 else None
    monitor=StartupReadiness([IMAGE,topic],effort_topics=[topic],effort_validator=validate)
    for i in (0,1):monitor.observe(IMAGE,cdr(BASE+i*20_000_000),wall_ns=BASE+20_000_000,monotonic_ns=100+i)
    directory=bag(tmp_path,[(BASE+i*20_000_000,1,cdr(BASE+i*20_000_000)) for i in (0,1)])
    monitor.observe(topic,cdr(BASE)+b'\x00',wall_ns=BASE,monotonic_ns=100)
    assert not monitor.ready(directory,wall_ns=BASE+30_000_000,monotonic_ns=110)
    monitor.observe(topic,cdr(BASE)+b'\x01',wall_ns=BASE,monotonic_ns=100)
    assert not monitor.ready(directory,wall_ns=BASE+30_000_000,monotonic_ns=110)
    with sqlite3.connect(directory/'bag_0.db3') as db:
        db.execute('INSERT INTO topics VALUES(3,?)',(topic,))
        db.execute('INSERT INTO messages VALUES(?,?,?)',(BASE,3,cdr(BASE)+b'\x01'))
    assert monitor.ready(directory,wall_ns=BASE+30_000_000,monotonic_ns=110)
    for i in (0,1):monitor.observe(IMAGE,cdr(BASE+2_000_000_000+i*20_000_000),wall_ns=BASE+2_020_000_000,monotonic_ns=2_000_000_000+i)
    assert monitor.ready(directory,wall_ns=BASE+2_030_000_000,monotonic_ns=2_000_000_010)
    monitor.observe(topic,cdr(BASE+2_030_000_000)+b'\x02',wall_ns=BASE+2_030_000_000,monotonic_ns=2_000_000_010)
    assert not monitor.ready(directory,wall_ns=BASE+2_030_000_000,monotonic_ns=2_000_000_010)


def test_committed_rows_do_not_hide_stopped_or_old_live_sources(tmp_path):
    monitor = StartupReadiness([IMAGE]);feed(monitor)
    directory = bag(tmp_path, [(BASE+i*20_000_000, 1, cdr(BASE+i*20_000_000)) for i in (0,1)])
    assert not monitor.ready(directory, wall_ns=BASE + 2_000_000_000, monotonic_ns=2_000_000_000)
    monitor.observe(IMAGE, cdr(BASE), wall_ns=BASE + 2_000_000_000, monotonic_ns=2_000_000_001)
    assert monitor.observations[IMAGE]['count'] == 0
    assert not monitor.ready(directory, wall_ns=BASE + 2_000_000_000, monotonic_ns=2_000_000_002)


def test_actual_feedback_requires_two_healthy_recorded_gripper_frames_without_master(tmp_path):
    topic='/piper_direct/left/slave_feedback'
    def validate(raw):
        if raw[-1]==2:raise ValueError('失能反馈')
        return True if raw[-1]==1 else None
    monitor=StartupReadiness([topic],frame_validators={topic:validate})
    directory=bag(tmp_path,[])
    with sqlite3.connect(directory/'bag_0.db3') as db:
        db.execute('INSERT INTO topics VALUES(3,?)',(topic,))
        # 同话题其他 CAN 帧及失能夹爪反馈不能满足落盘检查。
        for i,kind in enumerate((0,0,2,1)):
            db.execute('INSERT INTO messages VALUES(?,?,?)',(BASE+i*1_000_000,3,cdr(BASE+i*1_000_000)+bytes((kind,))))
    for i in range(2):monitor.observe(topic,cdr(BASE+i*5_000_000)+b'\x01',wall_ns=BASE+5_000_000,monotonic_ns=100+i)
    assert not monitor.ready(directory,wall_ns=BASE+10_000_000,monotonic_ns=110)
    with sqlite3.connect(directory/'bag_0.db3') as db:
        db.execute('INSERT INTO messages VALUES(?,?,?)',(BASE+5_000_000,3,cdr(BASE+5_000_000)+b'\x01'))
    assert monitor.ready(directory,wall_ns=BASE+10_000_000,monotonic_ns=110)
    assert monitor.evidence()['initial_gripper_commands']=={}
    assert not monitor.ready(directory,wall_ns=BASE+200_000_000,monotonic_ns=200_000_000)
    monitor.observe(topic,cdr(BASE+200_000_000)+b'\x02',wall_ns=BASE+200_000_000,monotonic_ns=200_000_000)
    assert monitor.observations[topic]['count']==0


def test_repeated_or_invalid_feedback_cannot_establish_readiness():
    monitor = StartupReadiness([VECTOR]);feed(monitor)
    monitor.observe(VECTOR, cdr(BASE + 20_000_000), wall_ns=BASE + 30_000_000, monotonic_ns=110)
    assert monitor.observations[VECTOR]['count'] == 0
    def invalid(_):
        raise ValueError('反馈无效')
    monitor = StartupReadiness([VECTOR], invalid);feed(monitor)
    assert monitor.observations[VECTOR]['count'] == 0
    assert monitor.observations[VECTOR]['error'] == '反馈无效'


def test_fresh_individual_cameras_do_not_bypass_rgb_sync_gate(tmp_path):
    left = '/camera_wrist_left/color/image_raw'
    monitor = StartupReadiness([IMAGE, left], camera_topics=[IMAGE, left],
                               camera_sync_startup_sec=.5)
    monitor.persisted = {IMAGE: {}, left: {}}
    for i in range(30):
        now = BASE + i * 100_000_000
        monitor.observe(IMAGE, cdr(now - 90_000_000), wall_ns=now, monotonic_ns=now)
        monitor.observe(left, cdr(now - 40_000_000), wall_ns=now, monotonic_ns=now)
        assert not monitor.ready(tmp_path, wall_ns=now, monotonic_ns=now)
    assert 'RGB 同步未就绪' in monitor.last_error
    for i in range(30, 50):
        now = BASE + i * 100_000_000
        for topic in (IMAGE, left):
            monitor.observe(topic, cdr(now - 10_000_000), wall_ns=now, monotonic_ns=now)
        ready = monitor.ready(tmp_path, wall_ns=now, monotonic_ns=now)
    assert ready
