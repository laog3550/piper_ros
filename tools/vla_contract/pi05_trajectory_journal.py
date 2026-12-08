"""异步保存完整控制周期，控制线程不等待磁盘 flush 或 fsync。"""
import json
import os
from pathlib import Path
import queue
import threading
import time


class TrajectoryJournal:
    def __init__(self, path, capacity=1024):
        self.path = Path(path)
        self.stream = self.path.open('x')
        self.queue = queue.Queue(maxsize=capacity)
        self.error = None; self.submitted = 0; self.written = 0; self.durable = 0
        self.closed = False
        self.thread = threading.Thread(target=self._write, name='pi05_trajectory_writer', daemon=True)
        self.thread.start()

    def _write(self):
        flushed = time.monotonic(); synced = flushed
        try:
            while True:
                try: row = self.queue.get(timeout=.1)
                except queue.Empty:
                    if self.closed: break
                    row = False
                if row is None: break
                if row is not False:
                    self.stream.write(json.dumps(row, ensure_ascii=False, separators=(',', ':'), allow_nan=False)+'\n')
                    self.written += 1
                now = time.monotonic()
                if now - flushed >= .2:
                    self.stream.flush(); flushed = now
                if now - synced >= 1.:
                    self.stream.flush(); os.fsync(self.stream.fileno())
                    self.durable = self.written; synced = now
            self.stream.flush(); os.fsync(self.stream.fileno()); self.durable = self.written
        except BaseException as exc:
            self.error = f'{type(exc).__name__}: {exc}'
        finally:
            self.stream.close()

    def append(self, row):
        if self.closed or self.error:
            raise RuntimeError('增量轨迹不可写：'+str(self.error or '已关闭'))
        try: self.queue.put_nowait(row)
        except queue.Full as exc:
            raise RuntimeError('增量轨迹写入落后，拒绝继续无记录运动') from exc
        self.submitted += 1

    def close(self):
        if not self.closed:
            self.closed = True
            try: self.queue.put(None, timeout=.05)
            except queue.Full: pass
            self.thread.join(timeout=1.)
        return {'path': str(self.path), 'submitted_cycles': self.submitted,
                'written_cycles': self.written, 'durable_cycles': self.durable,
                'writer_finished': not self.thread.is_alive(), 'error': self.error,
                '说明': '后台线程每0.2秒flush、每1秒fsync；强制杀死时可能缺少末尾缓冲，不能把残留行数当作完整运动周期数。'}


def read_journal(path):
    """允许强制终止遗留的最后一条不完整行，不忽略中途损坏。"""
    rows = []; truncated_tail = False
    with Path(path).open('rb') as stream:
        for line in stream:
            if not line.endswith(b'\n'):
                truncated_tail = True; break
            rows.append(json.loads(line))
    return rows, truncated_tail
