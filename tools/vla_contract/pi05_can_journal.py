"""有界 CAN JSONL 后台日志；控制线程只入队，丢失证据时明确报错。"""
import json
import os
from pathlib import Path
import queue
import threading
import time


class CanFrameJournal:
    def __init__(self, path, capacity=8192):
        if type(capacity) is not int or capacity <= 0:
            raise ValueError('CAN 日志队列容量须为正整数')
        self.path = Path(path)
        self.stream = self.path.open('x')
        self.queue = queue.Queue(maxsize=capacity)
        self.closed = threading.Event()
        self.error = None
        self.submitted = self.written = self.durable = self.failed_events = self.high_water = 0
        self.thread = threading.Thread(target=self._write, name='pi05-can-log-'+self.path.parent.name, daemon=True)
        try:self.thread.start()
        except BaseException:
            self.stream.close()
            raise

    def check(self):
        if self.closed.is_set() or self.error:
            raise RuntimeError('CAN 日志不可写：'+str(self.error or '已关闭'))

    def append(self, row):
        self.check()
        try:
            self.queue.put_nowait(row)
        except queue.Full as exc:
            self.failed_events += 1
            self.error = 'CAN 日志队列已满，拒绝继续无记录运动'
            raise RuntimeError(self.error) from exc
        self.submitted += 1
        self.high_water = max(self.high_water, 1, self.queue.qsize())

    def _write(self):
        flushed = synced = time.monotonic()
        try:
            while True:
                try:
                    row = self.queue.get(timeout=.05)
                except queue.Empty:
                    if self.closed.is_set():
                        break
                    row = None
                if row is not None:
                    # 合并短时间内的帧，避免每次recv释放GIL时都唤醒两个JSON编码线程。
                    # 只等待后台日志线程，接收/控制线程仍然立即入队。
                    self.closed.wait(.005)
                    batch = [row]
                    for _ in range(255):
                        try:
                            batch.append(self.queue.get_nowait())
                        except queue.Empty:
                            break
                    content = ''.join(json.dumps(value, ensure_ascii=False, separators=(',', ':'),
                                                 allow_nan=False)+'\n' for value in batch)
                    self.stream.write(content)
                    self.written += len(batch)
                now = time.monotonic()
                if now-flushed >= .2:
                    self.stream.flush()
                    flushed = now
                if now-synced >= 1.:
                    self.stream.flush()
                    os.fsync(self.stream.fileno())
                    self.durable = self.written
                    synced = now
            self.stream.flush()
            os.fsync(self.stream.fileno())
            self.durable = self.written
        except BaseException as exc:
            self.error = self.error or f'{type(exc).__name__}: {exc}'
        finally:
            try:
                self.stream.close()
            except BaseException as exc:
                self.error = self.error or f'{type(exc).__name__}: {exc}'

    def close(self, timeout=1.):
        self.closed.set()
        self.thread.join(timeout=timeout)
        return {'path': str(self.path), 'submitted_events': self.submitted,
                'written_events': self.written, 'durable_events': self.durable,
                'failed_events': self.failed_events, 'queue_capacity': self.queue.maxsize,
                'queue_high_water': self.high_water, 'writer_finished': not self.thread.is_alive(),
                'error': self.error,
                '说明': 'CAN JSON 编码、写入、每0.2秒flush及每1秒fsync均在后台；强制终止可能丢失末尾缓冲。'}
