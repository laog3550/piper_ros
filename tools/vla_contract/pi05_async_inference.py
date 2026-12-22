"""异步推理与动作块交接的纯调度逻辑；不读取硬件、文件或策略。

推理线程持续消费最新观测并覆盖待交接结果；交接线程只在执行器确认接收或
明确拒绝已过期块后提交下一块。这样推理不会等待控制器确认，控制器也能始终拿到最新的
新鲜动作块。旧结果被覆盖时不计入待提交队列，避免过期动作块追尾。
"""
from dataclasses import dataclass
import threading
import time

DEFAULT_SOURCE_AGE_LIMIT_NS=350_000_000
DEFAULT_OUTPUT_AGE_LIMIT_NS=100_000_000


class StaleHandoff(RuntimeError):
    """执行器只拒绝了过期块；交接者须提交下一序号的新结果。"""
    def __init__(self,sequence,reason):
        super().__init__(reason)
        self.sequence=sequence


def wait_for_acceptance(sequence,*,read_accepted,should_stop,clock=time,
                        timeout_seconds=.2,poll_seconds=.001,read_rejected=None):
    """到达等待期限后仍复核确认，避免线程恢复较晚时漏掉已落盘的确认。"""
    started=clock.monotonic()
    deadline=started+timeout_seconds
    def check_rejected():
        rejected=None if read_rejected is None else read_rejected()
        if rejected and rejected.get('sequence')==sequence and rejected.get('recoverable') is True:
            raise StaleHandoff(sequence,rejected['reason'])
    while clock.monotonic()<deadline:
        accepted=read_accepted()
        if accepted==sequence:return True
        check_rejected()
        if should_stop():return False
        clock.sleep(min(poll_seconds,max(0.,deadline-clock.monotonic())))
    # 不能仅凭等待线程超过期限就判定执行器没有确认。
    accepted=read_accepted()
    if accepted==sequence:return True
    check_rejected()
    if should_stop():return False
    elapsed_ms=(clock.monotonic()-started)*1000
    raise RuntimeError(f'动作交接确认超时（请求序号={sequence}，最后确认序号={accepted}，'
                       f'等待={elapsed_ms:.1f} ms）')


@dataclass(frozen=True)
class PendingChunk:
    """一次推理的完整结果；交接线程据此生成动作文件和请求。"""
    prediction: object
    observation: object
    observation_path: str
    captured: dict
    frame_sequence: int
    inference_started_ns: int
    inference_finished_ns: int
    inference_ms: float
    inference_finished_monotonic_ns: int=0


def fresh_for_handoff(pending,now_ns,*,source_age_limit_ns=DEFAULT_SOURCE_AGE_LIMIT_NS,
                      output_age_limit_ns=DEFAULT_OUTPUT_AGE_LIMIT_NS,now_monotonic_ns=None):
    """观测年龄和推理完成年龄都满足执行器交接窗口时，动作块才允许提交。"""
    oldest_monotonic=pending.captured.get('oldest_source_monotonic_ns')
    if oldest_monotonic is not None and now_monotonic_ns is not None:
        source_age=now_monotonic_ns-oldest_monotonic
    else:
        source_age=now_ns-pending.captured['oldest_source_timestamp_ns']
    if pending.inference_finished_monotonic_ns and now_monotonic_ns is not None:
        output_age=now_monotonic_ns-pending.inference_finished_monotonic_ns
    else:
        output_age=now_ns-pending.inference_finished_ns
    return 0<=source_age<=source_age_limit_ns and 0<=output_age<=output_age_limit_ns


class PendingSlot:
    """只保留最新一份推理结果；推理线程写入会覆盖尚未交接的旧结果。"""
    def __init__(self):
        self._lock=threading.Lock()
        self._value=None

    def put(self,value):
        with self._lock:
            overwritten=self._value is not None
            self._value=value
            return overwritten

    def take(self):
        with self._lock:
            value,self._value=self._value,None
            return value


class AsyncChunkPipeline:
    """推理生产者与按序交接者的组合；两个线程通过最新结果槽解耦。"""
    def __init__(self,*,next_observation,infer,publish,wait_accepted,should_stop,
                 clock=time,slot=None,source_age_limit_ns=DEFAULT_SOURCE_AGE_LIMIT_NS,
                 output_age_limit_ns=DEFAULT_OUTPUT_AGE_LIMIT_NS,poll_seconds=.001,
                 prefetch_validator=None):
        if not callable(next_observation) or not callable(infer) or not callable(publish):
            raise ValueError('异步推理回调必须可调用')
        if not callable(wait_accepted) or not callable(should_stop):
            raise ValueError('异步推理确认回调必须可调用')
        self._next_observation=next_observation
        self._infer=infer
        self._publish=publish
        self._wait_accepted=wait_accepted
        self._should_stop=should_stop
        self._clock=clock
        self._slot=slot if slot is not None else PendingSlot()
        self._source_age_limit_ns=source_age_limit_ns
        self._output_age_limit_ns=output_age_limit_ns
        self._poll_seconds=poll_seconds
        self.stop_event=threading.Event()
        self._thread=None
        self._reader=None
        self._validator=prefetch_validator
        self._observations=PendingSlot()
        self.skipped_observations=0
        self._error=None
        self._stats_lock=threading.Lock()
        self.inference_calls=0
        self.overwritten_pending_chunks=0
        self.dropped_stale_chunks=0
        self.rejected_stale_chunks=0

    @property
    def error(self):
        return self._error

    def statistics(self):
        with self._stats_lock:
            result={key:getattr(self,key) for key in ('inference_calls','overwritten_pending_chunks',
                    'dropped_stale_chunks','rejected_stale_chunks')}
            if self._validator is not None:
                result['skipped_observations']=self.skipped_observations
            return result

    def start(self):
        if self._thread is not None:raise RuntimeError('异步推理已经启动')
        if self._validator is not None:
            self._reader=threading.Thread(target=self._prefetch,name='pi05-observation',daemon=True)
            self._reader.start()
        self._thread=threading.Thread(target=self._produce,name='pi05-async-inference',daemon=True)
        self._thread.start()

    def stop(self,timeout=2.):
        self.stop_event.set()
        if self._thread is not None:self._thread.join(timeout=timeout)
        if self._reader is not None:self._reader.join(timeout=timeout)

    def stopped(self):
        return self.stop_event.is_set() and all(
            thread is None or not thread.is_alive() for thread in (self._reader,self._thread))

    def _prefetch(self):
        # 在推理期间校验、解包下一帧。永远只缓存一帧，不回放积压输入。
        try:
            while not self.stop_event.is_set():
                item=self._next_observation(self.stop_event)
                if item is None:
                    self.stop_event.wait(self._poll_seconds)
                elif self._observations.put(item):
                    with self._stats_lock:self.skipped_observations+=1
        except BaseException as error:
            self._error=error
            self.stop_event.set()

    def _produce(self):
        try:
            while not self.stop_event.is_set():
                if self._validator is None:
                    observation=self._next_observation(self.stop_event)
                else:
                    observation=self._observations.take()
                    if observation is not None and not self._validator(observation):
                        with self._stats_lock:self.skipped_observations+=1
                        continue
                if observation is None:
                    if not self.stop_event.is_set():self._clock.sleep(self._poll_seconds)
                    continue
                if self.stop_event.is_set():break
                pending=self._infer(observation)
                if self.stop_event.is_set():break
                overwritten=self._slot.put(pending)
                with self._stats_lock:
                    self.inference_calls+=1
                    self.overwritten_pending_chunks+=int(bool(overwritten))
        except BaseException as error:
            self._error=error
            self.stop_event.set()

    def _raise_if_failed(self):
        if self._error is not None:raise self._error

    def handoff(self):
        sequence=0;handed_off=0
        while not self._should_stop():
            self._raise_if_failed()
            pending=self._slot.take()
            if pending is None:
                self._clock.sleep(self._poll_seconds)
                continue
            monotonic=getattr(self._clock,'monotonic_ns',None)
            if not fresh_for_handoff(pending,self._clock.time_ns(),
                                     source_age_limit_ns=self._source_age_limit_ns,
                                     output_age_limit_ns=self._output_age_limit_ns,
                                     now_monotonic_ns=None if monotonic is None else monotonic()):
                with self._stats_lock:self.dropped_stale_chunks+=1
                continue
            if self._should_stop():break
            if self._publish(pending,sequence) is False:
                with self._stats_lock:self.dropped_stale_chunks+=1
                continue
            try:accepted=self._wait_accepted(sequence)
            except StaleHandoff as error:
                if error.sequence!=sequence:raise
                with self._stats_lock:
                    self.dropped_stale_chunks+=1
                    self.rejected_stale_chunks+=1
                sequence+=1
                continue
            if not accepted:
                if self._should_stop():break
                raise RuntimeError('动作交接确认超时')
            sequence+=1
            handed_off+=1
        return handed_off
