"""验证异步推理覆盖旧结果、过期丢弃、按序交接和错误传播。"""
import time
import threading
import unittest
from dataclasses import replace
from pi05_async_inference import AsyncChunkPipeline,PendingChunk,PendingSlot,StaleHandoff,fresh_for_handoff,wait_for_acceptance


class AcceptanceClock:
    def __init__(self,resume_delay=.001):
        self.now=0.
        self.resume_delay=resume_delay

    def monotonic(self):return self.now

    def sleep(self,seconds):self.now+=max(seconds,self.resume_delay)


class AcceptanceWaitTests(unittest.TestCase):
    def test_confirmed_request_survives_waiter_resuming_after_deadline(self):
        # 确认在期限内完成，但等待线程恢复时已经跨过 200 ms。
        clock=AcceptanceClock(resume_delay=.25)
        self.assertTrue(wait_for_acceptance(560,
            read_accepted=lambda:560 if clock.now>=.018 else 559,
            should_stop=lambda:False,clock=clock))
        self.assertEqual(clock.now,.25)

    def test_missing_confirmation_still_times_out_with_sequence_evidence(self):
        clock=AcceptanceClock()
        with self.assertRaisesRegex(RuntimeError,'请求序号=560，最后确认序号=559，等待=200.0 ms'):
            wait_for_acceptance(560,read_accepted=lambda:559,should_stop=lambda:False,clock=clock)
        self.assertAlmostEqual(clock.now,.2)

    def test_controller_exit_is_not_reported_as_successful_acceptance(self):
        clock=AcceptanceClock()
        self.assertFalse(wait_for_acceptance(560,read_accepted=lambda:559,
            should_stop=lambda:True,clock=clock))
        self.assertEqual(clock.now,0.)

    def test_final_confirmation_is_counted_when_motion_deadline_also_passes(self):
        clock=AcceptanceClock(resume_delay=.25)
        self.assertTrue(wait_for_acceptance(560,read_accepted=lambda:560 if clock.now>=.018 else 559,
            should_stop=lambda:clock.now>=.2,clock=clock))

    def test_motion_deadline_during_unconfirmed_request_is_not_an_acceptance(self):
        clock=AcceptanceClock(resume_delay=.25)
        self.assertFalse(wait_for_acceptance(560,read_accepted=lambda:559,
            should_stop=lambda:clock.now>=.2,clock=clock))

    def test_missing_confirmation_after_waiter_stall_still_stops(self):
        clock=AcceptanceClock(resume_delay=.25)
        with self.assertRaisesRegex(RuntimeError,'最后确认序号=None，等待=250.0 ms'):
            wait_for_acceptance(560,read_accepted=lambda:None,should_stop=lambda:False,clock=clock)

    def test_matching_stale_rejection_is_distinct_from_acceptance(self):
        with self.assertRaises(StaleHandoff) as raised:
            wait_for_acceptance(224,read_accepted=lambda:223,should_stop=lambda:False,
                read_rejected=lambda:{'sequence':224,'recoverable':True,'reason':'动作块过期'})
        self.assertEqual(raised.exception.sequence,224)

    def test_old_rejection_cannot_skip_an_unconfirmed_new_request(self):
        clock=AcceptanceClock()
        with self.assertRaisesRegex(RuntimeError,'确认超时'):
            wait_for_acceptance(225,read_accepted=lambda:223,should_stop=lambda:False,clock=clock,
                read_rejected=lambda:{'sequence':224,'recoverable':True,'reason':'动作块过期'})


def pending(value,*,finished_ns=None,oldest_ns=None):
    now=time.time_ns()
    return PendingChunk(prediction=value,observation={},observation_path='',
        captured={'oldest_source_timestamp_ns':now-10_000_000 if oldest_ns is None else oldest_ns},
        frame_sequence=int(value),inference_started_ns=now-2_000_000,
        inference_finished_ns=now-1_000_000 if finished_ns is None else finished_ns,inference_ms=1.)


class AsyncPipelineTests(unittest.TestCase):
    def test_overwritten_pending_results_are_counted_without_becoming_a_queue(self):
        slot=PendingSlot();finished=threading.Event();values=iter(range(3))
        def observe(stop):
            value=next(values,None)
            if value is None:
                finished.set();stop.wait(1.)
            return value
        pipeline=AsyncChunkPipeline(next_observation=observe,infer=pending,publish=lambda *_:None,
            wait_accepted=lambda _:True,should_stop=lambda:True,slot=slot)
        pipeline.start()
        try:self.assertTrue(finished.wait(1.))
        finally:pipeline.stop()
        self.assertEqual(pipeline.statistics(),{'inference_calls':3,'overwritten_pending_chunks':2,
            'dropped_stale_chunks':0,'rejected_stale_chunks':0})
        self.assertEqual(slot.take().frame_sequence,2)
        self.assertIsNone(slot.take())

    def test_drop_during_file_write_reuses_unpublished_sequence(self):
        published=[];waited=[]
        class Slot:
            def take(self):return pending(len(published))
        def publish(chunk,sequence):
            published.append(sequence)
            return len(published)>1
        def wait(sequence):waited.append(sequence);return True
        pipeline=AsyncChunkPipeline(next_observation=lambda stop:None,infer=lambda obs:None,
            publish=publish,wait_accepted=wait,should_stop=lambda:bool(waited),slot=Slot())
        self.assertEqual(pipeline.handoff(),1)
        self.assertEqual(published,[0,0])
        self.assertEqual(waited,[0])
        self.assertEqual(pipeline.dropped_stale_chunks,1)

    def test_rejected_published_chunk_advances_sequence_without_counting_as_accepted(self):
        published=[];waited=[]
        class Slot:
            def take(self):return pending(len(published))
        def publish(chunk,sequence):published.append(sequence)
        def wait(sequence):
            waited.append(sequence)
            if sequence==0:raise StaleHandoff(sequence,'动作块过期')
            return True
        pipeline=AsyncChunkPipeline(next_observation=lambda stop:None,infer=lambda obs:None,
            publish=publish,wait_accepted=wait,should_stop=lambda:len(waited)==2,slot=Slot())
        self.assertEqual(pipeline.handoff(),1)
        self.assertEqual(published,[0,1])
        self.assertEqual(pipeline.rejected_stale_chunks,1)
        self.assertEqual(pipeline.dropped_stale_chunks,1)

    def test_handoff_keeps_sequence_contiguous_and_prefers_newest_pending(self):
        published=[];counter=iter(range(10**6));start=time.monotonic()
        def next_observation(stop):
            if stop.is_set():return None
            time.sleep(.001);return next(counter)
        def infer(value):
            time.sleep(.002);return pending(value)
        def publish(chunk,sequence):published.append((sequence,chunk.prediction))
        def wait_accepted(sequence):
            time.sleep(.02);return True
        def should_stop():return time.monotonic()-start>.12
        pipeline=AsyncChunkPipeline(next_observation=next_observation,infer=infer,publish=publish,
            wait_accepted=wait_accepted,should_stop=should_stop)
        pipeline.start()
        try:handed_off=pipeline.handoff()
        finally:pipeline.stop()
        self.assertEqual(handed_off,len(published))
        self.assertEqual([row[0] for row in published],list(range(len(published))))
        values=[row[1] for row in published]
        self.assertEqual(values,sorted(values))
        self.assertGreater(len(published),2)
        self.assertGreater(pipeline.inference_calls,len(published))

    def test_stale_pending_is_dropped_without_publishing(self):
        published=[];counter=iter(range(10**6));start=time.monotonic()
        def next_observation(stop):
            if stop.is_set():return None
            time.sleep(.001);return next(counter)
        def infer(value):
            now=time.time_ns()
            return pending(value,finished_ns=now-500_000_000,oldest_ns=now-500_000_000)
        def should_stop():return time.monotonic()-start>.05
        pipeline=AsyncChunkPipeline(next_observation=next_observation,infer=infer,
            publish=lambda chunk,sequence:published.append((chunk,sequence)),
            wait_accepted=lambda sequence:True,should_stop=should_stop)
        pipeline.start()
        try:pipeline.handoff()
        finally:pipeline.stop()
        self.assertFalse(published)
        self.assertGreater(pipeline.dropped_stale_chunks,0)

    def test_inference_error_is_raised_by_handoff(self):
        def next_observation(stop):
            if stop.is_set():return None
            time.sleep(.001);return 1
        def infer(value):raise ValueError('推理失败')
        pipeline=AsyncChunkPipeline(next_observation=next_observation,infer=infer,
            publish=lambda chunk,sequence:None,wait_accepted=lambda sequence:True,
            should_stop=lambda:False)
        pipeline.start()
        try:
            with self.assertRaisesRegex(ValueError,'推理失败'):pipeline.handoff()
        finally:pipeline.stop()

    def test_freshness_uses_source_and_output_windows(self):
        now=time.time_ns()
        self.assertTrue(fresh_for_handoff(pending(1,finished_ns=now-100_000_000,
                                                  oldest_ns=now-300_000_000),now))
        self.assertFalse(fresh_for_handoff(pending(1,finished_ns=now-110_000_000,
                                                   oldest_ns=now-100_000_000),now))
        self.assertFalse(fresh_for_handoff(pending(1,finished_ns=now-10_000_000,
                                                   oldest_ns=now-360_000_000),now))

    def test_monotonic_fields_override_stale_wall_clock(self):
        now_wall=time.time_ns();now_monotonic=time.monotonic_ns()
        stale=now_wall-900_000_000
        chunk=replace(pending(1,finished_ns=stale,oldest_ns=stale),
            captured={'oldest_source_timestamp_ns':stale,
                      'oldest_source_monotonic_ns':now_monotonic-10_000_000},
            inference_finished_monotonic_ns=now_monotonic-10_000_000)
        self.assertTrue(fresh_for_handoff(chunk,now_wall,now_monotonic_ns=now_monotonic))


if __name__=='__main__':unittest.main()
