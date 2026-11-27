"""验证异步推理覆盖旧结果、过期丢弃、按序交接和错误传播。"""
import time
import unittest
from dataclasses import replace
from pi05_async_inference import AsyncChunkPipeline,PendingChunk,fresh_for_handoff


def pending(value,*,finished_ns=None,oldest_ns=None):
    now=time.time_ns()
    return PendingChunk(prediction=value,observation={},observation_path='',
        captured={'oldest_source_timestamp_ns':now-10_000_000 if oldest_ns is None else oldest_ns},
        frame_sequence=int(value),inference_started_ns=now-2_000_000,
        inference_finished_ns=now-1_000_000 if finished_ns is None else finished_ns,inference_ms=1.)


class AsyncPipelineTests(unittest.TestCase):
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
