"""记录控制阶段与未完成周期的单调时钟耗时，不在控制线程写盘。"""


class ControlTiming:
    def __init__(self, clock):
        self.clock = clock
        self.active = None
        self.phase_started = None
        self.cycle_started = None
        self.cycle = {}
        self.stats = {}
        self.max_cycle_ms = 0.

    def mark(self, phase):
        now = self.clock.monotonic()
        if self.active is not None:
            elapsed = (now-self.phase_started)*1000
            stat = self.stats.setdefault(self.active, {'count': 0, 'total_ms': 0., 'max_ms': 0.})
            stat['count'] += 1
            stat['total_ms'] += elapsed
            stat['max_ms'] = max(stat['max_ms'], elapsed)
            if self.cycle_started is not None:
                self.cycle[self.active] = self.cycle.get(self.active, 0.)+elapsed
        self.active, self.phase_started = phase, now

    def begin_cycle(self):
        self.mark(None)
        now = self.clock.monotonic()
        if self.cycle_started is not None:
            self.max_cycle_ms = max(self.max_cycle_ms, (now-self.cycle_started)*1000)
        self.cycle_started, self.cycle = now, {}
        self.mark('request_read')

    def cycle_snapshot(self):
        result = dict(self.cycle)
        if self.active is not None and self.cycle_started is not None:
            result[self.active] = result.get(self.active, 0.)+(self.clock.monotonic()-self.phase_started)*1000
        return result

    def end_cycle(self):
        self.mark(None)
        if self.cycle_started is not None:
            self.max_cycle_ms = max(self.max_cycle_ms, (self.clock.monotonic()-self.cycle_started)*1000)
            self.cycle_started = None

    def snapshot(self):
        now = self.clock.monotonic()
        active_ms = 0. if self.active is None else (now-self.phase_started)*1000
        cycle_ms = None if self.cycle_started is None else (now-self.cycle_started)*1000
        return {'active_phase': self.active, 'active_phase_elapsed_ms': active_ms,
                'cycle_elapsed_ms': cycle_ms, 'max_cycle_elapsed_ms': max(self.max_cycle_ms, cycle_ms or 0.),
                'current_cycle_ms': self.cycle_snapshot(),
                'completed_phases': {key: dict(value) for key, value in self.stats.items()}}
