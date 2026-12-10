"""Monotonic elapsed time. Aggregate in memory and write between commands."""
import atexit
import json
import sys
import time
from contextlib import contextmanager
from pathlib import Path


class Stopwatch:
    def __init__(self):
        self.run = f'{time.time_ns()}-{Path(sys.argv[0]).stem}'
        self.command = Path(sys.argv[0]).stem
        self.steps = {}
        self.started = time.perf_counter_ns()
        self.enabled = True

    @contextmanager
    def measure(self, name):
        start = time.perf_counter_ns()
        cpu = time.thread_time_ns()
        try:
            yield
        finally:
            elapsed = time.perf_counter_ns() - start
            stats = self.steps.setdefault(name, [0, 0, 0, 0])
            stats[3] += time.thread_time_ns() - cpu
            stats[0] += 1
            stats[1] += elapsed
            stats[2] = max(stats[2], elapsed)

    def start(self, command):
        self.command = command
        self.started = time.perf_counter_ns()

    def flush(self):
        if not self.steps:
            return
        elapsed = (time.perf_counter_ns()-self.started)/1e6
        steps = {name:dict(calls=n,total_ms=round(total/1e6,3),
                           thread_cpu_ms=round(cpu/1e6,3),mean_ms=round(total/n/1e6,3),max_ms=round(peak/1e6,3))
                 for name,(n,total,peak,cpu) in self.steps.items()}
        self.steps.clear()
        if not self.enabled:
            return
        try:
            folder = Path.home()/'metal-benchmarks'
            folder.mkdir(exist_ok=True)
            with (folder/(self.run+'.jsonl')).open('a') as out:
                out.write(json.dumps(dict(command=self.command,time=time.time(),
                                          elapsed_ms=round(elapsed,3),steps=steps))+'\n')
        except OSError as exc:
            print(f'Benchmark logging unavailable: {exc}',file=sys.stderr)
            self.enabled = False


bench = Stopwatch()
atexit.register(bench.flush)
