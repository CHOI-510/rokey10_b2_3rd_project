"""Optional wall-clock breakdown of the live simulation loop.

Set REPAIR_SIM_PROFILE=<report period in wall seconds> to print one line per period:
frames per wall second, real-time factor, and mean milliseconds per frame by section.
"""
import os
import time


class _Off:
    enabled = False

    def mark(self, _name):
        pass

    def frame(self, _sim_time):
        pass


class LoopProfile:
    enabled = True

    def __init__(self, period_s):
        self.period_s = period_s
        self.sections = {}
        self.frames = 0
        self.t_report = self.t_mark = time.perf_counter()
        self.sim_report = None

    def mark(self, name):
        now = time.perf_counter()
        self.sections[name] = self.sections.get(name, 0.0) + now - self.t_mark
        self.t_mark = now

    def frame(self, sim_time):
        self.frames += 1
        now = time.perf_counter()
        if self.sim_report is None:
            self.sim_report = sim_time
        elapsed = now - self.t_report
        if elapsed < self.period_s:
            return
        frames = max(1, self.frames)
        parts = ' '.join(f'{name}={1000.0 * total / frames:.1f}' for name, total in self.sections.items())
        print(f'[sim_profile] fps={frames / elapsed:.2f} rtf={(sim_time - self.sim_report) / elapsed:.3f} '
              f'frame_ms={1000.0 * elapsed / frames:.1f} | {parts}', flush=True)
        self.sections.clear()
        self.frames = 0
        self.t_report = now
        self.sim_report = sim_time


def loop_profile():
    """Return a profiler when REPAIR_SIM_PROFILE is a positive number, otherwise a no-op."""
    try:
        period_s = float(os.environ.get('REPAIR_SIM_PROFILE', '0') or 0)
    except ValueError:
        period_s = 0.0
    return LoopProfile(period_s) if period_s > 0 else _Off()
