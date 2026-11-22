"""Navigation deadlines that distinguish slow simulation from a stopped clock."""
import math


class NavigationWait:
    def __init__(self, sim_now, wall_now, sim_timeout=120., clock_stall=20., wall_timeout=900., label="Nav2"):
        if not all(math.isfinite(value) and value > 0 for value in
                   (sim_timeout, clock_stall, wall_timeout)):
            raise ValueError('Navigation timeouts must be finite and positive')
        self.label = label
        self.sim_start = self.last_sim = sim_now
        self.wall_start = self.last_clock_progress = wall_now
        self.sim_timeout, self.clock_stall, self.wall_timeout = sim_timeout, clock_stall, wall_timeout

    def check(self, sim_now, wall_now):
        if sim_now < self.last_sim:
            raise RuntimeError(f'Simulation clock moved backwards during {self.label}; check running worlds/partition')
        if sim_now > self.last_sim:
            self.last_clock_progress = wall_now
        self.last_sim = sim_now
        sim_elapsed, wall_elapsed = sim_now - self.sim_start, wall_now - self.wall_start
        if sim_elapsed >= self.sim_timeout:
            raise RuntimeError(f'{self.label} approach timed out after {sim_elapsed:.1f} sim s / {wall_elapsed:.1f} wall s')
        if wall_now - self.last_clock_progress >= self.clock_stall:
            raise RuntimeError(f'{self.label} clock has not advanced for {self.clock_stall:.1f} wall s; simulation paused or clock missing')
        if wall_elapsed >= self.wall_timeout:
            raise RuntimeError(f'{self.label} maximum wall-time limit reached: {wall_elapsed:.1f} wall s / {sim_elapsed:.1f} sim s')
        return sim_elapsed, wall_elapsed
