from pathlib import Path
import sys
import unittest
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from navigation_wait import NavigationWait


class NavigationWaitTest(unittest.TestCase):
    def test_reported_slow_run_is_not_canceled_at_120_wall_seconds(self):
        guard = NavigationWait(1000., 500.)
        for seconds in range(1, 121):
            elapsed, _ = guard.check(1000. + seconds * (35.2 / 120.), 500. + seconds)
        self.assertAlmostEqual(elapsed, 35.2)
        self.assertLess(elapsed, guard.sim_timeout)

    def test_simulated_timeout_and_stalled_clock(self):
        guard = NavigationWait(1000., 500.)
        with self.assertRaisesRegex(RuntimeError, '120.0 sim s'):
            guard.check(1120., 910.)
        guard = NavigationWait(1000., 500.)
        guard.check(1001., 501.)
        with self.assertRaisesRegex(RuntimeError, 'clock has not advanced'):
            guard.check(1001., 521.)

    def test_clock_reset_and_absolute_wall_limit(self):
        guard = NavigationWait(1000., 500.)
        with self.assertRaisesRegex(RuntimeError, 'backwards'):
            guard.check(0., 501.)
        guard = NavigationWait(1000., 500.)
        with self.assertRaisesRegex(RuntimeError, 'wall-time'):
            guard.check(1010., 1400.)


if __name__ == '__main__':
    unittest.main()
