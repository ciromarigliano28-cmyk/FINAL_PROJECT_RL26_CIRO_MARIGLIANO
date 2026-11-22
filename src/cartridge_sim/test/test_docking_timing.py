from pathlib import Path
import sys
import unittest
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from docking_timing import target_stale, recovery_timing


class DockTimingTest(unittest.TestCase):
    def test_slow_simulation_does_not_make_fresh_images_stale(self):
        # 0.6 wall seconds is only 0.176 sim seconds at the reported speed.
        self.assertFalse(target_stale(1_176_000_000, 1_000_000_000, 10.6, 10.))
        self.assertTrue(target_stale(1_501_000_000, 1_000_000_000, 10.6, 10.))
        self.assertTrue(target_stale(1_000_000_000, 1_000_000_000, 12.1, 10.))

    def test_recovery_rotation_uses_simulated_time(self):
        elapsed, wall, searching, expired = recovery_timing(
            1_500_000_000, 0, 5., 0., .17)
        self.assertEqual(elapsed, 1.5)
        self.assertTrue(searching)
        self.assertFalse(expired)
        # One turn lasts turn/speed seconds of actual simulated motion.
        self.assertFalse(recovery_timing(2_000_000_000, 0, 6., 0., .17)[2])
        self.assertTrue(recovery_timing(5_000_000_000, 0, 17., 0., .17)[3])

    def test_paused_or_reset_clock_cannot_leave_recovery_running(self):
        self.assertTrue(recovery_timing(1_000_000_000, 1_000_000_000, 31., 0., .17)[3])
        self.assertTrue(recovery_timing(0, 1_000_000_000, 1., 0., .17)[3])


if __name__ == '__main__':
    unittest.main()
