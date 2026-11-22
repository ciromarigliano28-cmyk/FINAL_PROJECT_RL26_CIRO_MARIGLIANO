"""Numerical outer-loop checks; these do not validate Gazebo contacts or arm IK."""
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from descent_profile import descent_velocity


class DescentProfileTest(unittest.TestCase):
    def test_floor_approach_and_margin_slowdown(self):
        fast = descent_velocity(.08, [15., 15., 3., 3.], [0., 0., 0.])[2]
        near_floor = descent_velocity(.006, [15., 15., 3., 3.], [0., 0., 0.])[2]
        near_wall = descent_velocity(.08, [15., 15., 2.2, 3.8], [0., 0., 0.])[2]
        self.assertEqual(fast, -.015)
        self.assertLess(abs(near_floor), abs(fast))
        self.assertLess(abs(near_wall), abs(fast))
        self.assertEqual(descent_velocity(.003, [3.] * 4, [0., 0., 0.])[2], 0.)
        self.assertEqual(descent_velocity(.08, [2., 4., 4., 4.], [0., 0., 0.])[2], 0.)
        self.assertLessEqual(math.hypot(*descent_velocity(.08, [3.] * 4, [1., 1., 0.])[:2]), .004 + 1e-12)

    def test_invalid_geometry_is_rejected(self):
        with self.assertRaises(ValueError):
            descent_velocity(.08, [1.999, 3., 3., 3.], [0., 0., 0.])
        with self.assertRaises(ValueError):
            descent_velocity(float('nan'), [3.] * 4, [0., 0., 0.])

    def test_feedback_corrects_drift_during_continuous_approach(self):
        # Synthetic first-order velocity response with a 0.15 s time constant,
        # 20 Hz measurements, initial 0.55 mm decentering and lateral drift.
        # Compare with zero lateral feedback under the same disturbance.
        dt = .05
        outcomes = []
        for feedback in (True, False):
            low, offset, vy, vz = .075, .00055, 0., 0.
            minimum = 10.
            for step in range(600):
                margins = [16., 16., 2.85 - 1000 * offset, 2.85 + 1000 * offset]
                minimum = min(minimum, min(margins))
                if min(margins) < 2.:
                    break
                if low <= .004:
                    break
                _, target_y, target_z = descent_velocity(low, margins, [0., -offset, 0.])
                if not feedback:
                    target_y = 0.
                vy += (target_y - vy) * dt / .15
                vz += (target_z - vz) * dt / .15
                low += vz * dt
                offset += vy * dt + abs(vz) * dt * .012
            outcomes.append((low, minimum, step * dt))
        low, minimum, elapsed = outcomes[0]
        self.assertLessEqual(low, .004)
        self.assertGreaterEqual(minimum, 2.)
        self.assertLess(elapsed, 20.)
        self.assertGreater(outcomes[1][0], .004,
                           'same disturbance without centering should stall above floor')
        self.assertLess(outcomes[1][1], minimum)
        print(f'Synthetic feedback approach: {elapsed:.2f} s, minimum margin {minimum:.3f} mm')


if __name__ == '__main__':
    unittest.main()
