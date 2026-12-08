import unittest

from simulation.wheel_legged.viewer import steps_for_frame


class ViewerTimingTests(unittest.TestCase):
    def test_frame_rate_does_not_change_physics_clock(self):
        for fps in (15, 30, 60):
            with self.subTest(fps=fps):
                steps = [steps_for_frame(frame, fps) for frame in range(fps)]
                self.assertEqual(sum(steps), 1000)
                self.assertLessEqual(max(steps) - min(steps), 1)
