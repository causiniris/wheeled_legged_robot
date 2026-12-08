import unittest

from simulation.wheel_legged.jump import Episode, Motion, Robot


class JumpTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.robot = Robot()

    def evaluate(self, motion):
        trial = Episode(self.robot, motion)
        while not trial.done:
            trial.advance(40)
        return trial.result()

    def test_stationary_robot_does_not_count_as_a_landed_jump(self):
        result = self.evaluate(Motion(-0.025, -0.025, 0.10, 0.04, -0.025))
        self.assertFalse(result['stable_landing'])
        self.assertLess(result['flight_ms'], 35)

    def test_jump_clears_floor_and_remains_stable_after_touchdown(self):
        result = self.evaluate(Motion(-0.035, 0.035, 0.100, 0.040, -0.032))
        self.assertTrue(result['stable_landing'], result)
        self.assertGreater(result['clearance_mm'], 12)
        self.assertGreaterEqual(result['settled_ms'], 250)
        self.assertGreater(result['com_rise_mm'], 2)

    def test_airtime_cannot_compensate_for_a_fall(self):
        result = self.evaluate(Motion(-0.035, 0.030, 0.055, 0.120, -0.032))
        self.assertGreater(result['flight_ms'], 100)
        self.assertTrue(result['fallen'])
        self.assertFalse(result['stable_landing'])
