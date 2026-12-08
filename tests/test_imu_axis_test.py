import io
import unittest
from contextlib import redirect_stdout
from unittest.mock import patch

from tools import imu_axis_test


class ImuAxisTest(unittest.TestCase):
    def test_integrates_bias_corrected_rotation_in_device_time(self):
        samples = [(0, 1.0, -2.0, -27.0), (50, 1.0, -2.0, -27.0),
                   (150, 1.0, -2.0, -27.0)]
        self.assertEqual(imu_axis_test.integrate_gyro(samples, (1.0, -2.0, 3.0)),
                         (0.0, 0.0, -4.5))
        with self.assertRaises(ValueError):
            imu_axis_test.integrate_gyro([(0, 1, 2, 3), (350, 1, 2, 3)], (0, 0, 0))

    def test_requires_clear_axis_and_consistent_reverse(self):
        self.assertEqual(imu_axis_test.confirm_axis((1, 0, -22), (0, 2, 21)), ("Z", -1))
        self.assertEqual(imu_axis_test.confirm_axis((19, 1, 0), (-24, 0, 1)), ("X", 1))
        for first, reverse in (((1, 0, 4), (1, 0, -5)), ((15, 15, 0), (-20, -20, 0)),
                               ((17, 0, 0), (19, 0, 0)), ((19, 0, 0), (0, -20, 0))):
            with self.assertRaises(ValueError):
                imu_axis_test.confirm_axis(first, reverse)

    def test_guided_run_uses_imu_only_and_reports_pitch_config(self):
        class FakeSerial:
            rates = iter([(1, -1, 2), (1, -1, -8), (1, -1, 12), (1, 9, 2),
                          (1, -11, 2), (-9, -1, 2), (11, -1, 2)])

            def reset_input_buffer(self):
                self.rate = next(self.rates)
                self.ms = 0
                self.lines = iter([b"# boot\n", b"0,nan,nan,nan,nan,nan,nan,nan,nan,0,0,0\n"])

            def read_until(self, *, size):
                line = next(self.lines, None)
                if line is not None:
                    return line
                gx, gy, gz = self.rate
                line = f"{self.ms},nan,nan,0.0,1.0,0.0,{gx},{gy},{gz},0,0,1\n"
                self.ms += 50
                return line.encode("ascii")

        output = io.StringIO()
        with patch("builtins.input", return_value=""), redirect_stdout(output):
            imu_axis_test.run_test(FakeSerial())
        self.assertIn("IMU_PITCH_AXIS = 'Z'", output.getvalue())
        self.assertIn("IMU_PITCH_SIGN = -1.0f", output.getvalue())
