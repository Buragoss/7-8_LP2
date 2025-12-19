import unittest
from prog import PIDController


class TestPIDController(unittest.TestCase):


    def setUp(self):
        self.pid = PIDController(1.0, 0.5, 0.2)

    def test_proportional_term(self):

        pid = PIDController(1.0, 0.0, 0.0)
        out = pid.update(0.5)
        self.assertAlmostEqual(out, 0.5)

    def test_integral_accumulation(self):

        pid = PIDController(0.0, 1.0, 0.0)
        pid.update(1.0)
        out2 = pid.update(1.0)
        self.assertGreater(out2, pid.ki * 0.1)

    def test_derivative_term(self):

        pid = PIDController(0.0, 0.0, 1.0)
        pid.update(0.0)
        out = pid.update(1.0)
        self.assertEqual(out, 1)

    def test_saturation(self):

        pid = PIDController(10, 0, 0)
        out = pid.update(5)
        self.assertEqual(out, 1)

    def test_zero_error(self):

        out = self.pid.update(0)
        self.assertTrue(-1 <= out <= 1)


if __name__ == "__main__":
    unittest.main()