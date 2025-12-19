import unittest
from prog import IRLineSensor


class TestIRLineSensor(unittest.TestCase):


    def setUp(self):
        self.sensor = IRLineSensor(5)

    def test_initialization_valid(self):

        self.assertEqual(self.sensor.n, 5)
        self.assertEqual(len(self.sensor.white), 5)
        self.assertEqual(len(self.sensor.black), 5)

    def test_initialization_invalid_type(self):

        with self.assertRaises(TypeError):
            IRLineSensor("5")

    def test_initialization_invalid_value(self):

        with self.assertRaises(ValueError):
            IRLineSensor(0)

    def test_normalize_in_range(self):

        raw = [0.3, 0.5, 0.7, 1.0, 0.0]
        result = self.sensor.read_normalized(raw)
        for v in result:
            self.assertGreaterEqual(v, 0.0)
            self.assertLessEqual(v, 1.0)

    def test_calibration_changes_values(self):

        white_before = self.sensor.white.copy()
        black_before = self.sensor.black.copy()
        self.sensor.calibrate([1]*5, [0]*5)
        self.assertNotEqual(white_before, self.sensor.white)
        self.assertNotEqual(black_before, self.sensor.black)


if __name__ == "__main__":
    unittest.main()