import unittest
from prog import MotorPair


class TestMotorPair(unittest.TestCase):


    def setUp(self):
        self.motor = MotorPair()

    def test_initial_state(self):

        self.assertEqual(self.motor.last_left, 0.0)
        self.assertEqual(self.motor.last_right, 0.0)

    def test_drive_valid(self):

        left, right = self.motor.drive(0.5, 0.1)
        self.assertTrue(-1 <= left <= 1)
        self.assertTrue(-1 <= right <= 1)

    def test_drive_clamping(self):

        left, right = self.motor.drive(0.23, 5.0)
        self.assertEqual(left, -1)
        self.assertEqual(right, 1)

    def test_last_state_updates(self):

        self.motor.drive(0.3, 0.1)
        self.assertEqual(self.motor.last_left, 0.2)
        self.assertEqual(self.motor.last_right, 0.4)

    def test_reverse(self):

        left, right = self.motor.drive(-0.5, -0.3)
        self.assertTrue(-1 <= left <= 1)
        self.assertTrue(-1 <= right <= 1)


if __name__ == "__main__":
    unittest.main()