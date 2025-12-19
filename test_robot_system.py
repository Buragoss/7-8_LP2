import unittest
from unittest.mock import patch
from prog import LineFollowerRobot


class TestRobotSystem(unittest.TestCase):


    def setUp(self):
        self.robot = LineFollowerRobot(n_sensors=5)

    def test_calibration_runs(self):

        self.robot.calibrate()
        self.assertEqual(len(self.robot.sensor.white), 5)

    def test_follow_line_runs(self):

        data = [[0.5]*5 for _ in range(3)]
        self.robot.follow_line(data, "test")

    def test_sensor_to_pid_flow(self):

        with patch.object(self.robot.sensor, "read_normalized", return_value=[0.2]*5):
            with patch.object(self.robot.motors, "drive") as mock_drive:
                self.robot.follow_line([[0.5]*5], "test")
                mock_drive.assert_called_once()

    def test_out_of_track_condition(self):

        with patch.object(self.robot.sensor, "read_normalized", return_value=[1.0]*5):
            self.robot.follow_line([[1.0]*5], "test")


if __name__ == "__main__":
    unittest.main()