import math
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'backend'))
from mavlink_bridge import FlightData, MAVLinkBridge


class SideFollowAccelerationTest(unittest.TestCase):
    def setUp(self):
        self.bridge = SimpleNamespace(flight_data=FlightData(yaw=90))

    def receive(self, sample, at, highres=True):
        self.bridge.flight_data.attitude_updated_at = at
        with patch('mavlink_bridge.time.time', return_value=at / 1000):
            MAVLinkBridge._update_horizontal_acceleration(self.bridge, sample, highres)

    def test_disarmed_bias_removed_and_frozen_while_armed(self):
        sample = SimpleNamespace(xacc=-0.12, yacc=-0.08, zacc=-9.80665, id=0, fields_updated=7)
        self.receive(sample, 1000)
        self.assertIsNone(self.bridge.flight_data.imu_acceleration)
        for i in range(1, 25):
            self.receive(sample, 1000 + 100 * i)
        data = self.bridge.flight_data
        self.assertAlmostEqual(data.imu_acceleration['eastMps2'], 0)
        self.assertAlmostEqual(data.imu_acceleration['northMps2'], 0)
        data.armed = True
        sample.xacc = 0.38
        self.receive(sample, 3500)
        self.assertAlmostEqual(data.imu_acceleration['eastMps2'], 0.5)
        sample.fields_updated = 1
        self.receive(sample, 3600)
        self.assertEqual(data.imu_acceleration['updatedAt'], 3500)

    def test_scaled_imu_and_tilt_compensation(self):
        data = self.bridge.flight_data
        data.roll, data.pitch = 20, 10
        roll, pitch = map(math.radians, (data.roll, data.pitch))
        sample = SimpleNamespace(xacc=round(math.sin(pitch)*1000),
            yacc=round(-math.cos(pitch)*math.sin(roll)*1000),
            zacc=round(-math.cos(pitch)*math.cos(roll)*1000))
        for i in range(24):
            self.receive(sample, 1000 + 50 * i, highres=False)
        self.assertAlmostEqual(data.imu_acceleration['northMps2'], 0, places=4)
        self.assertAlmostEqual(data.imu_acceleration['eastMps2'], 0, places=4)


if __name__ == '__main__':
    unittest.main()
