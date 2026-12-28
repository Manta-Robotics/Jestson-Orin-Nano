import json
from concurrent.futures import ThreadPoolExecutor
import unittest
from unittest.mock import Mock

try:
    from backend.mavlink_bridge import (
        MAVLinkBridge,
        is_target_fcu_heartbeat,
        is_vehicle_heartbeat,
        logger,
        rover_manual_control_axes,
    )
except SystemExit as exc:
    raise unittest.SkipTest(f'pymavlink bridge dependencies unavailable: {exc}') from exc

from pymavlink import mavutil
from pymavlink.dialects.v10 import ardupilotmega as v1
from pymavlink.dialects.v20 import ardupilotmega as v2

logger.disabled = True


class FakeHeartbeat:
    def __init__(self, system=1, component=1, vehicle_type=10, autopilot=3):
        self.type = vehicle_type
        self.autopilot = autopilot
        self._system = system
        self._component = component

    def get_type(self):
        return 'HEARTBEAT'

    def get_srcSystem(self):
        return self._system

    def get_srcComponent(self):
        return self._component


class RoverManualControlTest(unittest.TestCase):
    def test_accepts_only_the_target_vehicle_heartbeat(self):
        self.assertTrue(is_target_fcu_heartbeat(FakeHeartbeat(), 1, 1))
        self.assertFalse(is_target_fcu_heartbeat(FakeHeartbeat(system=255), 1, 1))
        self.assertFalse(is_target_fcu_heartbeat(FakeHeartbeat(component=190), 1, 1))

    def test_rejects_mission_planner_gcs_heartbeat(self):
        gcs = FakeHeartbeat(system=255, component=190, vehicle_type=6, autopilot=8)
        self.assertFalse(is_vehicle_heartbeat(gcs))

    def test_axis_endpoints_and_neutral(self):
        self.assertEqual(rover_manual_control_axes(-100, -45), (-1000, -1000))
        self.assertEqual(rover_manual_control_axes(0, 0), (0, 0))
        self.assertEqual(rover_manual_control_axes(100, 45), (1000, 1000))
        self.assertEqual(rover_manual_control_axes(-5, 0), (0, -50))
        self.assertEqual(rover_manual_control_axes(5, 0), (0, 50))

    def test_axis_values_are_clamped(self):
        self.assertEqual(rover_manual_control_axes(-200, 90), (1000, -1000))
        self.assertEqual(rover_manual_control_axes(200, -90), (-1000, 1000))

    def test_send_uses_rover_manual_control_axes(self):
        bridge = MAVLinkBridge.__new__(MAVLinkBridge)
        bridge.master = Mock()
        bridge.target_system = 1
        bridge.rover_throttle_min = -100.0
        bridge.rover_throttle_max = 100.0
        bridge.rover_steering_min = -45.0
        bridge.rover_steering_max = 45.0

        self.assertTrue(bridge._send_rover_drive(25, -22.5))
        bridge.master.mav.manual_control_send.assert_called_once_with(
            1,
            32767,
            -500,
            250,
            32767,
            0,
        )

    def test_real_encoder_detects_serial_failure_and_retries_only_zero(self):
        for dialect in (v1, v2):
            # No __init__ on the serial connection or the bridge. The only
            # destination is a Mock in process memory, including reset().
            bridge = MAVLinkBridge.__new__(MAVLinkBridge)
            link = bridge.master = mavutil.mavserial.__new__(mavutil.mavserial)
            link.mav = dialect.MAVLink(link)
            link.portdead, link.autoreconnect = True, True
            link.port, link.reset = Mock(), Mock()
            link.port.write.side_effect = OSError('disconnected')
            bridge.target_system = 1
            bridge.rover_throttle_min, bridge.rover_throttle_max = -100, 100
            bridge.rover_steering_min, bridge.rover_steering_max = -45, 45
            bridge._propulsion_lease = ('drive', 0)
            self.assertFalse(bridge._expire_propulsion_lease(now=1))
            link.reset.assert_called_once_with()
            link.port.write.side_effect = lambda data: len(data) - 1
            self.assertFalse(bridge._expire_propulsion_lease(now=2))
            link.port.write.side_effect = len
            self.assertTrue(bridge._expire_propulsion_lease(now=3))
            self.assertFalse(bridge._expire_propulsion_lease(now=4))
            self.assertEqual(link.port.write.call_count, 3)
            for call in link.port.write.call_args_list:
                frame = dialect.MAVLink(None).decode(bytearray(call.args[0]))
                self.assertEqual((frame.get_type(), frame.y, frame.z), ('MANUAL_CONTROL', 0, 0))

    def test_other_thread_does_not_complete_a_missing_propulsion_write(self):
        bridge = MAVLinkBridge.__new__(MAVLinkBridge)
        link = bridge.master = mavutil.mavserial.__new__(mavutil.mavserial)
        link.mav = v2.MAVLink(link)
        link.port = Mock()
        link.port.write.side_effect = len
        with ThreadPoolExecutor(max_workers=1) as executor:
            def unrelated_frame():
                self.assertEqual(executor.submit(link.mav.file.write, b'other').result(), 5)
            with self.assertRaisesRegex(OSError, 'No local serial write'):
                bridge._send_propulsion_frame(unrelated_frame)

    def test_emergency_stop_neutralizes_then_disarms(self):
        bridge = MAVLinkBridge.__new__(MAVLinkBridge)
        bridge._send_rover_drive = Mock(return_value=True)
        bridge._arm_disarm = Mock(return_value=True)
        packet = json.dumps({'command': 'EMERGENCY_STOP', 'params': {}}).encode('utf-8')

        bridge._handle_command_packet(packet)

        bridge._send_rover_drive.assert_called_once_with(0.0, 0.0)
        bridge._arm_disarm.assert_called_once_with(False)


if __name__ == '__main__':
    unittest.main()
