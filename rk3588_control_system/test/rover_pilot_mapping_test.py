"""Exercise real bridge methods offline; no socket, serial port, or motor commands."""
import ast
import json
import logging
import math
from pathlib import Path
import sys
import threading
import time
from types import SimpleNamespace
from typing import Any
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'backend'))
from rover_pilot_mapping import motor_target_axes, valid_pilot_type

# Extract production methods without importing the hardware bridge's startup code.
tree = ast.parse((ROOT / 'backend/mavlink_bridge.py').read_text(encoding='utf-8'))
bridge_class = next(node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == 'MAVLinkBridge')
methods = {'_remember_propulsion', '_expire_propulsion_lease', '_mark_neutral', '_send_rover_drive', '_handle_command_packet',
           '_parse_message', '_request_pilot_steer_type', '_send_propulsion_frame'}
nodes = [node for node in tree.body if isinstance(node, ast.FunctionDef) and node.name == 'rover_manual_control_axes']
nodes += [node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == '_PropulsionWriter']
nodes += [node for node in bridge_class.body if isinstance(node, ast.FunctionDef) and node.name in methods]
# The recorder and ACRO parameters are unrelated to MANUAL_CONTROL.
class FakeSerial:
    """Match the generated sender that ignores the transport write count."""
    def __init__(self):
        self.mav = SimpleNamespace(file=self, manual_control_send=self.send)
        self.write = Mock(return_value=5)

    def send(self, *_):
        self.mav.file.write(b'frame')


scope = {'record_mavlink': lambda *_: None, 'required_parameters': lambda _: (),
         'mavutil': SimpleNamespace(mavserial=FakeSerial), 'threading': threading,
         'Any': Any, 'math': math, 'json': json, 'time': time, 'logger': logging.getLogger('test'),
         'motor_target_axes': motor_target_axes, 'valid_pilot_type': valid_pilot_type}
exec(compile(ast.Module(body=nodes, type_ignores=[]), 'production_bridge', 'exec'), scope)
BridgeMethods = type('BridgeMethods', (), {name: scope[name] for name in methods})


def fake_bridge(pilot_type=0):
    bridge = BridgeMethods()
    bridge.master = SimpleNamespace(mav=Mock())
    bridge.pilot_steer_type = pilot_type
    bridge._pilot_param_requested_at = 0
    bridge.rover_throttle_min, bridge.rover_throttle_max = -100, 100
    bridge.rover_steering_min, bridge.rover_steering_max = -45, 45
    bridge.target_system, bridge.target_component = 1, 1
    bridge.rover_left_output_channel, bridge.rover_right_output_channel = 1, 3
    bridge.flight_data = SimpleNamespace(servo_outputs={})
    bridge._acro_parameters = {}
    bridge._observed_mixer = {}
    bridge._send_node_log = Mock()
    return bridge


def decoded_motors(steering, throttle, pilot_type):
    # FCU pilot decoding followed by Rover's linear skid-steer mixer.
    if pilot_type in (0, 2) and throttle < 0:
        steering = -steering
    if pilot_type == 1:
        throttle, steering = (steering + throttle) / 2, (steering - throttle) / 2
    return throttle + steering, throttle - steering


class CommandAuditTests(unittest.TestCase):
    def command(self, b, *, trace=True, timestamp=None, steering=4.5, throttle=10):
        packet = dict(command='ROVER_DRIVE', params=dict(reason='cinematography', throttle=throttle,
                      steering=steering, motorTargetSemantics=True))
        if timestamp is not None:
            packet['timestamp'] = timestamp
        if trace:
            packet['motorSampleId'] = '2de918c9-1820-48d3-a1ba-460430a86d85'
        b._handle_command_packet(json.dumps(packet).encode())

    def test_receipt_matches_encoded_axes_and_missing_observer_does_not_affect_write(self):
        for pilot in range(4):
            b = fake_bridge(pilot)
            b._send_node_packet = Mock()
            self.command(b)
            sender = b.master.mav.manual_control_send
            first = sender.call_args.args
            kind, result = b._send_node_packet.call_args.args
            self.assertEqual(kind,'cinema_drive_result')
            self.assertEqual(result['sample_id'],'2de918c9-1820-48d3-a1ba-460430a86d85')
            self.assertEqual((result['y'],result['z']), first[2:4])
            self.assertEqual(result['outcome'],'local_write_ok')
            self.assertEqual(result['pilot_type'],pilot)
            self.assertLessEqual(int(result['received_ns']),int(result['completed_ns']))
            b._send_node_packet.side_effect = OSError('logger offline')
            self.command(b)
            self.command(b,trace=False)
            self.assertEqual([a.args for a in sender.call_args_list],[first]*3)
            self.assertEqual(b._send_node_packet.call_count,2)

    def test_expired_and_reverse_commands_cannot_be_renewed_by_tracking(self):
        b = fake_bridge(3)
        b._send_node_packet = Mock()
        self.command(b,timestamp=(time.time()-5)*1000)
        b.master.mav.manual_control_send.assert_not_called()
        self.assertEqual(b._send_node_packet.call_args.args[1]['outcome'],'expired')
        self.command(b,steering=25)
        detail = b._send_node_packet.call_args.args[1]
        self.assertEqual((detail['gate'],detail['y'],detail['z']),('cinema_reverse_guard',0,0))
        b.master.mav.manual_control_send.side_effect = OSError('no link')
        self.command(b)
        self.assertEqual(b._send_node_packet.call_args.args[1]['outcome'],'local_write_failed')
        b._neutral_retry_at = 0.
        self.command(b)
        self.assertEqual(b._send_node_packet.call_args.args[1]['outcome'],'neutral_retry')


class PilotMappingTests(unittest.TestCase):
    def test_cinema_boundary_rounds_steering_inward_and_rejects_real_pivots(self):
        for pilot in range(4):
            b = fake_bridge(pilot)
            for sign in (-1, 1):
                for throttle, steering, expected in [(15.65, sign * 7.0425, 312),
                                                       (0, sign * 1, 0), (-1, 0, 0),
                                                       (15.65, sign * 7.04251, 0)]:
                    b._handle_command_packet(json.dumps({'command': 'ROVER_DRIVE', 'params': {
                        'reason': 'cinematography', 'motorTargetSemantics': True,
                        'throttle': throttle, 'steering': steering}}).encode())
                    axes = b.master.mav.manual_control_send.call_args.args[2:4]
                    self.assertEqual(sorted(decoded_motors(*axes, pilot)), [0, expected])

    def test_all_firmware_conventions_keep_the_selected_propeller_in_both_directions(self):
        for pilot in range(4):
            for left, right in [(600, 0), (0, 600), (-600, 0), (0, -600), (600, 600), (-600, -600)]:
                bridge = fake_bridge(pilot)
                bridge._handle_command_packet(json.dumps({'command': 'ROVER_DRIVE', 'params': {
                    'throttle': (left + right) / 20,
                    'steering': (left - right) / 2000 * 45,
                    'motorTargetSemantics': True}}).encode())
                target, unused_x, y, z, unused_r, buttons = bridge.master.mav.manual_control_send.call_args.args
                self.assertEqual(decoded_motors(y, z, pilot), (left, right))
                self.assertEqual((target, unused_x, unused_r, buttons), (1, 32767, 32767, 0))

    def test_unknown_parameter_holds_non_neutral_request_at_neutral(self):
        bridge = fake_bridge(None)
        bridge._send_rover_drive(-30, -13.5, True)
        self.assertEqual(bridge.master.mav.manual_control_send.call_args.args[2:4], (0, 0))
        bridge._send_node_log.assert_called_once()

    def test_emergency_neutral_works_before_parameter_read(self):
        bridge = fake_bridge(None)
        self.assertTrue(bridge._send_rover_drive(0, 0, True))
        self.assertEqual(bridge.master.mav.manual_control_send.call_args.args[2:4], (0, 0))
        bridge._send_node_log.assert_not_called()

    def test_non_manual_packets_keep_the_existing_follow_protocol(self):
        bridge = fake_bridge(0)
        bridge._handle_command_packet(json.dumps({'command': 'ROVER_DRIVE', 'params': {
            'throttle': -30, 'steering': -13.5}}).encode())
        self.assertEqual(bridge.master.mav.manual_control_send.call_args.args[2:4], (-300, -300))

    def test_parameter_from_other_vehicle_or_component_cannot_change_mapping(self):
        bridge = fake_bridge(None)
        for system, component, name, value, expected in [(9, 1, 'PILOT_STEER_TYPE', 0, None),
                (1, 9, 'PILOT_STEER_TYPE', 0, None), (1, 1, 'OTHER_PARAM', 0, None),
                (1, 1, b'PILOT_STEER_TYPE\x00', 0, 0), (1, 1, 'PILOT_STEER_TYPE', 3, 3),
                (1, 1, 'PILOT_STEER_TYPE', 1.5, None)]:
            msg = SimpleNamespace(param_id=name, param_value=value, get_type=lambda: 'PARAM_VALUE',
                                  get_srcSystem=lambda: system, get_srcComponent=lambda: component)
            bridge._parse_message(msg)
            self.assertEqual(bridge.pilot_steer_type, expected)

    def test_parameter_discovery_sends_only_read_request_and_is_rate_limited(self):
        bridge = fake_bridge(None)
        bridge._request_pilot_steer_type()
        bridge._request_pilot_steer_type()
        self.assertEqual(bridge.master.mav.method_calls,
                         [('param_request_read_send', (1, 1, b'PILOT_STEER_TYPE', -1), {})])

    def test_cinema_packet_drives_pilot_axes_and_expires_to_neutral(self):
        b = fake_bridge()
        b._send_rover_acro = b._send_rover_velocity_ned = b._send_rover_body_velocity = Mock()
        b.command_timeout_s = .5
        b._handle_command_packet(json.dumps({'command': 'ROVER_DRIVE', 'params': {
            'protocol': 'manual_control', 'reason': 'cinematography', 'motorTargetSemantics': True,
            'throttle': 35.43235002493466, 'steering': 15.71617501246733}}).encode())
        sent = b.master.mav.manual_control_send
        self.assertEqual(sent.call_args.args[2:4], (349, 354))
        _, at = b._propulsion_lease
        self.assertFalse(b._expire_propulsion_lease(now=at + .49))
        self.assertTrue(b._expire_propulsion_lease(now=at + .51))
        self.assertEqual(sent.call_args.args[2:4], (0, 0))
        self.assertEqual(sent.call_count, 2)
        b._send_rover_acro.assert_not_called()

    def test_bad_parameter_values_are_rejected(self):
        for value in [None, 'bad', float('nan'), float('inf'), -1, 1.1, 4]:
            self.assertIsNone(valid_pilot_type(value))


class BridgeSafetyTests(unittest.TestCase):
    def setUp(self):
        self.b = fake_bridge(3)
        self.b._arm_disarm = Mock()
        self.b.command_timeout_s = .35
        self.b.telemetry_interval = .05

    def command(self, name, params=None, **metadata):
        self.b._handle_command_packet(json.dumps(dict(command=name, params=params or {}, **metadata)).encode())

    def message(self, kind, system=1, component=1, **fields):
        self.b._parse_message(SimpleNamespace(get_type=lambda: kind, get_srcSystem=lambda: system,
                                               get_srcComponent=lambda: component, **fields))

    def test_timeout_send_failure_retries_only_neutral_and_preserves_lease(self):
        self.command('ROVER_DRIVE', {'throttle': 10})
        original = self.b._propulsion_lease
        t = original[1] + .36
        write = self.b.master.mav.manual_control_send
        write.side_effect = [OSError('mock disconnect'), OSError('still down'), None]
        with self.assertLogs('test', level='ERROR') as log:
            self.assertFalse(self.b._expire_propulsion_lease(now=t))
            self.assertEqual(self.b._propulsion_lease, original)
            self.command('ROVER_DRIVE', {'throttle': 14})
            self.assertFalse(self.b._expire_propulsion_lease(now=t + .005))
            self.assertFalse(self.b._expire_propulsion_lease(now=t + .010))
            self.assertEqual(write.call_count, 3)
        self.assertIn('retry pending', ' '.join(log.output))
        self.assertTrue(self.b._expire_propulsion_lease(now=t + .060))
        self.assertFalse(self.b._expire_propulsion_lease(now=t + .20))
        self.assertIsNone(self.b._propulsion_lease)
        self.assertEqual([m.args[2:4] for m in write.call_args_list], [(0, 100), (0, 0), (0, 0), (0, 0)])

    def test_delayed_request_does_not_restart_the_timeout(self):
        clock = SimpleNamespace(time=lambda: 10.3, monotonic=lambda: 20)
        with patch.dict(scope, time=clock):
            self.command('ROVER_DRIVE', {'throttle': 10}, timestamp=10000)
            self.assertFalse(self.b._expire_propulsion_lease(now=20.04))
            self.assertTrue(self.b._expire_propulsion_lease(now=20.06))
            self.command('ROVER_DRIVE', {'throttle': 10}, timestamp=9900)
            self.assertEqual(self.b.master.mav.manual_control_send.call_count, 2)

    def test_inflight_request_from_before_neutral_cannot_restore_thrust(self):
        with patch.dict(scope, time=SimpleNamespace(time=lambda: 10., monotonic=lambda: 20.)):
            self.command('ROVER_DRIVE', {'throttle': 10}, timestamp=9950)
            self.command('ROVER_DRIVE', {'throttle': 0}, timestamp=10000)
            self.command('ROVER_DRIVE', {'throttle': 10}, timestamp=9990)
            self.assertIsNone(self.b._propulsion_lease)
            self.assertEqual(self.b.master.mav.manual_control_send.call_count, 2)
        with patch.dict(scope, time=SimpleNamespace(time=lambda: 10.1, monotonic=lambda: 20.1)):
            self.command('ROVER_DRIVE', {'throttle': 15}, timestamp=10050)
            self.assertEqual(self.b.master.mav.manual_control_send.call_args.args[2:4], (0, 150))

    def test_serial_negative_short_or_missing_write_is_failure_until_full_write(self):
        self.b.master = FakeSerial()
        self.command('ROVER_DRIVE', {'throttle': 10})
        self.b.master.write.side_effect = [-1, 3, None, 5]
        t = self.b._propulsion_lease[1] + .40
        with self.assertLogs('test', level='INFO') as log:
            for i in range(3):
                self.assertFalse(self.b._expire_propulsion_lease(now=t + .1 * i))
                self.assertIsNotNone(self.b._propulsion_lease)
        self.assertNotIn('sent:', ' '.join(log.output))
        self.assertTrue(self.b._expire_propulsion_lease(now=t + .40))
        self.b.master.write.side_effect = None
        self.b.master.write.return_value = -1
        self.assertEqual(self.b.master.mav.file.write(b'unrelated'), -1)

    def test_emergency_disarms_even_if_both_writes_fail(self):
        self.command('ROVER_DRIVE', {'throttle': 10})
        self.b.master.mav.manual_control_send.side_effect = [OSError('mock'), OSError('mock'), None]
        with self.assertLogs('test', level='ERROR'):
            self.command('EMERGENCY_STOP')
        self.b._arm_disarm.assert_called_once_with(False)
        self.assertTrue(self.b._expire_propulsion_lease())
        self.assertEqual(self.b.master.mav.manual_control_send.call_args.args[2:4], (0, 0))

    def test_unrelated_manual_neutral_does_not_clear_guided_lease(self):
        for kind, method in [('body', '_send_rover_body_velocity'), ('ned', '_send_rover_velocity_ned')]:
            self.b._propulsion_lease = (kind, 0)
            sender = Mock(side_effect=[False, True])
            setattr(self.b, method, sender)
            with self.assertLogs('test', level='ERROR'):
                self.command('EMERGENCY_STOP')
            self.assertEqual(self.b._propulsion_lease, (kind, 0))
            self.assertTrue(self.b._expire_propulsion_lease())
            self.assertEqual([m.args for m in sender.call_args_list], [(0., 0.), (0., 0.)])

    def test_attitude_rejects_wrong_source_and_nonfinite_values(self):
        fields = dict(roll=0, pitch=0, yaw=math.pi / 2, yawspeed=0)
        self.message('ATTITUDE', **fields)
        self.assertEqual(self.b.flight_data.yaw, 90)
        self.b.flight_data.attitude_updated_at = 42
        for system, component, value in [(9, 1, 0), (1, 2, 0), (1, 1, math.nan), (1, 1, True)]:
            self.message('ATTITUDE', system, component, **dict(fields, yaw=value))
            self.assertEqual(self.b.flight_data.yaw, 90)
            self.assertEqual(self.b.flight_data.attitude_updated_at, 42)

    def test_mixer_diagnostics_are_passive_and_reject_foreign_and_duplicate_values(self):
        with patch.object(scope['logger'], 'info') as info:
            self.message('PARAM_VALUE', 1, 2, param_id='SERVO1_FUNCTION', param_value=99)
            self.message('PARAM_VALUE', param_id='SERVO1_FUNCTION', param_value=73)
            self.message('PARAM_VALUE', param_id='SERVO1_FUNCTION', param_value=73)
            self.message('PARAM_VALUE', param_id='SERVO1_REVERSED', param_value=float('nan'))
            self.message('PARAM_VALUE', param_id='SERVO3_FUNCTION', param_value=74)
            self.assertEqual(info.call_count, 2)
        self.assertEqual(self.b._observed_mixer, {'SERVO1_FUNCTION': 73, 'SERVO3_FUNCTION': 74})
        self.assertFalse(self.b.master.mav.mock_calls)

    def test_servo_pair_is_same_source_and_main_port(self):
        self.message('SERVO_OUTPUT_RAW', port=0, servo1_raw=1581, servo3_raw=1511)
        data = self.b.flight_data
        self.assertIsInstance(data.servo_outputs_updated_at, int)
        data.servo_outputs_updated_at = 42
        for system, component, port in [(1, 1, 1), (1, 2, 0), (2, 1, 0), (1, 1, False), (1, 1, None)]:
            self.message('SERVO_OUTPUT_RAW', system, component, port=port, servo1_raw=1700, servo3_raw=1700)
            self.assertEqual(data.servo_outputs_updated_at, 42)
            self.assertEqual((data.servo_outputs['ch1'], data.servo_outputs['ch3']), (1581, 1511))
        for value in (None, False, 65535, '1500', 0, 1500.0):
            self.message('SERVO_OUTPUT_RAW', port=0, servo1_raw=1632, servo3_raw=value)
            self.assertIsNone(data.servo_outputs_updated_at)
            self.assertEqual(data.servo_outputs['ch3'], 0)
        self.message('SERVO_OUTPUT_RAW', port=0, servo1_raw=1499, servo3_raw=1500)
        self.assertIsInstance(data.servo_outputs_updated_at, int)


if __name__ == '__main__':
    unittest.main()
