"""Offline only. No real transport, hardware, deployment config or GPU calls."""
import importlib.util
import json
import os
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

SCRIPTS = Path(__file__).resolve().parents[1] / 'scripts'
CAMERA = 'rtsp://192.168.144.25:8554/main.264'
LOCAL = 'rtsp://127.0.0.1:8554/gimbal'
INTERFACE = 'eth-test'
ROUTE = f'{INTERFACE} 1990A8C0 00000000 0005 0 0 0 FFFFFFFF 0 0 0\n'


class CaptureReached(BaseException):
    pass


class TestRTSPResourceBudget(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory(dir=Path(__file__).parent)
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name)
        self.carrier = root / INTERFACE / 'carrier'
        self.carrier.parent.mkdir()
        self.carrier.write_text('0\n')
        self.route = root / 'routes'
        self.route.write_text('header\n' + ROUTE)
        self.relay = root / 'mediamtx-jetson.yml'
        self.relay.write_text(f'paths:\n  gimbal:\n    source: publisher\n'
                              f'    runOnInit: "/usr/bin/ffmpeg -i {CAMERA} -c:v copy -f rtsp {LOCAL}"\n')
        config = root / 'test.json'
        config.write_text(json.dumps({'gimbal': {'network_interface': INTERFACE,
            'udp_host': '192.168.144.25', 'video': {'recognition_input': CAMERA}}}))
        spec = importlib.util.spec_from_file_location('tested_stream', SCRIPTS / 'gimbal_rtsp_stream_server.py')
        self.b = importlib.util.module_from_spec(spec)
        with patch.dict(os.environ, MANTA_CONFIG_FILE=str(config), GIMBAL_VIDEO_INPUT=LOCAL), \
             patch.object(sys, 'path', [str(SCRIPTS)] + sys.path), \
             patch.dict(sys.modules, av=Mock(), cv2=Mock(), numpy=Mock()):
            spec.loader.exec_module(self.b)
        self.b.NETWORK_DEVICES = root
        self.b.ROUTE_TABLE = self.route

    def test_only_known_camera_or_relay(self):
        b = self.b
        self.assertTrue(b.camera_link_down())
        b.INPUT_URL = CAMERA
        self.assertTrue(b.camera_link_down())
        for url in (LOCAL + '_hm30', LOCAL + '?alt=1', 'rtsp://127.0.0.1:8554/demo', 'rtsp://remote/video'):
            b.INPUT_URL = url
            self.assertFalse(b.camera_link_down())
            self.assertIn(url, b.build_capture_command())
        b.INPUT_URL = CAMERA
        b.GIMBAL['udp_host'] = '192.168.144.26'
        self.assertFalse(b.camera_link_down())

    def test_malformed_or_replaced_relay_does_not_block(self):
        b = self.b
        self.assertTrue(b.camera_link_down())
        self.relay.write_text(self.relay.read_text().replace(CAMERA, 'rtsp://other/video'))
        self.assertFalse(b.camera_link_down())
        for text in ('', 'paths: [', 'paths: {gimbal: {runOnInit: null}}'):
            self.relay.write_text(text)
            self.assertFalse(b.camera_link_down())
        self.relay.unlink()
        self.assertFalse(b.camera_link_down())

    def test_unknown_or_changed_network_does_not_block(self):
        for row in ('', ROUTE + ROUTE, ROUTE.replace(INTERFACE, 'wlan0'),
                    ROUTE.replace('0005', '0000'), ROUTE.replace('FFFFFFFF', '00FFFFFF'),
                    ROUTE.replace('00000000', '11111111'), 'garbage'):
            self.route.write_text('header\n' + row)
            self.assertFalse(self.b.camera_link_down())
        self.route.unlink()
        self.assertFalse(self.b.camera_link_down())
        self.route.write_text('header\n' + ROUTE)
        for value in ('1', '', 'unavailable'):
            self.carrier.write_text(value)
            self.assertFalse(self.b.camera_link_down())
        self.carrier.unlink()
        self.assertFalse(self.b.camera_link_down())

    def check_recovery(self, shared):
        b = self.b
        b.ALIGNMENT_ENABLED = shared
        b.publish_frame(b'old', 1, {})
        sleeps = []
        def tick(dt):
            self.assertFalse(b.FRAME_READY.is_set())
            self.assertFalse(b.FRAME_HISTORY)
            self.assertIn('link down', b.FRAME_CACHE['error'])
            sleeps.append(dt)
            if len(sleeps) == 40:
                self.carrier.write_text('1')
            if len(sleeps) > 40:
                raise CaptureReached()
        b.av.error.FFmpegError = Exception
        b.av.open.side_effect = CaptureReached()
        with patch.object(b.time, 'sleep', side_effect=tick), \
             patch.object(b.subprocess, 'Popen', side_effect=CaptureReached()) as spawn:
            with self.assertRaises(CaptureReached):
                b.capture_loop()
            self.assertEqual(sleeps, [0.4] * 40)
            if shared:
                spawn.assert_not_called()
                b.av.open.assert_called_once()
                self.assertEqual(b.av.open.call_args.args[0], LOCAL)
            else:
                b.av.open.assert_not_called()
                spawn.assert_called_once()
                self.assertIn(LOCAL, spawn.call_args.args[0])

    def test_no_ffmpeg_until_carrier_recovers(self):
        self.check_recovery(False)

    def test_no_pyav_until_carrier_recovers(self):
        self.check_recovery(True)

    def test_connected_link_attempts_immediately(self):
        self.carrier.write_text('1')
        with patch.object(self.b.time, 'sleep', side_effect=CaptureReached()) as sleep:
            self.b.wait_for_camera_link()
            sleep.assert_not_called()


if __name__ == '__main__':
    unittest.main()
