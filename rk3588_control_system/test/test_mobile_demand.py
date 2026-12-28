"""No RTSP input, GPU, recording or camera is used by this test."""
import importlib.util
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import MagicMock, patch

class Demand(unittest.TestCase):
    def setUp(self):
        folder = Path(__file__).resolve().parents[1] / 'scripts'
        spec = importlib.util.spec_from_file_location('test_stream',folder / 'gimbal_rtsp_stream_server.py')
        self.b = importlib.util.module_from_spec(spec)
        with tempfile.NamedTemporaryFile() as f, patch.dict(os.environ, {'MANTA_CONFIG_FILE':f.name,
                    'GIMBAL_VIDEO_INPUT':'rtsp://127.0.0.1:1/test'}), patch.dict(sys.modules,
                    {'cv2':MagicMock(), 'numpy':MagicMock()}), patch.object(sys,'path',[str(folder)]+sys.path):
            f.write(b'{}')
            f.flush()
            spec.loader.exec_module(self.b)
        data=MagicMock(nbytes=123)
        data.tobytes.return_value=b'preview'
        self.b.cv2.imencode.return_value=(True,data)

    def test_viewer_lifetime(self):
        b=self.b
        b.publish_frame(b'original',1.0,{'frame_id':'f1'})
        with b.mobile_subscription(False):
            b.update_mobile_frame(b'original',1.0)
            b.cv2.imdecode.assert_not_called()
        with b.mobile_subscription(True):
            with self.assertRaises(ConnectionError),b.mobile_subscription(True):
                b.update_mobile_frame(b'original',2.0)
                self.assertEqual(b.MOBILE_VIEWERS,2)
                self.assertTrue(b.MOBILE_FRAME_READY.is_set())
                raise ConnectionError()
            self.assertEqual(b.MOBILE_VIEWERS,1)
            self.assertEqual(b.MOBILE_FRAME_CACHE['bytes'],b'preview')
        b.update_mobile_frame(b'original',3.0)
        b.cv2.imdecode.assert_called_once()
        self.assertEqual(b.MOBILE_VIEWERS,0)
        self.assertFalse(b.MOBILE_FRAME_READY.is_set())
        self.assertEqual(b.FRAME_HISTORY[-1][1],b'original')

    def test_first_frame_timeout_unsubscribes(self):
        b=self.b
        handler=next(x for x in vars(b).values() if isinstance(x,type) and 'stream_browser' in vars(x))
        request=MagicMock(path='/mobile.mjpg')
        request.stream_browser=lambda mobile:handler.stream_browser(request,mobile)
        b.FIRST_FRAME_TIMEOUT_SECONDS=0
        handler.do_GET(request)
        self.assertEqual(b.MOBILE_VIEWERS,0)
        request._send_json.assert_called_once()
        b.cv2.imdecode.assert_not_called()

