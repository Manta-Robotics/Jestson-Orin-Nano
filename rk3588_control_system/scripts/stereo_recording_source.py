from capture_clock import capture_headers
"""Serve synchronized full-resolution stereo frames to the local recorder."""

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from threading import Condition, Thread

import cv2


class StereoRecordingSource:
    def __init__(self, port):
        self.ready = Condition()
        self.sequence = 0
        self.mono_ns = None
        self.readers = 0
        self.pair = None
        self.closed = False
        source = self

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):
                if self.path != '/record.mjpg':
                    self.send_error(404)
                    return
                with source.ready:
                    sequence = source.sequence
                self.connection.settimeout(4)
                self.send_response(200)
                self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=stereo')
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                with source.ready:
                    source.readers += 1
                try:
                    source.stream(self.wfile, sequence)
                finally:
                    with source.ready:
                        source.readers -= 1
                        if not source.readers:
                            source.pair = None

            def log_message(self, *_args):
                pass

        self.server = ThreadingHTTPServer(('127.0.0.1', port), Handler)
        self.port = self.server.server_port
        self.thread = Thread(target=self.server.serve_forever, kwargs={'poll_interval': .1}, daemon=True)
        self.thread.start()

    def requested(self):
        with self.ready:
            return self.readers > 0 and not self.closed

    def publish(self, pair, mono_ns=None):
        with self.ready:
            self.pair = pair
            self.mono_ns = mono_ns
            self.sequence += 1
            self.ready.notify_all()

    def stream(self, output, sequence):
        try:
            while True:
                with self.ready:
                    available = self.ready.wait_for(lambda: self.closed or self.sequence > sequence, timeout=4)
                    if self.closed or not available:
                        return
                    sequence, pair, mono_ns = self.sequence, self.pair, self.mono_ns
                ok, jpeg = cv2.imencode('.jpg', pair, [cv2.IMWRITE_JPEG_QUALITY, 88])
                if ok:
                    header = f'--stereo\r\nContent-Type: image/jpeg\r\n{capture_headers(mono_ns)}Content-Length: {jpeg.nbytes}\r\n\r\n'
                    output.write(header.encode('ascii'))
                    output.write(jpeg)
                    output.write(b'\r\n')
        except (OSError, cv2.error):
            return

    def close(self):
        with self.ready:
            self.closed = True
            self.ready.notify_all()
        self.server.shutdown()
        self.server.server_close()
        self.thread.join()

    def __enter__(self):
        return self

    def __exit__(self, *_args):
        self.close()
