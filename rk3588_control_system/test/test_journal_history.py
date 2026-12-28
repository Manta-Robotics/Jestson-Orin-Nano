"""History download and empty alignment regressions with synthetic data only."""
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts' / 'experiment_logger'))
import history_query as history
from journal_store import FILES, SessionStore, csv_bytes


class JournalHistoryTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        store = SessionStore({'directory': temp.name, 'min_free_gb': 0}, boot='test')
        store.flush([{'kind': 'ready', 'epoch': 'node'}])
        self.session = history.load_session(temp.name, store.session)

    def test_header_only_never_builds_timeline_and_persists_same_bytes(self):
        expected = csv_bytes(self.session['schema']['video'], (), header=True)
        clip = {'clip_id': 'test', 'frames': [], 'gaps': [], 'index_state': 'ready'}
        with patch.object(history, 'Timeline', side_effect=AssertionError):
            self.assertEqual(history.export_video(self.session, []), expected)
            self.assertEqual(history.export_video(self.session, [clip], persist=True), expected)
        directory = self.session['directory']
        self.assertEqual((directory / FILES['video']).read_bytes(), expected)
        manifest = json.loads((directory / 'manifest.json').read_bytes())
        self.assertEqual(manifest['clips'], [{'clip_id': 'test', 'index_state': 'ready'}])

    def test_empty_index_errors_survive(self):
        for state, error in [('none', 'INDEX_BUILDING'), ('building', 'INDEX_BUILDING'), ('failed', 'INDEX_FAILED')]:
            with self.assertRaises(history.HistoryError) as caught:
                history.export_video(self.session, [{'index_state': state, 'frames': []}])
            self.assertEqual((caught.exception.status, caught.exception.code), (409, error))

    def test_commit_boundary_and_bounded_reads(self):
        table = self.session['directory'] / FILES['overview']
        content = b'col\r\n' + b'1234\r\n' * 60000
        self.session['offsets'][table.name] = len(content)
        table.write_bytes(content + b'uncommitted\r\n')
        self.assertEqual(history.download(self.session, [], 'overview'), content)
        source, size = history._open_download(self.session, [], 'overview')
        with source, patch.object(source, 'read', wraps=source.read) as read:
            wire = io.BytesIO()
            history._send_download(source, size, table.name, wire)
            self.assertTrue(all(0 < call.args[0] <= 65536 for call in read.call_args_list))
        metadata, csv = wire.getvalue().split(b'\n', 1)
        self.assertEqual(json.loads(metadata)['data'], {'csv': table.name, 'bytes': len(content)})
        self.assertEqual(csv, content)

    def test_short_before_open_and_during_stream(self):
        name = FILES['events']
        (self.session['directory'] / name).write_bytes(b'abc')
        self.session['offsets'][name] = 4
        with self.assertRaises(OSError):
            history._open_download(self.session, [], 'events')
        wire = io.BytesIO()
        with self.assertRaises(OSError):
            history._send_download(io.BytesIO(b'abc'), 4, name, wire)
        self.assertEqual(wire.getvalue().split(b'\n', 1)[1], b'abc')
        with self.assertRaises(history.HistoryError) as caught:
            history.download(self.session, [], 'missing')
        self.assertEqual(caught.exception.status, 404)
