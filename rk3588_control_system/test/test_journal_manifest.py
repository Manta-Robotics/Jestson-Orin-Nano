"""Reduce redundant metadata writes without deduplicating commits."""
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1] / 'scripts' / 'experiment_logger'))
import journal_store as js

class ManifestChecks(unittest.TestCase):
    def setUp(self):
        tmp=tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.s=js.SessionStore({'directory':tmp.name,'min_free_gb':0},boot='fixture')
        self.s.open()
        self.p=self.s.directory/'manifest.json'

    def test_identical_commit_metadata_only(self):
        s=self.s
        s.flush([dict(kind='ready',epoch='fixture',first_seq=1,session_first_seq=1)])
        with patch.object(js,'replace_file',wraps=js.replace_file) as write:
            for n in range(12):
                s.flush([dict(kind='overview',epoch='fixture',seq=n+1,
                              payload=dict(row_no=n,mono_ns=str(s.now())))])
            names=[c.args[0].name for c in write.call_args_list]
            self.assertEqual(names.count('commit.json'),12)
            self.assertEqual(names.count('manifest.json'),0)
            self.assertEqual(js.read_json(self.p.parent/'commit.json')['ack_seq'],12)
            s.flush([], extra_drops=1)
            self.assertEqual(js.read_json(self.p)['gaps'],s.ledger['gaps'])
            self.assertEqual(s.ledger['drop_total'],1)
            s.manifest['calibration']={'v':1}
            s.write_manifest()
            self.assertEqual(js.read_json(self.p)['calibration'],{'v':1})
            self.assertEqual(write.call_args_list[-1].args[0],self.p)
            s.finish('complete')
            self.assertEqual(js.read_json(self.p)['status'],'complete')

    def test_stale_or_removed_file_is_recreated(self):
        expected=self.p.read_bytes()
        self.p.write_bytes(b' ' * len(expected))
        self.s.write_manifest()
        self.assertEqual(self.p.read_bytes(),expected)
        self.p.unlink()
        self.s.write_manifest()
        self.assertEqual(self.p.read_bytes(),expected)

    def test_sync_failure_does_not_authorize_skip(self):
        self.s.manifest['new']=1
        with patch.object(js,'sync_directory',side_effect=OSError('fixture')):
            with self.assertRaises(OSError):
                self.s.write_manifest()
        with patch.object(js,'replace_file',wraps=js.replace_file) as write:
            self.s.write_manifest()
            self.s.write_manifest()
            write.assert_called_once()
