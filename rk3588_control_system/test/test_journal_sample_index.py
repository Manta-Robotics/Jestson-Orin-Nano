"""Exact journal sample deduplication, independent of any running logger."""
import csv
import json
from pathlib import Path
import random
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts' / 'experiment_logger'))
from journal_store import SessionStore, _SampleIndex, replace_file


INSTANCE = '0123456789abcdef' * 2


class SampleIndexTest(unittest.TestCase):
    def test_exact_membership_for_sparse_reordered_and_noncanonical_ids(self):
        index, expected = _SampleIndex(), set()
        variants = ['0', '00', '1', '01', '+1', '-1', '1 ', ' 1', '1\n', '\u0661', '1_0',
                    '1023', '1024', '1025', '9' * 20, '9' * 21, '9' * 5000, '', '1/1']
        names = [INSTANCE + '/' + v for v in variants] + [
            INSTANCE.upper() + '/1', 'frame/1', 'other', 'b' * 32 + '/1']
        keys = [(source, name) for source in ('att', 'imu') for name in names]
        random.Random(1234).shuffle(keys)
        for key in keys:
            for candidate in keys:
                self.assertEqual(candidate in index, candidate in expected)
            expected.add(key)
            index.update([key, key])
        self.assertTrue(all(key in index for key in keys))

    def test_tap_ids_are_packed_and_holes_remain_unseen(self):
        index = _SampleIndex()
        index.update(('imu', f'{INSTANCE}/{i}') for i in range(4095, -1, -2))
        self.assertEqual(len(index._pages), 4)
        self.assertFalse(index._other)
        for i in range(4096):
            self.assertEqual(('imu', f'{INSTANCE}/{i}') in index, i % 2 == 1)

    def test_restart_from_legacy_shards_and_failed_commit_preserve_exports(self):
        with tempfile.TemporaryDirectory() as directory:
            config = {'directory': directory, 'rotate_seconds': .01, 'min_free_gb': 0}
            now = 1_000_000_000

            def reopen():
                return SessionStore(config, boot='test', now=lambda: now)

            def sample(seq, suffix, source='att'):
                return {'kind': 'sample', 'epoch': 'node', 'seq': seq,
                        'payload': {'source': source, 'sample_id': INSTANCE + '/' + suffix,
                                    'values': {}, 'meta': {}}}

            def fail_commit(path, data):
                if path.name == 'commit.json':
                    raise OSError('fixture commit failed')
                replace_file(path, data)

            old = reopen()
            old.samples = set()  # Model a session produced by the previous writer.
            old.flush([{'kind': 'ready', 'epoch': 'node'}, sample(1, '1024'), sample(2, '1')])
            now += 20_000_000
            old.flush([sample(3, '01'), sample(4, '1', 'imu')])
            now += 20_000_000
            store = reopen()
            store.open()
            requests = [sample(5, '1024'), sample(6, '1'), sample(7, '01'),
                        sample(8, '1', 'imu'), sample(9, '1023'), sample(10, '1023')]
            with patch('journal_store.replace_file', fail_commit):
                with self.assertRaises(OSError):
                    store.flush(requests)
            self.assertEqual(store.ledger['ack_seq'], 4)
            self.assertNotIn(('att', INSTANCE + '/1023'), store.samples)
            store = reopen()
            store.flush(requests)
            self.assertEqual(store.ledger['ack_seq'], 10)
            self.assertEqual(store.ledger['drop_total'], 0)
            diagnostics = old.directory / 'diagnostics'
            rows = [json.loads(line) for shard in sorted(diagnostics.glob('samples-*.jsonl'))
                    for line in shard.read_text().splitlines()]
            self.assertEqual(rows, [sample(i, suffix, source)['payload'] for i, suffix, source in (
                (1, '1024', 'att'), (2, '1', 'att'), (3, '01', 'att'), (4, '1', 'imu'), (9, '1023', 'att'))])
            for source, suffixes in [('att', ['1024', '1', '01', '1023']), ('imu', ['1'])]:
                ids = []
                for shard in sorted(diagnostics.glob(source + '-*.csv')):
                    with shard.open(newline='') as file:
                        ids.extend(row['sample_id'] for row in csv.DictReader(file))
                self.assertEqual(ids, [INSTANCE + '/' + s for s in suffixes])
