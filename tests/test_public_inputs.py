"""Exercise the replay gate with one complete planner from each measurement batch.

Run with python -B tests/test_public_inputs.py. No MATLAB, planning or control replay.
All negative examples use temporary files or in-memory copies.
"""
import json
import sys
import unittest
from hashlib import sha256
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch
from zipfile import ZipFile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'results'))
from replay_inputs import public_index, verify_inputs


def encode(value):
    return json.dumps(value, separators=(',', ':'), allow_nan=False).encode()


class PublicInputs(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.public = public_index()
        cls.groups, cls.index = cls.public
        cls.pairs = {}
        for planner in ('AntiY', 'BetaPark'):
            with ZipFile(ROOT / 'results' / 'evidence' / (planner + '.zip')) as archive:
                cls.pairs[planner] = {name: archive.read(name) for name in archive.namelist()
                                      if name.endswith(('.mat', '.json'))}

    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.work = Path(tmp.name)
        self.native = self.work / 'native'
        self.native.mkdir()

    def extract(self, planner):
        for name, data in self.pairs[planner].items():
            self.assertEqual(name, Path(name).name)
            (self.native / name).write_bytes(data)

    def test_complete_real_inputs(self):
        runs = set()
        for planner in self.pairs:
            with self.subTest(planner=planner):
                self.extract(planner)
                items = verify_inputs(self.work, planner, self.public)
                self.assertEqual(len(items), 12)
                self.assertEqual([x['case_id'] for x in items], list(range(1, 13)))
                for item in items:
                    case = item['case_id']
                    tag = f'{planner}_{case:02}_01'
                    row = self.groups[planner][tag]
                    runs.add(row['run_sha256'])
                    self.assertEqual((item['planner'], item['trial'], item['seed']),
                                     (planner, 1, 261210001 + 100 * case))
                    self.assertEqual(item['mat_hash'], self.index[planner][tag]['mat_sha256'])
                    self.assertEqual(item['meta_hash'], row['metadata_sha256'])
                    self.assertEqual(Path(item['source_file']), self.native.resolve() / (tag + '.mat'))
                for name in self.pairs[planner]:
                    (self.native / name).unlink()
        self.assertEqual(len(runs), 2)

    def test_incomplete_extra_or_mixed_scope(self):
        self.extract('AntiY')
        # A full-campaign request cannot silently accept one complete planner.
        with self.assertRaises(ValueError):
            verify_inputs(self.work, public=self.public)
        with self.assertRaises(ValueError):
            verify_inputs(self.work, 'not_registered', self.public)
        file = self.native / 'AntiY_12_01.mat'
        file.unlink()
        with self.assertRaises(ValueError):
            verify_inputs(self.work, 'AntiY', self.public)
        self.extract('AntiY')
        self.extract('BetaPark')
        with self.assertRaises(ValueError):
            verify_inputs(self.work, 'AntiY', self.public)

    def test_same_size_mat_replacement(self):
        self.extract('BetaPark')
        path = self.native / 'BetaPark_02_01.mat'
        data = bytearray(path.read_bytes())
        data[-1] ^= 1
        path.write_bytes(data)
        with self.assertRaises(ValueError):
            verify_inputs(self.work, 'BetaPark', self.public)

    def test_metadata_identity_beyond_file_digest(self):
        self.extract('BetaPark')
        tag = 'BetaPark_01_01'
        original = self.groups['BetaPark'][tag]
        foreign = self.groups['AntiY']['AntiY_01_01']
        path = self.native / (tag + '.json')
        for key, value in (
            ('frozen_manifest_sha256', foreign['frozen_manifest_sha256']),
            ('planner_source_sha256', 'e' * 64),
            ('serialized_mat_sha256', '0' * 64),
            ('configuration_id', 'unknown'),
            ('seed', original['seed'] + 1),
            ('seed', None),
        ):
            with self.subTest(key=key, value=value):
                meta = json.loads(self.pairs['BetaPark'][path.name])
                if value is None:
                    del meta[key]
                else:
                    meta[key] = value
                data = encode(meta)
                path.write_bytes(data)
                with self.assertRaises(ValueError):
                    verify_inputs(self.work, 'BetaPark', self.public)
                # Even a recomputed file hash must not hide a field mismatch.
                mod = dict(original, metadata_sha256=sha256(data).hexdigest())
                groups = dict(self.groups, BetaPark={**self.groups['BetaPark'], tag: mod})
                with self.assertRaises((ValueError, KeyError)):
                    verify_inputs(self.work, 'BetaPark', (groups, self.index))

    def test_rehashed_ledger_cannot_reassign_a_trial(self):
        ledger = ROOT / 'results' / 'trials400.json'
        manifest = ROOT / 'results' / 'release_manifest.json'
        index = ROOT / 'results' / 'evidence' / 'portable_index.json'
        sha_file = ROOT / 'SHA256SUMS'
        original = json.loads(ledger.read_bytes())
        i = next(i for i, r in enumerate(original) if r['planner'] == 'AntiY')
        other = self.groups['BetaPark']['BetaPark_01_01']
        read_bytes, read_text = Path.read_bytes, Path.read_text
        for key, value in (
            ('run_sha256', other['run_sha256']),
            ('frozen_manifest_sha256', other['frozen_manifest_sha256']),
            ('planner_source_sha256', 'b' * 64),
            ('seed', original[i]['seed'] + 1),
        ):
            with self.subTest(field=key):
                rows = original.copy()
                rows[i] = {**rows[i], key: value}
                data = encode(rows)
                stamp = sha256(data).hexdigest()
                report, table = json.loads(manifest.read_bytes()), json.loads(index.read_bytes())
                report['complete']['trials_sha256'] = table['trials_sha256'] = stamp
                changed = {ledger: data, manifest: encode(report), index: encode(table)}
                sums = sha_file.read_text()
                for path, blob in changed.items():
                    old = sha256(path.read_bytes()).hexdigest()
                    sums = sums.replace(old, sha256(blob).hexdigest())

                def read_file(path):
                    return changed[path] if path in changed else read_bytes(path)

                def read_sums(path, *args, **kwargs):
                    return sums if path == sha_file else read_text(path, *args, **kwargs)

                # Keep the actual frozen source archive and policy fingerprints.
                # Only the test ledger and its outer checksums are overridden.
                reason = 'measurement identity' if key != 'seed' else 'identity'
                with patch.object(Path, 'read_bytes', read_file), patch.object(Path, 'read_text', read_sums):
                    with self.assertRaisesRegex(ValueError, reason):
                        public_index()


if __name__ == '__main__':
    unittest.main()
