import hashlib
import io
import json
import os
from pathlib import Path
import subprocess
import sys
import tarfile
import tempfile
import unittest
from unittest.mock import patch

import prepare_tum_rgb


TOOL = Path(__file__).with_name('prepare_tum_rgb.py')
SEQUENCE = 'rgbd_dataset_freiburg1_room'
RGB_TXT = b'# original sensor clock\r\n1305031102.175304 rgb/one.png\r\n1305031102.210548   rgb/two.png\r\n'
PNG = bytes.fromhex(
    '89504e470d0a1a0a0000000d4948445200000001000000010802000000907753de'
    '0000000c49444154789c63606060000000040001f61738550000000049454e44ae426082'
)


def sha256(data):
    return hashlib.sha256(data).hexdigest()


class PrepareTumRgbTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name).resolve()
        self.archive = self.root / f'{SEQUENCE}.tgz'
        self.output = self.root / 'prepared'
        self.input_root = self.output / 'input'
        self.dataset = self.input_root / 'datasets' / 'tum' / SEQUENCE

    def write_archive(self, entries):
        with tarfile.open(self.archive, 'w:gz') as archive:
            for name, contents in entries:
                if isinstance(name, tarfile.TarInfo):
                    archive.addfile(name, io.BytesIO(contents) if contents else None)
                else:
                    member = tarfile.TarInfo(name)
                    member.size = len(contents)
                    archive.addfile(member, io.BytesIO(contents))

    def fixture(self, *, rgb_txt=RGB_TXT, second_image=True, groundtruth=True, extras=()):
        entries = [(f'{SEQUENCE}/rgb/one.png', PNG), (f'{SEQUENCE}/rgb.txt', rgb_txt)]
        if second_image:
            entries.append((f'{SEQUENCE}/rgb/two.png', PNG))
        if groundtruth:
            entries.append((f'{SEQUENCE}/groundtruth.txt', b'\xff\x00invalid pose is copied verbatim\r\n'))
        self.write_archive(entries + list(extras))

    def invoke(self, *, output=None, archive=None, digest=None):
        actual = sha256(self.archive.read_bytes())
        result = subprocess.run(
            [sys.executable, '-B', str(TOOL), str(archive or self.archive),
             str(output or self.output), '--archive-sha256', digest or actual],
            capture_output=True, text=True, timeout=10,
        )
        self.assertEqual(sha256(self.archive.read_bytes()), actual)
        return result

    def assert_failure(self, result, reason, *, has_output=True):
        self.assertNotEqual(result.returncode, 0, result.stdout)
        self.assertIn(reason, result.stderr)
        if has_output:
            failure = json.loads((self.output / 'failure.json').read_text(encoding='utf-8'))
            self.assertIn(reason, failure['error'])
            self.assertFalse((self.output / 'provenance.json').exists())
            self.assertFalse(self.input_root.exists())
        else:
            self.assertFalse(self.output.exists())

    def test_isolated_rgb_bytes_and_native_timestamps(self):
        directories = [tarfile.TarInfo(name) for name in ('./', f'./{SEQUENCE}/', f'{SEQUENCE}/rgb/')]
        for directory in directories:
            directory.type = tarfile.DIRTYPE
        self.fixture(extras=[(directory, b'') for directory in directories] + [
            (f'{SEQUENCE}/rgb/unused.png', b'ignored'),
            (f'{SEQUENCE}/depth/one.png', b'ignored'),
            (f'{SEQUENCE}/accelerometer.txt', b'ignored'),
        ])
        result = self.invoke()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual({p.relative_to(self.dataset).as_posix(): p.read_bytes()
                          for p in self.input_root.rglob('*') if p.is_file()},
                         {'rgb.txt': RGB_TXT, 'rgb/one.png': PNG, 'rgb/two.png': PNG})
        self.assertEqual((self.output / 'evaluation' / 'groundtruth.txt').read_bytes(),
                         b'\xff\x00invalid pose is copied verbatim\r\n')
        manifest = json.loads((self.output / 'provenance.json').read_text(encoding='utf-8'))
        self.assertEqual(manifest['frame_count'], 2)
        self.assertEqual(manifest['time_source'], 'official_tum_rgb.txt')
        self.assertEqual(manifest['first_timestamp'], '1305031102.175304')
        self.assertEqual(manifest['last_timestamp'], '1305031102.210548')
        self.assertTrue(manifest['archive_unchanged'])
        self.assertTrue(manifest['input_bytes_preserved'])
        self.assertEqual(manifest['archive_sha256'], sha256(self.archive.read_bytes()))
        expected = {p.relative_to(self.input_root).as_posix(): sha256(p.read_bytes())
                    for p in self.input_root.rglob('*') if p.is_file()}
        self.assertEqual(manifest['input_files_sha256'], expected)

    def test_groundtruth_is_optional(self):
        self.fixture(groundtruth=False)
        result = self.invoke()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertTrue((self.dataset / 'rgb.txt').is_file())
        self.assertFalse((self.output / 'evaluation').exists())

    def test_missing_reference_cannot_be_satisfied_outside_sequence(self):
        self.fixture(second_image=False, extras=[('elsewhere/rgb/two.png', PNG)])
        self.assert_failure(self.invoke(), 'missing RGB member')

    def test_bad_timestamps_paths_and_columns(self):
        failures = [
            (b'nan rgb/one.png\n', 'invalid timestamp'),
            (b'1e999 rgb/one.png\n', 'invalid timestamp'),
            (b'2 rgb/one.png\n1 rgb/two.png\n', 'non-increasing timestamp'),
            (b'2 rgb/one.png\n2.0 rgb/two.png\n', 'non-increasing timestamp'),
            (b'1 rgb/one.png\n2 rgb/one.png\n', 'duplicate RGB reference'),
            (b'1 rgb/one.png\n2 rgb/ONE.png\n', 'duplicate RGB reference'),
            (b'1 rgb/../one.png\n', 'unsafe RGB reference'),
            (b'1 rgb/CON.png\n', 'unsafe RGB reference'),
            (b'1 rgb/one.png hidden\n', 'expected two columns'),
            (b'1\rrgb/one.png\n', 'invalid line ending'),
        ]
        for index, (content, reason) in enumerate(failures):
            with self.subTest(content=content):
                self.output = self.root / f'malformed-index-{index}'
                self.input_root = self.output / 'input'
                self.fixture(rgb_txt=content)
                self.assert_failure(self.invoke(), reason)

    def test_unsafe_and_duplicate_ignored_archive_names_are_rejected(self):
        failures = [('/abspath', 'unsafe archive member path'),
                    ('C:/abspath', 'unsafe archive member path'),
                    (f'{SEQUENCE}/depth/../escape', 'unsafe archive member path'),
                    (f'{SEQUENCE}\\depth\\escape', 'unsafe archive member path'),
                    (f'{SEQUENCE}/rgb.txt', 'duplicate archive member'),
                    (f'./{SEQUENCE}/RGB.TXT', 'duplicate archive member')]
        for index, (name, reason) in enumerate(failures):
            with self.subTest(name=name):
                self.output = self.root / f'unsafe-path-{index}'
                self.input_root = self.output / 'input'
                self.fixture(extras=[(name, b'ignored')])
                self.assert_failure(self.invoke(), reason)

    def test_unsafe_member_types_are_rejected_even_when_ignored(self):
        for member_type in [tarfile.SYMTYPE, tarfile.LNKTYPE, tarfile.FIFOTYPE]:
            with self.subTest(member_type=member_type):
                self.output = self.root / f'bad-type-{member_type.decode()}'
                self.input_root = self.output / 'input'
                member = tarfile.TarInfo(f'{SEQUENCE}/unused')
                member.type = member_type
                member.linkname = '/unrelated'
                self.fixture(extras=[(member, b'')])
                self.assert_failure(self.invoke(), 'unsafe archive member type')

    def test_truncated_gzip_and_non_png_files_are_rejected(self):
        self.fixture()
        self.archive.write_bytes(self.archive.read_bytes()[:-8])
        self.assert_failure(self.invoke(), 'invalid archive')
        self.output = self.root / 'bad-png'
        self.input_root = self.output / 'input'
        self.fixture(second_image=False, extras=[(f'{SEQUENCE}/rgb/two.png', b'not a png')])
        self.assert_failure(self.invoke(), 'missing PNG signature')

    def test_hash_mismatch_keeps_failure_and_retry_cannot_overwrite(self):
        self.fixture()
        self.assert_failure(self.invoke(digest='0' * 64), 'archive SHA-256 mismatch')
        before = (self.output / 'failure.json').read_bytes()
        result = self.invoke()
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('output root already exists', result.stderr)
        self.assertEqual((self.output / 'failure.json').read_bytes(), before)
        self.assertEqual(list(self.output.iterdir()), [self.output / 'failure.json'])

    def test_archive_digest_is_checked_after_copy(self):
        self.fixture()
        before = self.archive.read_bytes()
        original_copy = prepare_tum_rgb.copy_members

        def copy_then_change(*args):
            hashes = original_copy(*args)
            with self.archive.open('r+b') as handle:
                handle.seek(-1, os.SEEK_END)
                handle.write(bytes([before[-1] ^ 1]))
            return hashes

        with patch.object(prepare_tum_rgb, 'copy_members', copy_then_change):
            with self.assertRaisesRegex(ValueError, 'archive SHA-256 mismatch after streaming'):
                prepare_tum_rgb.prepare(self.archive, self.output, sha256(before))
        self.assertEqual((self.dataset / 'rgb.txt').read_bytes(), RGB_TXT)
        self.assertTrue((self.output / 'failure.json').is_file())
        self.assertFalse((self.output / 'provenance.json').exists())

    def test_archive_cannot_also_be_output_root(self):
        self.fixture()
        self.assert_failure(self.invoke(output=self.archive), 'output root already exists',
                            has_output=False)

    def test_linked_archive_and_output_ancestors_are_rejected(self):
        self.fixture()
        alias = self.root / 'alias'
        if os.name == 'nt':
            result = subprocess.run(['cmd.exe', '/d', '/c', 'mklink', '/J', str(alias), str(self.root)],
                                    capture_output=True)
            if result.returncode:
                self.skipTest('junction creation unavailable on this host')
        else:
            alias.symlink_to(self.root, target_is_directory=True)
        self.assert_failure(self.invoke(archive=alias / self.archive.name), 'linked path', has_output=False)
        self.assert_failure(self.invoke(output=alias / self.output.name), 'linked path', has_output=False)
        self.assert_failure(self.invoke(output=alias / '..' / self.output.name),
                            'parent traversal', has_output=False)


if __name__ == '__main__':
    unittest.main()
