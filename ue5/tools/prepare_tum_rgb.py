"""Prepare a byte-preserving RGB-only R1 view of the TUM fr1/room archive."""

import argparse
import gzip
import hashlib
import json
import math
import os
from pathlib import Path
import re
import stat
import tarfile
import zlib


SEQUENCE = 'rgbd_dataset_freiburg1_room'
DATASET = Path('datasets', 'tum', SEQUENCE)
MAX_ARCHIVE_BYTES = 2 * 1024**3
MAX_TAR_BYTES = 4 * 1024**3
MAX_RGB_BYTES = 2 * 1024**3
MAX_IMAGE_BYTES = 16 * 1024**2
MAX_INDEX_BYTES = 1024**2
MAX_GT_BYTES = 16 * 1024**2
MAX_MEMBERS = 25_000
CHUNK = 1024**2
TAR_END = bytes(tarfile.BLOCKSIZE)
PNG_SIGNATURE = b'\x89PNG\r\n\x1a\n'
REGULAR_TYPES = (tarfile.REGTYPE, tarfile.AREGTYPE)
RGB_PATH = re.compile(r'rgb/[a-zA-Z0-9][a-zA-Z0-9_.-]{0,127}\.png')
TIMESTAMP = re.compile(r'[+-]?(?:[0-9]+(?:\.[0-9]*)?|\.[0-9]+)(?:[eE][+-]?[0-9]+)?')
INVALID_COMPONENT = re.compile(r'[\x00-\x1f\x7f<>:"\\|?*]')
WINDOWS_DEVICE = re.compile(r'CON|PRN|AUX|NUL|COM[0-9¹²³]|LPT[0-9¹²³]', re.IGNORECASE)


def safe_component(name):
    return (bool(name) and not name.endswith((' ', '.'))
            and not INVALID_COMPONENT.search(name)
            and not WINDOWS_DEVICE.fullmatch(name.split('.', 1)[0].rstrip()))


def absolute_path(path):
    path = Path(path)
    if '..' in path.parts:
        raise ValueError('parent traversal is forbidden in local paths')
    path = path.absolute()
    if os.name == 'nt' and any(not safe_component(part) for part in path.parts[1:]):
        raise ValueError('unsafe local path component')
    return path


def unlinked_stat(path, *, allow_missing=False):
    # Inspect each original component before any operation that follows links.
    for node in (*reversed(path.parents), path):
        try:
            info = node.lstat()
        except FileNotFoundError:
            if node == path and allow_missing:
                return None
            raise
        if (stat.S_ISLNK(info.st_mode)
                or getattr(info, 'st_file_attributes', 0) & stat.FILE_ATTRIBUTE_REPARSE_POINT):
            raise ValueError(f'linked path is forbidden: {node}')
    return info


def archive_digest(source, path):
    info = os.fstat(source.fileno())
    if (not os.path.samestat(info, unlinked_stat(path))
            or not 0 < info.st_size <= MAX_ARCHIVE_BYTES):
        raise ValueError('archive path changed or archive size is outside the limit')
    source.seek(0)
    digest = hashlib.sha256()
    size = 0
    while chunk := source.read(CHUNK):
        size += len(chunk)
        if size > MAX_ARCHIVE_BYTES:
            raise ValueError('archive exceeds compressed byte limit')
        digest.update(chunk)
    if size != info.st_size or not os.path.samestat(info, unlinked_stat(path)):
        raise ValueError('archive changed while hashing')
    source.seek(0)
    return digest.hexdigest()


class BoundedTarStream(gzip.GzipFile):
    """Bound tarfile's seeks and reads, including extended tar headers."""

    last_read = b''

    def read(self, size=-1):
        if not 0 <= size <= CHUNK or self.tell() + size > MAX_TAR_BYTES + CHUNK:
            raise ValueError('tar read exceeds the byte limit')
        self.last_read = super().read(size)
        if self.tell() > MAX_TAR_BYTES:
            raise ValueError('tar exceeds the expanded byte limit')
        return self.last_read

    def seek(self, offset, whence=os.SEEK_SET):
        if whence == os.SEEK_CUR and offset == 0:
            return super().seek(offset, whence)
        if whence != os.SEEK_SET or not 0 <= offset <= MAX_TAR_BYTES:
            raise ValueError('tar seek exceeds the byte limit')
        return super().seek(offset, whence)


def scan_archive(source, visit):
    source.seek(0)
    seen = set()
    try:
        with BoundedTarStream(fileobj=source, mode='rb') as expanded:
            with tarfile.open(fileobj=expanded, mode='r:') as archive:
                for member in archive:
                    name = member.name.removeprefix('./')
                    root_directory = name == '.' and member.isdir()
                    if not root_directory and not all(safe_component(part) for part in name.split('/')):
                        raise ValueError('unsafe archive member path')
                    if name.casefold() in seen:
                        raise ValueError(f'duplicate archive member: {name}')
                    seen.add(name.casefold())
                    if len(seen) > MAX_MEMBERS:
                        raise ValueError('archive exceeds the member count limit')
                    if member.isdir() and member.size == 0:
                        continue
                    if member.type not in REGULAR_TYPES or member.sparse is not None or member.size < 0:
                        raise ValueError(f'unsafe archive member type: {name}')
                    visit(archive, member, name)
            # tarfile may stop on a malformed late header. Require the two zero
            # end blocks, then drain gzip to validate its trailer and padding.
            if expanded.last_read != TAR_END or expanded.read(len(TAR_END)) != TAR_END:
                raise ValueError('invalid archive: missing tar end blocks')
            while padding := expanded.read(CHUNK):
                if padding.strip(b'\0'):
                    raise ValueError('invalid archive: data after tar end blocks')
    except (tarfile.TarError, EOFError, gzip.BadGzipFile, zlib.error, RecursionError) as exc:
        raise ValueError(f'invalid archive: {exc}') from exc


def parse_rgb_index(raw):
    clock_tokens = []
    relative_paths = []
    path_keys = set()
    previous = -math.inf
    for number, line in enumerate(raw.decode('utf-8').split('\n'), 1):
        line = line.removesuffix('\r').strip(' \t')
        if '\r' in line:
            raise ValueError(f'rgb.txt line {number}: invalid line ending')
        if not line or line.startswith('#'):
            continue
        fields = re.split(r'[ \t]+', line)
        if len(fields) != 2:
            raise ValueError(f'rgb.txt line {number}: expected two columns')
        token, path = fields
        if not TIMESTAMP.fullmatch(token) or not math.isfinite(timestamp := float(token)):
            raise ValueError(f'rgb.txt line {number}: invalid timestamp')
        if timestamp <= previous:
            raise ValueError(f'rgb.txt line {number}: non-increasing timestamp')
        if not RGB_PATH.fullmatch(path) or not safe_component(path.split('/')[1]):
            raise ValueError(f'rgb.txt line {number}: unsafe RGB reference')
        if path.casefold() in path_keys:
            raise ValueError(f'rgb.txt line {number}: duplicate RGB reference')
        previous = timestamp
        clock_tokens.append(token)
        relative_paths.append(path)
        path_keys.add(path.casefold())
    if not relative_paths:
        raise ValueError('rgb.txt contains no RGB frames')
    return clock_tokens, relative_paths


def preflight(source):
    index = None
    images = {}
    groundtruth_size = None

    def inspect(archive, member, name):
        nonlocal index, groundtruth_size
        relative = name.removeprefix(f'{SEQUENCE}/')
        if relative == name:
            return
        if relative == 'rgb.txt':
            if not 0 < member.size <= MAX_INDEX_BYTES:
                raise ValueError('rgb.txt exceeds size limits or is empty')
            with archive.extractfile(member) as raw:
                index = raw.read(member.size)
            if len(index) != member.size:
                raise ValueError('short rgb.txt data')
        elif RGB_PATH.fullmatch(relative):
            with archive.extractfile(member) as raw:
                images[relative] = (member.size, raw.read(len(PNG_SIGNATURE)))
        elif relative == 'groundtruth.txt':
            groundtruth_size = member.size

    scan_archive(source, inspect)
    if index is None:
        raise ValueError(f'missing rgb.txt under {SEQUENCE}')
    clock_tokens, rgb_paths = parse_rgb_index(index)
    allowed = {'rgb.txt': len(index)}
    for path in rgb_paths:
        if path not in images:
            raise ValueError(f'missing RGB member: {path}')
        size, signature = images[path]
        if signature != PNG_SIGNATURE:
            raise ValueError(f'missing PNG signature: {path}')
        if size > MAX_IMAGE_BYTES:
            raise ValueError(f'RGB member exceeds size limit: {path}')
        allowed[path] = size
    if sum(allowed.values()) > MAX_RGB_BYTES:
        raise ValueError('RGB files exceed aggregate byte limit')
    if groundtruth_size is not None:
        if groundtruth_size > MAX_GT_BYTES:
            raise ValueError('evaluation groundtruth.txt exceeds size limit')
        allowed['groundtruth.txt'] = groundtruth_size
    return allowed, clock_tokens


def copy_members(source, output, allowed):
    dataset = output / 'input' / DATASET
    (dataset / 'rgb').mkdir(parents=True)
    if 'groundtruth.txt' in allowed:
        (output / 'evaluation').mkdir()
    hashes = {}

    def copy(archive, member, name):
        relative = name.removeprefix(f'{SEQUENCE}/')
        if relative == name or relative not in allowed:
            return
        if member.size != allowed[relative]:
            raise ValueError(f'archive member changed during streaming: {name}')
        if relative == 'groundtruth.txt':
            destination = output / 'evaluation' / relative
        else:
            destination = dataset / relative
        unlinked_stat(destination.parent)
        digest = hashlib.sha256()
        bytes_left = member.size
        with archive.extractfile(member) as raw, destination.open('xb') as saved:
            while bytes_left:
                chunk = raw.read(min(CHUNK, bytes_left))
                if not chunk:
                    raise ValueError(f'short archive member data: {name}')
                saved.write(chunk)
                digest.update(chunk)
                bytes_left -= len(chunk)
        hashes[relative] = digest.hexdigest()

    scan_archive(source, copy)
    if hashes.keys() != allowed.keys():
        raise ValueError('missing archive members during streaming')
    return hashes


def write_json(path, record):
    unlinked_stat(path.parent)
    with path.open('x', encoding='utf-8', newline='\n') as handle:
        json.dump(record, handle, indent=2, sort_keys=True)
        handle.write('\n')


def prepare(archive_path, output, expected):
    if not re.fullmatch('[a-fA-F0-9]{64}', expected):
        raise ValueError('--archive-sha256 must contain exactly 64 hexadecimal digits')
    expected = expected.lower()
    archive_path, output = absolute_path(archive_path), absolute_path(output)
    if unlinked_stat(output, allow_missing=True) is not None:
        raise ValueError(f'output root already exists: {output}')
    initial = unlinked_stat(archive_path)
    if not stat.S_ISREG(initial.st_mode):
        raise ValueError('archive path must refer to a regular file')

    output.mkdir(exist_ok=False)
    try:
        with archive_path.open('rb') as source:
            if not os.path.samestat(initial, os.fstat(source.fileno())):
                raise ValueError('archive changed before streaming')
            actual = archive_digest(source, archive_path)
            if actual != expected:
                raise ValueError(f'archive SHA-256 mismatch before streaming: {actual}')
            try:
                allowed, clock_tokens = preflight(source)
                hashes = copy_members(source, output, allowed)
            finally:
                final = archive_digest(source, archive_path)
                if final != expected:
                    raise ValueError(f'archive SHA-256 mismatch after streaming: {final}')

        groundtruth_hash = hashes.pop('groundtruth.txt', None)
        manifest = {
            'schema_version': 1,
            'archive_filename': archive_path.name,
            'archive_sha256': actual,
            'archive_sha256_source': 'caller_supplied_local_download_receipt',
            'archive_unchanged': True,
            'dataset_input_path': (Path('input') / DATASET).as_posix(),
            'input_bytes_preserved': True,
            'input_files_sha256': {(DATASET / key).as_posix(): value for key, value in hashes.items()},
            'frame_count': len(clock_tokens),
            'time_source': 'official_tum_rgb.txt',
            'first_timestamp': clock_tokens[0],
            'last_timestamp': clock_tokens[-1],
        }
        if groundtruth_hash is not None:
            manifest['evaluation_groundtruth_sha256'] = groundtruth_hash
        write_json(output / 'provenance.json', manifest)
        return manifest
    except (ValueError, OSError) as exc:
        write_json(output / 'failure.json', {'status': 'failed', 'error': str(exc),
                                           'expected_archive_sha256': expected})
        raise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('archive', type=Path, help='official TUM fr1/room .tgz kept read-only')
    parser.add_argument('output', type=Path, help='new output directory with an existing parent')
    parser.add_argument('--archive-sha256', required=True, help='SHA-256 from the local download receipt')
    args = parser.parse_args()
    try:
        result = prepare(args.archive, args.output, args.archive_sha256)
    except (ValueError, OSError) as exc:
        parser.exit(1, f'{parser.prog}: {exc}\n')
    print(f"Prepared {result['frame_count']} RGB frames. Provenance: {args.output / 'provenance.json'}")


if __name__ == '__main__':
    main()
