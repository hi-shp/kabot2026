"""Decrypt a Jetson snapshot with its separately stored 256-bit key."""
import argparse
import hashlib
import io
import json
from pathlib import Path
import tarfile
from cryptography.hazmat.primitives.ciphers import Cipher, algorithms, modes


def decrypted_chunks(parts_dir, parts, key):
    for part in parts:
        path = parts_dir / part['name']
        digest = hashlib.sha256()
        with path.open('rb') as stream:
            while chunk := stream.read(1024 * 1024):
                digest.update(chunk)
        if path.stat().st_size != part['bytes'] or digest.hexdigest() != part['sha256']:
            raise ValueError('Damaged or incomplete part: ' + path.name)
        with path.open('rb') as stream:
            header = stream.read(16)
            if header[:4] != b'WTB1':
                raise ValueError('Unknown archive format')
            stream.seek(-16, 2); tag = stream.read(16); stream.seek(16)
            decryptor = Cipher(algorithms.AES(key), modes.GCM(header[4:], tag)).decryptor()
            remaining = part['bytes'] - 32
            while remaining:
                data = stream.read(min(1024 * 1024, remaining))
                if not data:
                    raise EOFError(path.name)
                remaining -= len(data)
                yield decryptor.update(data)
            yield decryptor.finalize()


class ChunkStream(io.RawIOBase):
    def __init__(self, iterator):
        self.iterator = iter(iterator)
        self.pending = b''
    def readable(self):
        return True
    def readinto(self, buffer):
        while not self.pending:
            try:
                self.pending = next(self.iterator)
            except StopIteration:
                return 0
        count = min(len(buffer), len(self.pending))
        buffer[:count] = self.pending[:count]
        self.pending = self.pending[count:]
        return count


def verify(parts_dir, parts, key):
    observed = {}
    manifest = None
    raw = ChunkStream(decrypted_chunks(parts_dir, parts, key))
    with io.BufferedReader(raw) as stream:
        with tarfile.open(fileobj=stream, mode='r|gz') as archive:
            for member in archive:
                if member.name == 'BACKUP_MANIFEST.json':
                    manifest = json.load(archive.extractfile(member))
                elif member.isfile():
                    digest = hashlib.sha256(); size = 0
                    with archive.extractfile(member) as source:
                        while data := source.read(1024 * 1024):
                            digest.update(data); size += len(data)
                    observed[member.name] = dict(size=size, sha256=digest.hexdigest())
                elif member.issym():
                    observed[member.name] = dict(link=member.linkname)
        # Finish GCM authentication, including data buffered beyond tar EOF.
        while stream.read(1024 * 1024):
            pass
    if manifest is None:
        raise ValueError('Missing completion manifest')
    for entry in manifest['files']:
        expected = {k: entry[k] for k in ('size', 'sha256', 'link') if k in entry}
        if observed.pop(entry['path'], None) != expected:
            raise ValueError('File hash mismatch: ' + entry['path'])
    if observed:
        raise ValueError('Unlisted files in archive')
    return manifest


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--parts', type=Path, required=True, help='Directory containing encrypted assets')
    parser.add_argument('--manifest', type=Path, required=True, help='Public backup.json or local parts.json')
    parser.add_argument('--key-file', type=Path, required=True)
    parser.add_argument('--output', type=Path, help='Write a verified .tar.gz for extraction')
    parser.add_argument('--inventory', type=Path, help='Save the private file inventory locally')
    args = parser.parse_args()
    metadata = json.loads(args.manifest.read_text(encoding='utf-8'))
    parts = metadata if isinstance(metadata, list) else metadata['parts']
    key = bytes.fromhex(args.key_file.read_text().strip())
    manifest = verify(args.parts, parts, key)
    if args.inventory:
        args.inventory.write_text(json.dumps(manifest, ensure_ascii=False, indent=2), encoding='utf-8')
    print('Verified files:', len(manifest['files']), 'Unreadable files:', len(manifest['errors']))
    if args.output:
        with args.output.open('xb') as stream:
            for data in decrypted_chunks(args.parts, parts, key):
                stream.write(data)
        print('Verified archive written:', args.output)


if __name__ == '__main__':
    main()
