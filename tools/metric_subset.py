"""从 Zenodo ZIP64 按区间提取一个实拍相机序列。ZipFile 校验每个成员的 CRC。"""
import argparse
import io
import re
from binascii import crc32
from pathlib import Path, PurePosixPath
from urllib.request import Request, urlopen
import zipfile

URL = 'https://zenodo.org/records/7976757/files/METRIC%20dataset.zip?download=1'
SIZE = 25944578404
BLOCK = 8 * 1024 * 1024


class RemoteZip(io.RawIOBase):
    def __init__(self):
        self.pos = 0
        self.start = -1
        self.block = b''

    def seekable(self):
        return True

    def tell(self):
        return self.pos

    def seek(self, offset, whence=0):
        self.pos = (0, self.pos, SIZE)[whence] + offset
        return self.pos

    def read(self, n=-1):
        remaining = SIZE - self.pos
        n = remaining if n < 0 else min(n, remaining)
        output = bytearray()
        while n > 0:
            start = self.pos // BLOCK * BLOCK
            if start != self.start:
                end = min(start + BLOCK, SIZE) - 1
                url = f'{URL}&segment={start}'
                req = Request(url, headers={'Range': f'bytes={start}-{end}'})
                with urlopen(req, timeout=60) as response:
                    if response.status != 206 or response.headers.get('Content-Range') != f'bytes {start}-{end}/{SIZE}':
                        raise RuntimeError('Zenodo range response did not match request')
                    self.block = response.read(end - start + 1)
                if len(self.block) != end - start + 1:
                    raise OSError('Incomplete HTTP range')
                self.start = start
            relative = self.pos - start
            size = min(n, len(self.block) - relative)
            output.extend(self.block[relative:relative + size])
            self.pos += size
            n -= size
        return bytes(output)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--list', action='store_true')
    parser.add_argument('--sequence')
    parser.add_argument('--camera')
    args = parser.parse_args()
    with zipfile.ZipFile(RemoteZip()) as archive:
        if args.list:
            for item in archive.infolist():
                if item.is_dir() or item.filename.lower().endswith(('.yaml', '.yml', '.txt')):
                    print(item.filename)
            return
        if not args.sequence or not args.camera:
            parser.error('provide --sequence and --camera')
        root = args.sequence.rstrip('/') + '/'
        prefixes = (root + args.camera + '/', root + 'GT/')
        entries = [i for i in archive.infolist() if not i.is_dir() and i.filename.startswith(prefixes)]
        if not any(i.filename.lower().endswith('.png') for i in entries):
            raise RuntimeError('Missing real images at requested path')
        print(f'{len(entries)} files, {sum(i.compress_size for i in entries) / 1e6:.1f} MB', flush=True)
        for index, item in enumerate(sorted(entries, key=lambda i: i.header_offset)):
            relative = PurePosixPath(item.filename[len(root):])
            if relative.is_absolute() or any(not re.fullmatch(r'[a-zA-Z0-9_. -]+', part) or part == '..' for part in relative.parts):
                raise RuntimeError('Unsafe ZIP member name')
            dest = Path('data/metric').joinpath(*relative.parts)
            dest.parent.mkdir(parents=True, exist_ok=True)
            if dest.is_file() and dest.stat().st_size == item.file_size and crc32(dest.read_bytes()) == item.CRC:
                continue
            contents = archive.read(item)
            temporary = dest.with_suffix(dest.suffix + '.part')
            temporary.write_bytes(contents)
            temporary.replace(dest)
            if index % 25 == 0:
                print(index + 1, dest, flush=True)


if __name__ == '__main__':
    main()
