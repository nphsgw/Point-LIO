"""Cut a PLIN at the Nth LiDAR record, preserving every byte and record order."""
import argparse
import os
import struct
import sys
import tempfile


def exact(f, n):
    b = f.read(n)
    if len(b) != n:
        raise ValueError('truncated PLIN')
    return b


def cut(source, destination, n):
    if n < 1:
        raise ValueError('N must be positive')
    if os.path.realpath(source) == os.path.realpath(destination):
        raise ValueError('input and output must differ')
    if os.path.lexists(destination):
        raise FileExistsError(f'output exists: {destination}')
    temporary = None
    try:
        with open(source, 'rb') as src:
            head = exact(src, 16)
            if head != b'PLIOIN01' + struct.pack('<II', 1, 0):
                raise ValueError('bad PLIN header')
            with tempfile.NamedTemporaryFile(dir=os.path.dirname(os.path.abspath(destination)),
                                             prefix='.plin-cut-', delete=False) as out:
                temporary = out.name
                out.write(head)
                lidar = 0
                while lidar < n:
                    h = src.read(24)
                    if not h:
                        raise ValueError(f'LiDAR レコードが {n} 件ない (found {lidar})')
                    if len(h) != 24:
                        raise ValueError('truncated PLIN record header')
                    if h[0] not in (1, 2, 3) or h[1:4] != bytes(3):
                        raise ValueError('bad PLIN record')
                    out.write(h)
                    length = struct.unpack_from('<I', h, 20)[0]
                    while length:
                        b = exact(src, min(length, 1024*1024))
                        out.write(b)
                        length -= len(b)
                    lidar += h[0] != 1
        # Same-directory hard link publishes the complete file atomically and
        # refuses an existing destination, including a concurrent creator.
        # Keep the completed input readable from the host after a Docker cut.
        os.chmod(temporary, 0o644)
        os.link(temporary, destination)
    finally:
        if temporary is not None:
            os.unlink(temporary)


if __name__ == '__main__':
    p = argparse.ArgumentParser()
    p.add_argument('command', choices=['cut'])
    p.add_argument('source')
    p.add_argument('destination')
    p.add_argument('n', type=int)
    a = p.parse_args()
    try:
        cut(a.source, a.destination, a.n)
    except (ValueError, OSError) as e:
        print(str(e), file=sys.stderr)
        sys.exit(1)
