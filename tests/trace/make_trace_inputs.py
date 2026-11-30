"""Create trace test inputs by cutting a PLIN or changing one record."""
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


def mutate(source,destination,rec,operation):
    if operation not in ('reverse', 'blind', 'nonfinite'):raise ValueError(f'unsupported mutation: {operation}')
    if os.path.realpath(source)==os.path.realpath(destination):raise ValueError('input and output must differ')
    if os.path.lexists(destination):raise FileExistsError(f'output exists: {destination}')
    if rec<0:raise ValueError('negative rec')
    temporary=None
    try:
        with open(source,'rb') as src, tempfile.NamedTemporaryFile(
                dir=os.path.dirname(os.path.abspath(destination)),prefix='.plin-mutate-',delete=False) as out:
            temporary=out.name;head=exact(src,16)
            if head!=b'PLIOIN01'+struct.pack('<II',1,0):raise ValueError('bad PLIN header')
            out.write(head);index=0;previous={};found=False
            while True:
                raw=src.read(24)
                if not raw:break
                if len(raw)!=24:raise ValueError('truncated PLIN record header')
                h=bytearray(raw);kind=h[0]
                if kind not in (1,2,3) or h[1:4]!=bytes(3):raise ValueError('bad PLIN record')
                payload=bytearray(exact(src,struct.unpack_from('<I',h,20)[0]));typ=kind!=1
                stamp=struct.unpack_from('<II',h,12)
                if index==rec:
                    found=True
                    if operation=='reverse':
                        if typ not in previous:raise ValueError('no earlier record of same type')
                        sec,nsec=previous[typ];ns=sec*1000000000+nsec-1000000
                        if ns<0:raise ValueError('negative reversed stamp')
                        sec,nsec=divmod(ns,1000000000)
                        struct.pack_into('<II',h,12,sec,nsec);struct.pack_into('<II',payload,4,sec,nsec)
                    else:
                        if kind!=3:raise ValueError(f'{operation} requires CustomMsg')
                        start=16+struct.unpack_from('<I',payload,12)[0]+20
                        n=struct.unpack_from('<I',payload,start-4)[0]
                        if start+19*n!=len(payload):raise ValueError('CustomMsg points length')
                        for i in range(n):
                            xyz = start + 19*i + 4
                            if operation == 'blind':
                                payload[xyz:xyz+12] = bytes(12)
                            else:
                                # Avia can retain the point by its finite y/z;
                                # the voxel filter rejects its nonfinite x.
                                struct.pack_into('<I', payload, xyz, 0x7fc00000)
                previous[typ]=stamp;out.write(h);out.write(payload);index+=1
            if not found:raise ValueError('rec not found')
        os.chmod(temporary,0o644);os.link(temporary,destination)
    finally:
        if temporary is not None:os.unlink(temporary)


def reverse(source,destination,rec):mutate(source,destination,rec,'reverse')
def blind(source,destination,rec):mutate(source,destination,rec,'blind')
def nonfinite(source,destination,rec):mutate(source,destination,rec,'nonfinite')


if __name__ == '__main__':
    p = argparse.ArgumentParser()
    commands = {'cut': cut, 'reverse': reverse, 'blind': blind, 'nonfinite': nonfinite}
    p.add_argument('command', choices=commands)
    p.add_argument('source')
    p.add_argument('destination')
    p.add_argument('n', type=int)
    a = p.parse_args()
    try:
        commands[a.command](a.source,a.destination,a.n)
    except (ValueError, OSError) as e:
        print(str(e), file=sys.stderr)
        sys.exit(1)
