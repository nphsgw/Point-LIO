"""Independent wire-format expectations; C++ fixtures explicitly selected by --fixtures."""
import argparse
import io
import os
from pathlib import Path
import struct
import unittest
import subprocess
import sys
import re
import tempfile
import make_trace_inputs as inputs
import trace_format as tf

# https://github.com/Cyan4973/xxHash/blob/v0.8.2/tests/sanity_test_vectors.h
# v0.8.2 bbb27a5efb85b92a0486cf361a8635715a53f6ba, lines
# 8357,8359,8367,8391,8421,8483,8485,8557. Input generator: cli/xsum_sanity_check.c:46-56.
VECTORS = [(0, 0xEF46DB3751D8E999), (1, 0xE934A84ADB052768),
           (5, 0x9B046FB1397F09A5), (17, 0x0D39A2D051A30C2C),
           (32, 0x18B216492BB44B70), (64, 0xEF558F8ACAC2B5CD), (63, 0xA9EFBE0FA0F3F4E7),
           (100, 0x4BFE019CD91D9EA4)]
NONE = 0xffffffff

def string(s):
    b = s.encode(); return struct.pack('<I', len(b)) + b

def header(mode=0):
    return (b'PLTRACE\0' + struct.pack('<I', 6) + bytes((mode,0)) + string('a'*40)
            + b'\0' + string('V0') + string('g++ test') + string('sha256:'+'b'*64)
            + string('1') + string('test CPU') + bytes.fromhex('c'*64+'d'*64)
            + struct.pack('<II', 64, 100))

def record(stage=255, kind=3, call=0, frame=NONE, grp=NONE, payload=b'\0'+bytes(4)):
    return struct.pack('<BBIIII', stage, kind, call, frame, grp, len(payload)) + payload

class HashTests(unittest.TestCase):
    def test_reference(self):
        gen = 2654435761; b = bytearray()
        for _ in range(100):
            b.append(gen >> 56); gen = gen * 11400714785074694797 & ((1 << 64)-1)
        for n, expected in VECTORS:
            with self.subTest(length=n):
                self.assertEqual(tf.xxhash64(b[:n]), expected)
                if n:
                    changed = b[:n]; changed[0] ^= 1
                    self.assertNotEqual(tf.xxhash64(changed), expected)

class FormatTests(unittest.TestCase):
    def check(self, b):
        return tf.check(io.BytesIO(b))

    def test_valid(self):
        self.check(header()+record())
        self.check(header(1)+record(stage=1, call=4, payload=b'x'*336)
                   +record(call=9, payload=b'\0'+struct.pack('<I', 1)))
        self.check(header(1)+record(call=NONE, payload=b'\2'+bytes(4)))

    def test_full_calls_start_at_zero_and_are_contiguous(self):
        records=[record(stage=1,call=i,payload=b'x') for i in range(3)]
        good=header()+b''.join(records)+record(call=3,payload=struct.pack('<BI',0,3))
        self.check(good)
        # Adjust the terminal count so a missing call cannot be caught by count alone.
        missing=header()+records[0]+records[2]+record(call=3,payload=struct.pack('<BI',0,2))
        skipped_end=header()+b''.join(records)+record(call=4,payload=struct.pack('<BI',0,3))
        for bad in (missing,skipped_end,header()+record(call=1),
                    header()+record(stage=1,call=1)+record(call=2,payload=struct.pack('<BI',0,1))):
            with self.subTest(data=bad[-30:]):
                with self.assertRaisesRegex(ValueError,'call'): self.check(bad)

    def test_corrupt(self):
        good = header()+record()
        cases = [b'X'+good[1:], good[:8]+struct.pack('<I', 5)+good[12:],
                 good[:-1], header(), good+b'X', header()+record(payload=b'\0'),
                 header()+record(payload=b'\0'+struct.pack('<I', 1)),
                 header()+record(kind=1), header()+record(frame=0), header()+record(grp=0),
                 header()+record(payload=b'\3'+bytes(4)), header()+record(call=NONE),
                 header()+record(stage=1, call=NONE)+record(call=NONE,payload=b'\2'+struct.pack('<I',1)),
                 header()+record(stage=1,call=1)+record(call=1,payload=b'\0'+struct.pack('<I',1)),
                 header()+record(stage=1,call=2)+record(call=1,payload=b'\0'+struct.pack('<I',1))]
        for bad in cases:
            with self.subTest(data=bad[-30:]):
                with self.assertRaises(ValueError): self.check(bad)
        # Mutate every constrained header field independently.
        for before, after in [(b'a'*40,b'A'*40), (b'V0',b'V1'), (b'sha256:',b'SHA256:'),
                              (b'g++ test', b'g++ tes\n')]:
            with self.assertRaises(ValueError): self.check(good.replace(before, after, 1))
        for offset in (12, 13, 58):  # mode, writer, dirty
            bad=bytearray(good); bad[offset]=2
            with self.assertRaises(ValueError): self.check(bad)
        for bad in [header()[:-8]+struct.pack('<II',0,100)+record(),
                    header()[:-8]+struct.pack('<II',64,99)+record(),
                    header().replace(string('test CPU'),struct.pack('<I',1)+b'\xff')+record()]:
            with self.assertRaises(ValueError): self.check(bad)


class InputCutTests(unittest.TestCase):
    def source(self, directory):
        path=Path(directory)/'input.plin'
        lidar=struct.pack('<B3xIIIII',3,1,0,1,0,3)+b'xyz'
        path.write_bytes(b'PLIOIN01'+struct.pack('<II',1,0)+lidar)
        return path

    def test_short_input_leaves_no_partial_output(self):
        with tempfile.TemporaryDirectory() as d:
            source=self.source(d); dest=Path(d)/'cut.plin'
            with self.assertRaisesRegex(ValueError,'LiDAR.*2'):
                inputs.cut(source,dest,2)
            self.assertFalse(dest.exists())
            self.assertEqual(sorted(p.name for p in Path(d).iterdir()),['input.plin'])

    def test_existing_output_is_not_overwritten(self):
        with tempfile.TemporaryDirectory() as d:
            source=self.source(d); dest=Path(d)/'cut.plin'; dest.write_bytes(b'keep')
            with self.assertRaises(FileExistsError): inputs.cut(source,dest,1)
            self.assertEqual(dest.read_bytes(),b'keep')
            self.assertEqual(sorted(p.name for p in Path(d).iterdir()),['cut.plin','input.plin'])

    def test_success_is_exact_prefix(self):
        with tempfile.TemporaryDirectory() as d:
            source=self.source(d); dest=Path(d)/'cut.plin'
            inputs.cut(source,dest,1)
            self.assertEqual(dest.read_bytes(),source.read_bytes())



class WrapperTests(unittest.TestCase):
    """Host-wrapper preparation only; Docker execution itself is covered by the shell integration tests."""
    def setUp(self):
        self.temporary=tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.root=Path(self.temporary.name)
        self.calls=self.root/'docker.calls'
        bindir=self.root/'bin'; bindir.mkdir()
        docker=bindir/'docker'
        docker.write_text(r"""#!/usr/bin/env python3
import os,sys
from pathlib import Path
with open(os.environ['STUB_DOCKER_CALLS'],'a') as f: f.write(sys.argv[1]+'\n')
if sys.argv[1:3]==['image','inspect']:
    print('sha256:'+'b'*64)
else:
    for arg in sys.argv[1:]:
        if arg.endswith(':/out'):
            (Path(arg[:-5])/'run.log').write_text('stub run\n')
""")
        docker.chmod(0o755)
        lscpu=bindir/'lscpu'
        lscpu.write_text("#!/bin/sh\nprintf 'Model name: First CPU\\nModel name: Second CPU\\n'\n")
        lscpu.chmod(0o755)
        source=self.root/'input.plin'; source.write_bytes(b'wrapper preparation only')
        self.env=dict(os.environ)
        for key in ('EXTRA_CXX_FLAGS','TRACE_FILE','POINTLIO_TRACE_TEST_FILE'):
            self.env.pop(key,None)
        self.env.update(PATH=str(bindir)+os.pathsep+self.env['PATH'],
                        INPUT_FILE=str(source),OMP_NUM_THREADS='1',STUB_DOCKER_CALLS=str(self.calls))
        self.runner=Path(__file__).resolve().with_name('run_trace.sh')

    def run_wrapper(self,out,**variables):
        env=dict(self.env); env.update(variables)
        return subprocess.run([str(self.runner),'full','avia-quick-shack',str(out)],
                              env=env,capture_output=True,text=True)

    def test_nonempty_output_is_untouched(self):
        out=self.root/'existing'; out.mkdir()
        (out/'meta.txt').write_bytes(b'keep metadata')
        (out/'.hidden').mkdir(); (out/'.hidden'/'sentinel').write_bytes(b'keep hidden file')
        before={str(p.relative_to(out)):p.read_bytes() for p in out.rglob('*') if p.is_file()}
        result=self.run_wrapper(out)
        self.assertNotEqual(result.returncode,0,result.stdout+result.stderr)
        self.assertEqual({str(p.relative_to(out)):p.read_bytes() for p in out.rglob('*') if p.is_file()},before)
        self.assertFalse(self.calls.exists(),'nonempty output must be refused before invoking Docker')

    def test_cpu_uses_first_model_name(self):
        out=self.root/'cpu'; out.mkdir()  # An existing empty output remains valid.
        result=self.run_wrapper(out)
        self.assertEqual(result.returncode,0,result.stdout+result.stderr)
        metadata=(out/'meta.txt').read_text()
        self.assertIn('cpu=First CPU',metadata.splitlines())
        self.assertNotIn('Second CPU',metadata)

    def test_legacy_trace_file_is_ignored(self):
        out=self.root/'legacy'
        result=self.run_wrapper(out,TRACE_FILE='/accidental')
        self.assertEqual(result.returncode,0,result.stdout+result.stderr)
        lines=(out/'meta.txt').read_text().splitlines()
        self.assertIn('trace_file=/out/trace.bin',lines)
        self.assertFalse(any(line.startswith('trace_test_file=') for line in lines))

    def test_explicit_test_file_is_recorded(self):
        out=self.root/'override'
        result=self.run_wrapper(out,POINTLIO_TRACE_TEST_FILE='/dev/full')
        self.assertEqual(result.returncode,0,result.stdout+result.stderr)
        lines=(out/'meta.txt').read_text().splitlines()
        self.assertIn('trace_file=/dev/full',lines)
        self.assertIn('trace_test_file=/dev/full',lines)


def fixture_tests(path):
    """Define fixture-dependent cases only when the caller explicitly requests them."""
    directory=Path(path)
    class FixtureTests(unittest.TestCase):
        def setUp(self):
            self.assertTrue(directory.is_dir(),f'fixture directory does not exist: {directory}')

        def check(self,data):
            return tf.check(io.BytesIO(data))

        def test_successful_cli_runs(self):
            d=directory
            for name,mode,interval in [('full-thin',0,64),('full-no-thin',0,1),
                                       ('full-repeat',0,1),('divergence-thin',1,64),('divergence-no-thin',1,1)]:
                with self.subTest(name=name):
                    h,count,reason=self.check((d/name/'trace.bin').read_bytes())
                    self.assertEqual((h['mode'],h['interval'],h['first'],count,reason),(mode,interval,100,0,0))
                    # Implementation instructions §3.4: the provisional PLIN must
                    # produce at least 10 odometry outputs, rather than a copied run result.
                    match=re.search(r'\bodometry=(\d+)\b',(d/name/'run.log').read_text())
                    self.assertIsNotNone(match)
                    self.assertGreaterEqual(int(match.group(1)),10)
            self.assertEqual((d/'full-no-thin/trace.bin').read_bytes(),(d/'full-repeat/trace.bin').read_bytes())

        def test_wrapper_retry(self):
            d=directory/'runner-devfull'
            self.assertIn('trace_test_file=/dev/full',(d/'meta.txt').read_text().splitlines())
            retries=[line for line in (d/'meta.txt').read_text().splitlines() if line.startswith('trace_retry=')]
            self.assertEqual(retries,['trace_retry=1 reason=trace_write_failure exit_code=3'])
            first=(d/'run-attempt1.log').read_bytes()
            self.assertIn(b'trace flush failed',first)
            self.assertEqual(first,(d/'run.log').read_bytes())
            self.assertFalse((d/'trace.bin').exists())

        def test_cpp_fixture(self):
            d=directory
            valid=(d/'valid.bin').read_bytes()
            self.assertEqual(valid[:len(header())],header())
            self.check(valid)
            self.check((d/'valid-divergence.bin').read_bytes())
            raw=(d/'canonical.bin').read_bytes()
            def verify(data):
                r=tf.Canonical(io.BytesIO(data))
                rot=[0,0,1,1,0,0,0,1,0]; offset=[0,-1,0,0,0,1,-1,0,0]
                self.assertEqual(r.STATE(),[1,2,3]+rot+offset+list(range(4,25)))
                self.assertEqual(r.COV(),[[100*i+j+0.25 for j in range(30)] for i in range(30)])
                self.assertEqual(r.HX(),[[100*i+j+0.5 for j in range(12)] for i in range(2)])
                self.assertEqual(r.Z(),[-2.25,3.5]); self.assertEqual(r.PL(),[1,2,3,4,5])
                self.assertEqual(r.PW(),[1,2,3,4]); self.assertEqual(r.NEAR(),[9,2,7])
                self.assertEqual(r.CELL(),([-1,2,-3],4)); self.assertEqual(r.H(),0x0123456789abcdef)
                self.assertEqual(r.PQ(),[1,2,3]); self.assertTrue(r.B()); self.assertEqual(r.V3(),[6,7,8])
                self.assertEqual(r.stream.read(), b'')
            verify(raw)
            # Transpose the covariance bytes to model an accidental Eigen memory dump.
            bad=bytearray(raw); vals=struct.unpack_from('<900d',raw,336)
            struct.pack_into('<900d',bad,336,*(vals[j*30+i] for i in range(30) for j in range(30)))
            with self.assertRaises(AssertionError): verify(bad)
            # Each SO3 independently transposed, preserving the surrounding fields.
            for start in (3*8,12*8):
                bad=bytearray(raw); vals=struct.unpack_from('<9d',raw,start)
                struct.pack_into('<9d',bad,start,*(vals[j*3+i] for i in range(3) for j in range(3)))
                with self.assertRaises(AssertionError): verify(bad)
            # Column-major HX, with the same row count and byte length.
            start=336+900*8+4
            bad=bytearray(raw); vals=struct.unpack_from('<24d',raw,start)
            struct.pack_into('<24d',bad,start,*(vals[i*12+j] for j in range(12) for i in range(2)))
            with self.assertRaises(AssertionError): verify(bad)
        def test_all_cpp_trace_files(self):
            expected={'valid':0,'valid-divergence':0,'reason1':1,'rec':2,'close':0,'finish-none':2,
                      'canonical':None,'partial':None}
            expected.update({f'overflow{i}':2 for i in range(3)})
            expected.update({f'pid{i}':reason for i,reason in enumerate((0,2,2,2,2,2))})
            expected.update({f'pid-large{i}':2 for i in range(3)})
            self.assertEqual({p.stem for p in directory.glob('*.bin')},set(expected))
            for name,reason in expected.items():
                with self.subTest(file=name):
                    data=(directory/(name+'.bin')).read_bytes()
                    if reason is None:
                        with self.assertRaises(ValueError): self.check(data)
                    else:
                        _,_,actual=self.check(data)
                        self.assertEqual(actual,reason)
    return FixtureTests

def suite(fixtures=None):
    classes=[HashTests,FormatTests,InputCutTests,WrapperTests]
    if fixtures is not None:
        classes.append(fixture_tests(fixtures))
    return unittest.TestSuite(unittest.defaultTestLoader.loadTestsFromTestCase(c) for c in classes)

if __name__ == '__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--fixtures',type=Path)
    parser.add_argument('--expect-tests',type=int)
    args=parser.parse_args()
    tests=suite(args.fixtures)
    if args.expect_tests is not None and tests.countTestCases()!=args.expect_tests:
        parser.error(f'expected {args.expect_tests} tests, assembled {tests.countTestCases()}')
    result=unittest.TextTestRunner().run(tests)
    sys.exit(0 if result.wasSuccessful() and not result.skipped and
             (args.expect_tests is None or result.testsRun==args.expect_tests) else 1)
