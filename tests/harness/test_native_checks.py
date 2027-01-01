import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'eval'))


class CheckNative(unittest.TestCase):
    def test_distinguish_host(self):
        import native_checks as c
        with tempfile.TemporaryDirectory() as d:
            env = Path(d)/'environment.json'
            env.write_text('{}')
            self.assertEqual(c.origin('D0',env)['image_field'], c.IMAGE)
            for v in c.HOST:
                host = c.origin(v,env)
                self.assertEqual(host['kind'],'host-environment')
                self.assertEqual(host['image_field'],'sha256:'+c.sha(env))
                self.assertEqual(host['source'],str(env))
            with self.assertRaises(ValueError):
                c.origin('C',env)

    def test_save_j5_failure(self):
        import native_checks as c
        with tempfile.TemporaryDirectory() as d:
            dest = Path(d)
            (dest/'trace.bin').write_bytes(b'bad')
            result = dict(exit=0)
            with self.assertRaises(ValueError):
                c.inspect_trace(dest,result)
            saved = c.load(dest/'result.json')
            self.assertNotEqual(saved['j5_exit'],0)
            self.assertTrue(saved['j5_stdout'] or saved['j5_stderr'])

    def test_rejection(self):
        import native_checks as c
        for code in (0,101):
            with self.assertRaises(ValueError):
                c.check_stress('truncated',dict(exit=code),'invalid format: truncated PLIN payload')
        with self.assertRaises(ValueError):
            c.check_stress('truncated',dict(exit=1),'unrelated error')

    def test_coverage(self):
        import native_checks as c
        record = dict(exit=0,poses=1,trace=dict(records_checked=15))
        c.equal_coverage(record,record)
        for other in [dict(record,poses=2),dict(record,trace=dict(records_checked=14)),dict(exit=1)]:
            with self.assertRaises(ValueError):
                c.equal_coverage(record,other)

    def test_corpus_mismatch(self):
        import native_checks as c
        with self.assertRaises(ValueError):
            c.check_corpus({'fake.plin':'0'*64},False)


if __name__ == '__main__':
    unittest.main()
