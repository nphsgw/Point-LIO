"""Prepare the maths-hard configuration inside a disposable tag export."""
from difflib import unified_diff
from pathlib import Path
import sys

TRANSLATION = ('0.014', '-0.012', '-0.015')


def replacement(path, name, before, after):
    old = path.read_text()
    if old.count(before) != 1:
        raise ValueError(f'unexpected calibration in {name}')
    new = old.replace(before, after)
    patch = ''.join(unified_diff(old.splitlines(True), new.splitlines(True),
                                 'a/' + name, 'b/' + name))
    return new, patch


def prepare(root, output, variant):
    if variant not in ('A', 'B', 'C'):
        raise ValueError('unknown variant')
    config = 'eval/config/canonical/ouster-nc-quad-easy.yaml'
    yaml, patch = replacement(
        root / config, config, '  extrinsic_T:\n' + '  - 0.0\n' * 3,
        '  extrinsic_T:\n' + ''.join(f'  - {v}\n' for v in TRANSLATION))
    if variant == 'C':
        source = 'rust/pointlio-event-loop/src/mapping.rs'
        anchor = '[0.04165, 0.02326, -0.0284]\n            } else {\n                '
        code, diff = replacement(root / source, source, anchor + '[0.; 3]',
                                 anchor + '[' + ', '.join(TRANSLATION) + ']')
        (root / source).write_text(code)
        patch += diff
    (output / 'config').mkdir()
    (output / 'config/ncd-maths-hard.yaml').write_text(yaml)
    (output / 'calibration.patch').write_text(patch)


if __name__ == '__main__':
    prepare(Path(sys.argv[1]), Path(sys.argv[2]), sys.argv[3])
