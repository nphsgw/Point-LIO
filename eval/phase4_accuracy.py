"""Report per-attempt external accuracy after the monitored schedule has ended."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import tarfile
from tempfile import TemporaryDirectory
import zipfile

sys.path.insert(0, str(Path(__file__).resolve().parent))
import flatwall_metrics
import maths_metrics
from phase4_clock import EXTERNAL, MATHS, replay
from rpe_seconds import read_trajectory
sys.path.pop(0)


def reference(dataset, data):
    maths = dataset == MATHS
    if maths:
        archive = data/'newer_college/collection3/collection 3 - maths institute-20261029T224732Z-1-014.zip'
        expected = '892b907e014877fa6871121194483f8966fe93f02879c8ec2cb2d887b9c82012'
    else:
        archive = data/'flatwall/gt.tar.gz'
        expected = 'b2c457f95fdae05af07732a60294762c55567e21e6548977b235ebf415d6a9d9'
    if hashlib.sha256(archive.read_bytes()).hexdigest() != expected:
        raise ValueError(f'ground truth checksum mismatch: {archive}')
    if maths:
        with zipfile.ZipFile(archive) as z:
            content = z.read('collection 3 - maths institute/ground_truth/gt_state_hard.csv')
    else:
        with tarfile.open(archive) as tar:
            content = tar.extractfile(f'gt/flatwall_{dataset[-2:]}.txt').read()
    with TemporaryDirectory() as tmp:
        path = Path(tmp)/'reference'
        path.write_bytes(content)
        return read_trajectory(path, ncd=maths), expected


def report(out):
    summary = replay(out)
    if summary.get('dataset') not in EXTERNAL or not summary['scheduled_complete']:
        raise ValueError('expected a completed external schedule')
    saved = json.loads((out/'summary.json').read_text())
    # replay() records the current interpreter. evo runs in a separate venv.
    replay_python = summary.pop('python')
    measured_python = saved.pop('python')
    if summary != saved:
        raise ValueError('summary differs from replay')
    dataset = summary['dataset']
    truth, digest = reference(dataset, Path.home()/'data/slamrun')
    evaluate = maths_metrics.evaluate if dataset == MATHS else flatwall_metrics.evaluate
    rows = []
    for entry in summary['sequence']:
        if not entry['group']:
            continue
        name = f"{entry['variant']}-{entry['group']}"
        row = dict(run=name, outcome=entry['outcome'], divergent=entry['divergent'])
        rows.append(row)
        if entry['status'] != 'ok':
            row['reason'] = entry['error'] or entry['status']
            continue
        path = out/name/'traj.tum'
        row['trajectory_sha256'] = hashlib.sha256(path.read_bytes()).hexdigest()
        try:
            row['accuracy'] = evaluate(truth, read_trajectory(path))
        except (ValueError, ArithmeticError) as exc:
            row['reason'] = str(exc)
    return dict(dataset=dataset, mode=summary['mode'], reference_sha256=digest,
                measured_python=measured_python, replay_python=replay_python, attempts=rows)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out', type=Path)
    print(json.dumps(report(parser.parse_args().out), allow_nan=False, sort_keys=True))
