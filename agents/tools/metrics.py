"""Read the existing dispatch log. Unknown measurements do not count as zero."""
import argparse
from collections import defaultdict
from pathlib import Path
import re

HEADER = '日付 役割 依頼書の行数 所要時間 トークン 範囲外の読み 聞き返し・やり直し'.split()


def seconds(text):
    text = text.removeprefix('約').partition('(')[0]
    if text.isdecimal():
        return int(text)
    match = re.fullmatch(r'(?:(\d+)分)?(?:(\d+)秒|(半))?', text)
    if match and text:
        minutes, secs, half = match.groups()
        return 60*int(minutes or 0) + (30 if half else int(secs or 0))


def tokens(text):
    match = re.fullmatch(r'約?([0-9]+(?:\.\d+)?)(万?)', text.replace(',', ''))
    if match:
        return float(match[1]) * (10000 if match[2] else 1)


def mean(values):
    known = [v for v in values if v is not None]
    return f'{sum(known)/len(known):.2f}({len(known)})' if known else '-'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('log', type=Path, nargs='?',
                        default=Path.home()/'data/slamrun-runs/dispatch-log.tsv')
    args = parser.parse_args()
    groups = defaultdict(list)
    with args.log.open(encoding='utf-8') as f:
        if f.readline().rstrip('\n').split('\t') != HEADER:
            parser.error('expected dispatch-log.tsv header')
        for n, line in enumerate(f, 2):
            row = line.rstrip('\n').split('\t')
            if len(row) != len(HEADER):
                parser.error(f'invalid row {n}')
            groups[row[1]].append((seconds(row[3]), tokens(row[4])))
    print('役割', '件数', '平均秒(件数)', '平均トークン(件数)', sep='\t')
    for role, group in sorted(groups.items()):
        print(role, len(group), *map(mean, zip(*group)), sep='\t')


if __name__ == '__main__':
    main()
