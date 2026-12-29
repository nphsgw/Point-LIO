"""Append a completed assignment or compare like-for-like groups."""
import argparse
import csv
from collections import defaultdict
from pathlib import Path

FIELDS = 'id task difficulty role tool model first_pass required returns reproduced seconds tokens rework'.split()


def summarize(rows):
    groups = defaultdict(list)
    for row in rows:
        groups[tuple(row[1:6])].append(row)
    for key, group in sorted(groups.items()):
        values = []
        for col in zip(*group):
            nums = [int(x) for x in col if x.isdecimal()]
            values.append(f'{sum(nums)/len(nums):.2f}({len(nums)})' if nums else '-')
        yield [*key, str(len(group)), *values[6:]]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('log', type=Path)
    p.add_argument('--add', nargs=len(FIELDS), metavar=tuple(FIELDS))
    args = p.parse_args()
    rows = []
    if args.log.exists():
        with args.log.open(newline='') as f:
            reader = csv.reader(f, delimiter='\t')
            if next(reader, None) != FIELDS:
                p.error('unexpected header; use a separate metrics file')
            rows = list(reader)
    if args.add:
        row = args.add
        if any(not x.strip() or '\n' in x or '\t' in x for x in row):
            p.error('invalid field')
        if any(r[0] == row[0] for r in rows):
            p.error('duplicate assignment id')
        if any(x != '-' and not x.isdecimal() for x in row[6:]):
            p.error('use nonnegative counts or -')
        if any(row[i] not in ('0', '1', '-') for i in (6, 12)):
            p.error('use 0, 1 or - for flags')
        with args.log.open('a', newline='') as f:
            writer = csv.writer(f, delimiter='\t')
            if not f.tell():
                writer.writerow(FIELDS)
            writer.writerow(row)
        rows.append(row)
    print(*FIELDS[1:6], 'n', *FIELDS[6:], sep='\t')
    for summary in summarize(rows):
        print(*summary, sep='\t')


if __name__ == '__main__':
    main()
