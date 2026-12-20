"""Details of failed runs: python3 tools/failures.py results/"""
import glob
import json
import os
import sys

for f in sorted(glob.glob(os.path.join(sys.argv[1], '*_runs.jsonl'))):
    for line in open(f):
        r = json.loads(line)
        if r['success']:
            continue
        print('\n##', os.path.basename(f)[:-len('_runs.jsonl')], {k: v for k, v in r.items() if k != 'collisions'})
        for c in r['collisions']:
            print('  ', {k: v for k, v in c.items() if k != 'track'})
            print('    robot / object:', ' | '.join(
                f'{t:.1f}: {x:.2f},{y:.2f},{a:.2f} / {u:.2f},{v:.2f}' for t, x, y, a, u, v in c['track'][-24::3]))
