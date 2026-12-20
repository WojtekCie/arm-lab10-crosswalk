"""Szczegóły nieudanych przejazdów: python3 tools/porazki.py wyniki/"""
import glob
import json
import os
import sys

for f in sorted(glob.glob(os.path.join(sys.argv[1], '*_przejazdy.jsonl'))):
    for line in open(f):
        r = json.loads(line)
        if r['sukces']:
            continue
        print('\n##', os.path.basename(f)[:-16], {k: v for k, v in r.items() if k != 'kolizje'})
        for c in r['kolizje']:
            print('  ', {k: v for k, v in c.items() if k != 'slad'})
            print('    robot / obiekt:', ' | '.join(
                f'{t:.1f}: {x:.2f},{y:.2f},{a:.2f} / {u:.2f},{v:.2f}' for t, x, y, a, u, v in c['slad'][-24::3]))
