"""Tabela wyników z plików *_przejazdy.jsonl: python3 tools/podsumowanie.py wyniki/ [etykieta ...]"""
import glob
import json
import os
import sys

folder = sys.argv[1]
names = sys.argv[2:] or sorted(os.path.basename(f)[:-len('_przejazdy.jsonl')]
                               for f in glob.glob(os.path.join(folder, '*_przejazdy.jsonl')))
print(f'{"seria":20s} {"n":>3s} {"sukces":>7s} {"auto":>4s} {"pieszy":>6s} {"p.chod":>6s} {"narusz":>6s} '
      f'{"near":>4s} {"azyl":>4s} {"wycof":>5s} {"brak":>4s} {"auta-cz":>7s} {"czas":>5s} {"jezdnia":>7s} {"rtf":>5s}')
for name in names:
    rows = [json.loads(line) for line in open(os.path.join(folder, name + '_przejazdy.jsonl'))]
    if not rows:
        continue
    total = [r['czas'] for r in rows if r.get('czas') and r['sukces']]
    road = [r['czas_na_jezdni'] for r in rows if r['czas_na_jezdni']]
    print(f'{name:20s} {len(rows):3d} {sum(r["sukces"] for r in rows):3d}/{len(rows):<3d} '
          f'{sum(r["auto"] > 0 for r in rows):4d} {sum(r["pieszy_jezdnia"] > 0 for r in rows):6d} '
          f'{sum(r["pieszy_chodnik"] > 0 for r in rows):6d} {sum(bool(r["naruszenia"]) or r["wjazd_na_migajacym"] > 0 for r in rows):6d} '
          f'{sum(bool(r["near_miss"]) for r in rows):4d} {sum(r.get("azyl", False) for r in rows):4d} '
          f'{sum(r["wycofania"] for r in rows):5d} {sum(r["czas_na_jezdni"] is None for r in rows):4d} '
          f'{sum(r["rozpedzone_auta"] for r in rows):7d} {sum(total) / max(1, len(total)):5.1f} '
          f'{sum(road) / max(1, len(road)):7.2f} {min(r["rtf"] for r in rows):5.2f}')
