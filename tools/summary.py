"""Results table from *_runs.jsonl files: python3 tools/summary.py results/ [label ...]"""
import glob
import json
import os
import sys

folder = sys.argv[1]
names = sys.argv[2:] or sorted(os.path.basename(f)[:-len('_runs.jsonl')]
                               for f in glob.glob(os.path.join(folder, '*_runs.jsonl')))
print(f'{"series":20s} {"n":>3s} {"success":>7s} {"car":>4s} {"p.road":>6s} {"p.side":>6s} {"viol.":>6s} '
      f'{"near":>4s} {"ref.":>4s} {"retr.":>5s} {"none":>4s} {"runners":>7s} {"time":>5s} {"on road":>7s} {"rtf":>5s}')
for name in names:
    rows = [json.loads(line) for line in open(os.path.join(folder, name + '_runs.jsonl'))]
    if not rows:
        continue
    total = [r['total_time'] for r in rows if r.get('total_time') and r['success']]
    road = [r['time_on_road'] for r in rows if r['time_on_road']]
    print(f'{name:20s} {len(rows):3d} {sum(r["success"] for r in rows):3d}/{len(rows):<3d} '
          f'{sum(r["car_hits"] > 0 for r in rows):4d} {sum(r["pedestrian_road"] > 0 for r in rows):6d} '
          f'{sum(r["pedestrian_sidewalk"] > 0 for r in rows):6d} '
          f'{sum(bool(r["violations"]) or r["entered_on_blinking"] > 0 for r in rows):6d} '
          f'{sum(bool(r["near_miss"]) for r in rows):4d} {sum(r.get("refuge", False) for r in rows):4d} '
          f'{sum(r["retreats"] for r in rows):5d} {sum(r["time_on_road"] is None for r in rows):4d} '
          f'{sum(r["red_runners"] for r in rows):7d} {sum(total) / max(1, len(total)):5.1f} '
          f'{sum(road) / max(1, len(road)):7.2f} {min(r["rtf"] for r in rows):5.2f}')
