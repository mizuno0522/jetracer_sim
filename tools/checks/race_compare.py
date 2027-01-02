#!/usr/bin/env python3
"""race3.sh のログを並べて、接触の回数と、青が画像切れで止まった時刻を比べる。

  python3 tools/checks/race_compare.py log_a log_b ...     # 走らせるたびに log/ を別名で残しておく
"""
import csv, re, sys
from pathlib import Path

CARS = ('blue', 'yellow', 'green')
for d in map(Path, sys.argv[1:]):
    sim = {c: (d / f'race3_{c}_sim.log').read_text(errors='ignore') for c in CARS}
    count = lambda w: [sim[c].count(w + ' #') for c in CARS]
    rows = [r for p in sorted(d.glob('race3_pose_*.csv'))[:1] for r in csv.DictReader(p.open()) if r['v']]
    t0 = next((float(r['t']) for r in rows if float(r['v']) > 0.3), 0.0)
    stops = re.findall(r'\[ERROR\] \[([\d.]+)\] \[failsafe\]: ESTOP: image_timeout', (d / 'race3_blue_stack.log').read_text(errors='ignore'))
    print(d.name, '車両接触 青黄緑', count('車両接触'), '壁接触', count('壁接触'),
          '画像切れの停止 [スタートから s]', [round(float(t) - t0, 1) for t in stops if float(t) > t0])
