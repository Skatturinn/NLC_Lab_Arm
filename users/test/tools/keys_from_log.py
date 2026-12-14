#!/usr/bin/env python3
"""keys_from_log.py LOG T0 T1 > keys.txt : the key presses of a recorded ee_teleop run between T0 and T1 [s], one
character per 0.1 s cycle ('.' = no key), for replay: ee_teleop --no-base --keys "$(cat keys.txt)".
The replay plays them in real time from home, so the cube must be where it was in the recording."""
import sys, pandas as pd
d = pd.read_csv(sys.argv[1])
seg = d[(d.t >= float(sys.argv[2])) & (d.t <= float(sys.argv[3]))]
keys = ''.join('.' if k == '-' else str(k) for k in seg.key)
keys = keys.replace('x', '.')  # never quit in the middle
sys.stdout.write(keys)
sys.stderr.write("%d cycles = %.0f s; presses: %s\n" % (len(keys), len(keys) / 10, {c: keys.count(c) for c in sorted(set(keys)) if c != '.'}))
