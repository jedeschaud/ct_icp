#!/usr/bin/env python3
"""Read CT-ICP's metrics.yaml (flat YAML written by slam::kitti::GenerateMetricYAMLNode) and print the result line."""
import sys

path, seq, max_rte = sys.argv[1], sys.argv[2], float(sys.argv[3])
PAPER = {'04': (0.43, 65.0)}  # Table I, KITTI-raw: RTE %, ms/scan
try:
    lines = open(path).read().splitlines()
except OSError:
    print('[demo] RESULT: FAIL (no metrics.yaml)')
    sys.exit(1)
vals, cur = {}, None
for ln in lines:
    if not ln.startswith(' ') and ln.rstrip().endswith(':'):
        cur = ln.strip().rstrip(':').strip('"\'')
    elif cur is not None and (cur == seq or cur.endswith('_' + seq)) and ':' in ln:
        k, v = ln.strip().split(':', 1)
        vals[k.strip().strip('"\'')] = v.strip()
if not vals:
    print('[demo] RESULT: FAIL (sequence %s not in %s)' % (seq, path))
    sys.exit(1)
rte, ms = float(vals['MEAN_RPE']), float(vals['Average(ms)'])
ok = rte <= max_rte  # (the 'success'/'finished' fields are never set by SlamCore's eval and stay false)
p = PAPER.get(seq)
print('[demo] seq %s: KITTI RTE %.3f %% (paper %.2f %%), mean APE %.2f m, max APE %.2f m, %.1f ms/scan (paper %.0f ms)'
      % (seq, rte, p[0], float(vals['MEAN_APE']), float(vals['MAX_APE']), ms, p[1]))
print('[demo] RESULT: %s (threshold RTE <= %.2f %%)' % ('PASS' if ok else 'FAIL', max_rte))
sys.exit(0 if ok else 1)
