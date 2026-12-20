# Intervals between consecutive /cmd_drive messages, from the bag receive times on the Raspberry Pi.
# Usage: python3 cmd_intervals.py <bags folder> <output csv>
import sqlite3, sys, numpy as np
RUNS = [('lane_keeping', f'lka_run{r:02d}') for r in [6, 7, 8, 9, 10, 11, 12, 13, 15, 16, 18, 19, 20, 21]] #The valid runs
RUNS += [('tsr_aeb', f'tsraeb_run{r}') for r in [2, 3, 4, 5]]
RUNS += [('acc', f'acc_run0{r}') for r in [1, 2, 3, 4]]
root, out = sys.argv[1], sys.argv[2]
rows = []
for series, name in RUNS:
    c = sqlite3.connect(f'file:{root}/{name}/{name}_0.db3?mode=ro', uri=True)
    tid = {n: i for i, n in c.execute('select id,name from topics')}
    t = np.array([x[0] for x in c.execute('select timestamp from messages where topic_id=? order by timestamp', (tid['/cmd_drive'],))]) / 1e9
    I = np.diff(t) * 1e3
    rows.append((series, name, len(t), I.mean(), np.median(I), np.percentile(I, 95), I.max(), (I > 100).sum(), (I > 200).sum(), (I >= 500).sum()))
with open(out, 'w') as f:
    f.write('series,run,commands,mean_ms,median_ms,p95_ms,max_ms,n_gt_100ms,n_gt_200ms,n_ge_500ms\n')
    for r in rows:
        f.write('%s,%s,%d,%.1f,%.1f,%.1f,%.0f,%d,%d,%d\n' % r)
