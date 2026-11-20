#!/usr/bin/env python3
"""对比多次 pitch_test.py 的结果：按阶段并排列出关键指标。

用法: Tools/m22_sitl/compare.py 结果目录1 结果目录2 ...
     不给参数时列出 ~/m22_sitl_results 下最近 6 次
"""
import glob
import json
import os
import sys

KEYS = (('drift_gz_max', '漂移max m', '%.3f'), ('dz_max', '高度max m', '%.3f'),
        ('err_max', '姿态max°', '%.2f'), ('err_rms', '姿态rms°', '%.2f'),
        ('front_pwm_max', '前臂max', '%d'), ('rear_dev_max', '后桨偏差max', '%d'))

dirs = sys.argv[1:] or sorted(glob.glob(os.path.expanduser('~/m22_sitl_results/*')))[-6:]
runs = []
for d in dirs:
    with open(os.path.join(d, 'summary.json')) as f:
        j = json.load(f)
    runs.append((os.path.basename(d.rstrip('/')), j))

for name, j in runs:
    print('== %s  分支=%s  提交=%s%s  中止=%s' % (name, j['git_branch'], j['git_head'],
                                           '(有未提交改动)' if j['git_dirty'] else '', j['abort']))
    print('   %-12s' % '阶段' + ''.join('%12s' % k[1] for k in KEYS))
    for s in j['summary']:
        print('   %-12s' % s['phase'] + ''.join('%12s' % (k[2] % s[k[0]]) for k in KEYS))
