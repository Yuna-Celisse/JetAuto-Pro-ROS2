from experiments.summary import report

rows = []
for color, dest in [('red','left'),('blue','right')]:
    for x,y in [(0,0),(20,0),(-20,0),(0,20),(0,-20)]:
        for repeat in range(2):
            key = f'{color}-{x}-{y}-{repeat}'
            for mode in 'AB':
                rows.append(dict(trial=key,mode=mode,offset_mm_x=x,offset_mm_y=y,
                                 order=color,bin=dest,elapsed_s='5',arm_completed='1',
                                 correct_bin=str(int(mode=='B')),
                                 failure_reason='漏抓' if mode=='A' else ''))
assert '暂无' in report([])
assert '缺少配对' in report(rows[:-1])
assert '达到 16/20' in report(rows) and '+100.0' in report(rows)
try:
    report(rows+[rows[0]])
except ValueError:
    pass
else:
    raise AssertionError('duplicate accepted')
print('paired trials OK')
