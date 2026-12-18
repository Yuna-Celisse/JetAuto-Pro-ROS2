"""Summarize paired physical trials without counting action completion as success."""
import csv
import math
import sys
from collections import Counter
from pathlib import Path
from statistics import median


def report(rows):
    pairs = {}
    bins = {'red': 'left', 'blue': 'right'}
    coverage = Counter()
    for row in rows:
        key, mode = row['trial'], row['mode']
        pair = pairs.setdefault(key, {})
        if not key or mode not in ('A', 'B') or mode in pair:
            raise ValueError(f'{key}/{mode} 编号缺失、模式错误或重复')
        color = row['order']
        if color not in bins or row['bin'] != bins[color]:
            raise ValueError(f'{key} 订单与目标仓不匹配')
        x, y = int(row['offset_mm_x']), int(row['offset_mm_y'])
        if x and y:
            raise ValueError(f'{key} 只允许中心或单轴偏移')
        condition = color, x, y
        if pair and next(iter(pair.values()))[0] != condition:
            raise ValueError(f'{key} 同组订单或摆位不同')
        seconds = float(row['elapsed_s'])
        if not math.isfinite(seconds) or seconds <= 0 or row['correct_bin'] not in ('0','1'):
            raise ValueError(f'{key} 检查耗时与人工验收结果')
        ok = int(row['correct_bin'])
        reason = row['failure_reason'].strip()
        if not ok and not reason:
            raise ValueError(f'{key} 缺少失败原因')
        pair[mode] = condition, ok, seconds, reason
        if mode == 'A':
            coverage[color, (x>0)-(x<0), (y>0)-(y<0)] += 1
    if not pairs:
        return '暂无实测记录，不能计算正确入仓率。'
    missing = [k for k,v in pairs.items() if len(v)!=2]
    if missing:
        return '缺少配对，暂不统计：' + ', '.join(missing)
    n = len(pairs)
    full = len(coverage)==10 and set(coverage.values())=={2}
    output = ['完整设计，共 20 对' if full else f'阶段记录，共 {n} 对，未满足预定摆位与次数']
    counts = {}
    for mode in ('A','B'):
        samples = [pair[mode] for pair in pairs.values()]
        times = [s for _,ok,s,_ in samples if ok]
        counts[mode] = len(times)
        failures = Counter(r for _,ok,_,r in samples if not ok)
        duration = f'{median(times):.2f} s' if times else '无成功样本'
        output.append(f'{mode} 正确入仓 {len(times)}/{n} ({len(times)/n:.1%})，成功耗时中位数 {duration}，失败 {dict(failures)}')
    output.append(f"B − A：{100*(counts['B']-counts['A'])/n:+.1f} 个百分点")
    if full:
        output.append('B 组达到 16/20 目标' if counts['B']>=16 else 'B 组未达到 16/20 目标')
    return '\n'.join(output)


if __name__ == '__main__':
    path = Path(sys.argv[1]) if len(sys.argv)>1 else Path(__file__).with_name('trials.csv')
    with path.open(encoding='utf-8-sig', newline='') as stream:
        reader = csv.DictReader(stream)
        try:
            print(report(reader))
        except (KeyError, ValueError, TypeError, AttributeError) as exc:
            sys.exit(f'请检查 CSV 第 {reader.line_num} 行：{exc}')
