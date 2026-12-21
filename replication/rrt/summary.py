"""逐段复核所有改善路径，按整组种子重采样。"""
import json
import math
from pathlib import Path
import random
import statistics as st
import sys
from study import HERE, N, boxes, clear, digest


def trial(file):
    row = json.loads(file.read_text())
    for key,h in row['inputs'].items():
        if file.parent.name=='pilot' and key=='summary.py' and h=='9fe6c3ee623273146da74a83c09ca064a76eedf0f7a4b1f2a1e1b2ac28594438':
            continue  # 预试后新增分段统计，搜索器未变
        if digest(HERE/key)!=h:
            raise ValueError('版本漂移')
    route = [p[:2] for p in json.loads((HERE/'task.json').read_text())['route_xy_yaw']]
    obs = list(boxes(json.loads((HERE/'geometry.json').read_text())))
    times = row['elapsed_ns']
    assert row['timeout'] or len(times)==N
    assert all(a<=b for a,b in zip(times,times[1:]))
    first, length, equal = None,None,None
    for k,c,path in row['improvements']:
        assert path[0]==route[row['leg']] and path[-1]==route[row['leg']+1]
        assert all(clear(p,q,obs) for p,q in zip(path,path[1:]))
        assert math.isclose(c,sum(math.dist(p,q) for p,q in zip(path,path[1:])),abs_tol=1e-9)
        assert length is None or c<length
        ms = times[k-1]/1e6
        if first is None:
            first=ms
        if ms<=20:
            equal=c
        length=c
    if row['timeout']:
        length=None
    return (row['seed'],row['leg'],row['star']),dict(length=length,first_ms=first,
        min20=equal,ms=times[-1]/1e6,timeout=row['timeout'],peak=row['peak_bytes'])


def mean(x):
    return st.mean(x) if x else None


def describe(rows):
    sets = sorted({s for s,l,t in rows})
    assert len(rows)==8*len(sets)
    report={}
    for flag in [False,True]:
        arm=[v for (s,l,t),v in rows.items() if t==flag]
        report['RRT*' if flag else 'RRT']=dict(total=len(arm),timeouts=sum(v['timeout'] for v in arm),
            median_ms=st.median(v['ms'] for v in arm),sd_ms=st.stdev(v['ms'] for v in arm),
            success=sum(v['length'] is not None for v in arm),
            success_20ms=sum(v['min20'] is not None for v in arm),
            peak_bytes=max(v['peak'] for v in arm))
    for column in ['length','first_ms','min20','ms']:
        groups=[]
        for s in sets:
            values=[]
            for leg in range(4):
                a,b=(rows[s,leg,t][column] for t in [False,True])
                if a is not None and b is not None:
                    values.append((a,b))
            groups.append(values)
        def diffs(gs):
            return [b-a for g in gs for a,b in g]
        d=diffs(groups)
        rng=random.Random(12345)
        interval=None
        if len(sets)>=10 and all(groups):
            boot=sorted(mean(diffs(rng.choices(groups,k=len(groups)))) for _ in range(5000))
            interval=[boot[124],boot[4874]]
        report[column]=dict(pairs=len(d),RRT=mean([a for g in groups for a,b in g]),
            star=mean([b for g in groups for a,b in g]),delta=mean(d),ci95=interval,
            seed_deltas=dict(zip(sets,[mean(diffs([g])) for g in groups])))
    return report


if __name__=='__main__':
    directory=Path(sys.argv[1])
    files=list(directory.glob('*.json'))
    rows=dict(trial(f) for f in files)
    assert len(rows)==len(files)
    report=describe(rows)
    report['bytes']=sum(f.stat().st_size for f in files)
    report['legs']={}
    if directory.name=='formal':
        plan=json.loads((directory.parent/'plan.json').read_text(encoding='utf8'))
        assert set(rows)=={(s,l,t) for s in plan['seeds'] for l in range(4) for t in [False,True]}
    for leg in range(4):
        pairs=[]
        for (seed,l,t),item in sorted(rows.items()):
            if l==leg and not t:
                a,b=item['length'],rows[seed,l,True]['length']
                if a is not None and b is not None:
                    pairs.append(b-a)
        report['legs'][leg]=dict(pairs=len(pairs),delta_m=mean(pairs))
    print(json.dumps(report,indent=2))
