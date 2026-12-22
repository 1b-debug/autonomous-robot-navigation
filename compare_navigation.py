"""配对单位为任务配置，不将同一条轨迹拆成独立样本。"""
from collections import defaultdict
import json
from pathlib import Path
from statistics import mean
import sys

POLICIES=('fixed','adaptive','slow','matched','speed','inflate')
PLANNERS=('navfn/mppi','rrt/mppi','navfn/dwb')
FAULTS=('clean','noise','bias','loss','delay','outage')


def summarize(group):
    completed=[r['duration'] for r in group if r['success']]
    return dict(n=len(group),success=sum(r['success'] for r in group),
                returned=sum(r['accepted'] for r in group),
                timed_out=sum(r['timeout_goal'] or r['timeout_wall'] for r in group),
                rate=mean(r['success'] for r in group),
                contacts=sum(r['contact'] is True for r in group),
                missing_contacts=sum(r['contact'] is None for r in group),
                success_s=mean(completed) if completed else None,
                penalized_s=mean(r['penalty'] for r in group))


def paired(rows,levels):
    if any(set(g)!=set(levels) for g in rows.values()):
        raise ValueError('配对不完整')
    base=levels[0]
    out={}
    for label in levels:
        pairs=[(g[base],g[label]) for g in rows.values()]
        successful=[(a['duration'],b['duration']) for a,b in pairs if a['success'] and b['success']]
        result=summarize([b for a,b in pairs])
        result.update(gain=sum(not a['success'] and b['success'] for a,b in pairs),
                      lost=sum(a['success'] and not b['success'] for a,b in pairs),
                      common=len(successful),paired_diff_s=mean(b-a for a,b in successful) if successful else None,
                      paired_ratio=mean(b for a,b in successful)/mean(a for a,b in successful) if successful else None,
                      paired_penalty_s=mean(b['penalty']-a['penalty'] for a,b in pairs))
        adjusted=[(a['dispatch']['duration'],b['dispatch']['duration']) for a,b in pairs
                  if a['success'] and b['success'] and 'dispatch' in a and 'dispatch' in b]
        result['dispatch_common']=len(adjusted)
        result['dispatch_ratio']=(mean(b for a,b in adjusted)/mean(a for a,b in adjusted)
                                  if adjusted else None)
        result['dispatch_diff_s']=mean(b-a for a,b in adjusted) if adjusted else None
        out[label]=result
    return out


def compare(data):
    rows=data['records']
    if len(rows)!=data['expected'] or len(rows)!=58 or len({r['id'] for r in rows})!=58:
        raise ValueError('仅对完整矩阵作比较')
    plan,noise,study=(defaultdict(dict) for _ in range(3))
    basics={}
    for r in rows:
        key=(r['scene'],r['mission'],r['seed'])
        pair=r['planner']+'/'+r['controller']
        if r['block']=='plan' and r['strategy']=='fixed':
            if r['fault']=='clean':
                plan[key][pair]=r
            if pair==PLANNERS[0] and r['scene']=='M01':
                noise[key][r['fault']]=r
                if r['fault']=='clean':
                    basics[r['id']]=r.get('realtime')
        elif r['block']=='study' and pair==PLANNERS[0]:
            study[key+(r['fault'],)][r['strategy']]=r
        else:
            raise ValueError(r['id'])
    if (len(plan),len(noise),len(study),len(basics))!=(4,2,6,2):
        raise ValueError('分层数不符')
    for group in [*plan.values(),*noise.values(),*study.values()]:
        if len({json.dumps([r.get('route'),r.get('walker')],sort_keys=True)
                for r in group.values() if 'route' in r})>1:
            raise ValueError('组内路线或移动脚本不同')
    summary=paired(study,POLICIES)
    a,f=summary['adaptive'],summary['fixed']
    faults=[r['id'] for r in rows if r['issues'] or r['contact'] is None or r['exit']=='interrupted']
    threshold=(a['gain']-a['lost']>=1 and a['common']>0 and a['paired_ratio']<=1.20
               and a['paired_penalty_s']<=0 and a['contacts']<=f['contacts'])
    active={k:v for k,v in study.items() if all(r.get('triggered') for r in v.values())}
    return dict(planners=paired(plan,PLANNERS),degradation=paired(noise,FAULTS),
                fully_triggered_only=paired(active,POLICIES) if active else None,
                all_attempts_numeric=threshold,
                policies=summary,realtime=basics,needs_review=faults,
                primary_numeric_threshold=None if faults else threshold)


if __name__=='__main__':
    print(json.dumps(compare(json.loads(Path(sys.argv[1]).read_bytes())),indent=2,allow_nan=False))
