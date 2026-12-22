"""复核完整配对批次。原始记录只读，缺测与失败均保留。"""
from pathlib import Path
import json
import sys
import statistics
import numpy as np
from paired_map import compare
from audit_map import evaluate
from backend import backend
from graph_check import inspect
from batch import manifest,sha

def report(folder,supplement=None):
    plan=json.loads((folder/'plan.json').read_text())
    if supplement:
        extra=json.loads((supplement/'plan.json').read_text())
        if (extra['original']!=sha(folder/'plan.json') or
            any(extra[k]!=plan[k] for k in ('commit','inputs','environment')) or
            extra['runs']!=[j for j in plan['runs'] if j['id']=='rgbd-83']):
            raise ValueError('补测输入不一致')
    byseed={}
    records=[]
    for job in plan['runs']:
        name=job['id']
        path=folder/name
        rec=json.loads((folder/(name+'.json')).read_text())
        if rec['plan']!=sha(folder/'plan.json') or rec['files']!=manifest(path):
            raise ValueError('回执不匹配 '+name)
        task=json.loads((path/'task.json').read_text())
        group=byseed.setdefault(task['seed'],[])
        row=dict(id=name,seed=task['seed'],profile=task['profile'],exit=rec['returncode'],
                 seconds=rec['seconds'],bytes=rec['bytes'])
        if supplement and name=='rgbd-83':
            if not rec['returncode']:
                raise ValueError('禁止替换完整记录')
            path=supplement/name
            rec=json.loads((supplement/(name+'.json')).read_text())
            if (rec['plan']!=sha(supplement/'plan.json') or rec['files']!=manifest(path)
                or json.loads((path/'task.json').read_text())!=task):
                raise ValueError('补测回执或任务不符')
            row.update(original_exit=row['exit'],supplement=rec['plan'],exit=rec['returncode'],
                       seconds=rec['seconds'],bytes=rec['bytes'])
        if rec.get('seconds_lower_bound_only'):
            row.update(seconds_lower_bound=row['seconds'],seconds=None)
        row['client_exit']=rec['client_exit']
        records.append(row)
        if rec['returncode']!=0 or rec['client_exit']!=0:
            continue
        beats=[json.loads(l) for l in (path.parent/(name+'.heartbeat')).read_text().splitlines()]
        ticks=np.subtract(beats[-1]['cpu_ticks'],beats[0]['cpu_ticks'])
        row.update(wsl_min_free_kib=min(b['MemAvailable'] for b in beats),
                   wsl_busy_fraction=float(1-(ticks[3]+ticks[4])/ticks.sum()),
                   wsl_swap_writes=beats[-1]['pswpout']-beats[0]['pswpout'])
        try:
            row['grid']=evaluate(path,render=False)
            row['updates']=backend(path)
            if task['profile']!='planar':
                graph=inspect(path)
                graph.pop('paired',None)
                row['graph']=graph
            group.append(path)
        except (ValueError,KeyError,FileNotFoundError) as e:
            row['missing']=str(e).replace(str(folder),'')
    groups=[]
    for seed,paths in byseed.items():
        if len(paths)!=3:
            groups.append(dict(seed=seed,missing=True))
            continue
        try:
            summary=compare(paths)
        except (ValueError,IndexError,FileNotFoundError) as e:
            groups.append(dict(seed=seed,missing=True,reason=str(e).replace(str(folder),'')))
            continue
        for row in summary['runs']:
            row['delta_m']=row['slam']['ate_m']-row['wheel']['ate_m']
        groups.append(dict(seed=seed,**summary))
    base=[r['seconds'] for r in records if r['profile']=='planar']
    verdict={}
    for profile in ('planar','cloud','rgbd'):
        group=[r for r in records if r['profile']==profile]
        valid=[r for r in group if not r['exit'] and r['client_exit']==0 and 'missing' not in r
               and r['grid']['deck_contact_samples']==0 and r['grid']['swept_clearance_bound_m']>0]
        delta=[r['delta_m'] for g in groups for r in g.get('runs',[]) if r['profile']==profile]
        ratio=(statistics.mean(r['seconds'] for r in group)/statistics.mean(base)
               if None not in base and all(r['seconds'] is not None for r in group) else None)
        eligible=(len(valid)==len(delta)==len(group)==3 and len(groups)==3 and
                  all(g.get('common_samples',0)>=369 for g in groups))
        verdict[profile]=dict(slots=len(group),attempts=len(group)+sum('supplement' in r for r in group),
              valid=len(valid),relative_time=ratio,
              delta_m=statistics.mean(delta) if delta else None,eligible=eligible,
              numeric_threshold=eligible and statistics.mean(delta)<=-.01 and ratio is not None and ratio<=1.5)
    return dict(commit=plan['commit'],plan=sha(folder/'plan.json'),records=records,groups=groups,
                interpretation='补测描述' if supplement else '原始批次',
                attempts=sum(v['attempts'] for v in verdict.values()),verdict=verdict)

if __name__=='__main__':
    print(json.dumps(report(*map(Path,sys.argv[1:])),indent=2,allow_nan=False))
