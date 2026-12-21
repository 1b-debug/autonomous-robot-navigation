"""从实际输出检查失联停车、限速以及参数服务应答。"""
import csv
import json
import sys
from pathlib import Path
import numpy as np

def audit(folder):
    def read(f):
        with (folder/f).open() as s:
            return list(csv.DictReader(s))
    task=json.loads((folder/'task.json').read_text())
    drive=read('drive.csv')
    changes=read('inflation.csv')
    odom=read('trajectory.csv')
    start=json.loads((folder/'goals.jsonl').read_text().splitlines()[0])['start']
    drive=[d for d in drive if float(d['sim'])>=start]
    def val(k):
        return np.array([float(d[k]) for d in drive])
    v,w,t,tc,limit=map(val,('v','w','sim','command','limit'))
    if not (np.diff(t)>0).all() or not np.isfinite(v+w+t+tc+limit).all():
        raise ValueError('驱动数据无效')
    stale=(t-tc>.2)|(t-val('scan')>.5)
    if np.any(np.abs(v)>limit+1e-9) or np.any((np.abs(v)+np.abs(w))[stale]>0):
        raise ValueError('限速或失联保护失效')
    result=dict(run=folder.name,policy=task['strategy'],commands=len(t),
                limits=sorted(set(limit)),radius=sorted(set(val('radius'))),
                change_acks=len(changes),failed_acks=sum(c['success']!='True' for c in changes),
                active_cap_fraction=float((np.abs(val('v_in'))>limit).mean()),
                spread_q10_q50_q90=np.percentile(val('spread'),[10,50,90]).tolist(),
                mismatch_s=float(np.sum(np.diff(t,append=t[-1])*((val('radius')!=val('global'))|
                                                                (val('radius')!=val('local'))))))
    if 'spread_level' in drive[0]:
        from policy import triggers,limits
        counts={k:0 for k in ('neither','age','spread','both')}
        for d in drive:
            spread=float(d['spread'])
            age=float(d['sim'])-float(d['scan'])
            a,b=triggers(spread,age)
            if (int(d['spread_level']),int(d['age_level']))!=(a,b) or (
                float(d['limit']),float(d['radius']))!=limits(task['strategy'],spread,age):
                raise ValueError('策略记录不一致')
            if d['reason']=='ok':
                counts[('neither','age','spread','both')[2*int(a>0)+int(b>0)]]+=1
        result.update(usable_trigger_counts=counts)
    if task.get('command_loss'):
        last=tc.max()
        if last<start or np.abs(v).max()<.1 or t[-1]-last<1.:
            raise ValueError('没有充分失联证据')
        stop=t[(t>last+.2)&stale][0]
        tail=[(float(r['t']),max(abs(float(r['v'])),abs(float(r['w'])))) for r in odom if float(r['t'])>=stop]
        moving=[i for i,r in enumerate(tail) if r[1]>=.01]
        stationary=tail[(moving[-1]+1) if moving else 0][0]
        result.update(last_command_s=last,zero_after_s=float(stop-last),
                      stopped_after_s=stationary-last,still_s=tail[-1][0]-stationary)
    return result

if __name__=='__main__':
    print(json.dumps([audit(Path(f)) for f in sys.argv[1:]],indent=2,allow_nan=False))
