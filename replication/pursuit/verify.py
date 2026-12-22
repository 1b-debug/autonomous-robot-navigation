"""从每一步的坐标、轮速及状态独立核对运动学和表格。"""
import csv
import json
import math
import statistics
import sys
from pathlib import Path
from study import METHODS, SEEDS, PATH, sha, canonical, gap


def error(x,y):
    def distance(a,b):
        u,v = b[0]-a[0],b[1]-a[1]
        p,q = x-a[0],y-a[1]
        if p*u+q*v<=0 or p*u+q*v>=u*u+v*v:
            return min(math.dist((x,y),a),math.dist((x,y),b))
        return abs(p*v-q*u)/math.hypot(u,v)
    return min(distance(a,b) for a,b in zip(PATH,PATH[1:]))


def audit(root):
    records=json.loads((root/'results.json').read_text(encoding='utf8'))
    assert {(r['seed'],r['method']) for r in records}=={(s,m) for s in SEEDS for m in METHODS}
    assert len(records)==len(SEEDS)*len(METHODS)
    table={}
    for r in records:
        p=root/(r['run']+'.csv')
        assert sha(p)==r['sha256']
        with p.open() as f:
            rows=[{k:float(v) for k,v in row.items()} for row in csv.DictReader(f)]
        errs=[]
        distances=[]
        x,y=PATH[0]
        yaw=0.
        for i,row in enumerate(rows,1):
            assert abs(row['s']-i/20)<1e-10
            v=.03*(row['right']+row['left'])
            w=.2*(row['right']-row['left'])
            assert abs(v-row['v'])<1e-9 and abs(w-row['w'])<1e-9
            h=yaw+w/20
            if abs(w)<1e-7:
                x+=v/20*math.cos(yaw)
                y+=v/20*math.sin(yaw)
            else:
                x+=v/w*(math.sin(h)-math.sin(yaw))
                y+=v/w*(math.cos(yaw)-math.cos(h))
            yaw=h
            assert math.dist((x,y,h),(row['x'],row['y'],row['yaw']))<1e-6
            errs.append(error(row['x'],row['y']))
            distances.append(gap(row['x'],row['y']))
        stopped=all(a['v']==a['w']==0. for a in rows[-10:]) and len(rows)>=10
        success=stopped and math.dist((x,y),PATH[-1])<=.10 and abs(yaw)<=.10
        outcome='contact' if min(distances)<=.26 else 'success' if success else 'timeout'
        assert r['outcome']==outcome and (outcome!='timeout' or len(rows)==600)
        avg=statistics.mean
        vals=dict(seconds=len(rows)/20,penalty=len(rows)/20 if success else 30.,
                  length_m=sum(a['v'] for a in rows)/20,mean_m_s=avg(a['v'] for a in rows),
                  obstacle_m=avg(distances),clearance_m=min(distances)-.26,mean_error_m=avg(errs),
                  stop_steps=sum(a['stop'] for a in rows))
        assert all(abs(v-r[k])<1e-9 for k,v in vals.items())
        table[r['seed'],r['method']]=dict(**vals,outcome=outcome)
    paired=[s for s in SEEDS if all(table[s,m]['outcome']=='success' for m in METHODS)]
    report=dict(common_success=paired,methods={},pairs={})
    for m in METHODS:
        trials=[table[s,m] for s in SEEDS]
        passed=[r for r in trials if r['outcome']=='success']
        report['methods'][m]=dict(success=len(passed),contacts=sum(r['outcome']=='contact' for r in trials),
            avg_penalty=avg(r['penalty'] for r in trials),
            success_s=avg(r['seconds'] for r in passed) if passed else None,
            common_means={k:avg(table[s,m][k] for s in paired) for k in vals} if paired else None)
    for m in ('PP','APP'):
        report['pairs'][m]=[dict(seed=s,error_diff_m=table[s,'RPP']['mean_error_m']-table[s,m]['mean_error_m'],
                                extra_s=table[s,'RPP']['seconds']-table[s,m]['seconds']) for s in paired]
    return report


if __name__=='__main__':
    if not __debug__:
        raise RuntimeError('校验不能关闭断言')
    print(canonical(audit(Path(sys.argv[1]))))
