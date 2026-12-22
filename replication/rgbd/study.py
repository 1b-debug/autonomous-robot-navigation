"""单机顺序回放，评测在两个子进程均退出后执行。"""
import csv
import hashlib
import json
import sys
import subprocess
import time
import statistics
import sqlite3
from pathlib import Path
import numpy as np

def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()

def evaluate(a,b,t,truth):
    def load(f):
        with f.open() as stream:
            rows=list(csv.DictReader(stream))
        assert np.array_equal(t,[float(r['t']) for r in rows])
        ok=np.array([int(r['ok']) for r in rows],dtype=bool)
        xyz=np.array([[float(r[k] or 'nan') for k in 'xyz'] for r in rows])
        assert np.array_equal(ok,np.isfinite(xyz).all(axis=1))
        return xyz,ok,np.array([float(r['ms']) for r in rows])
    x,y=load(a),load(b)
    mask=x[1]&y[1]
    with truth.open() as stream:
        gt=np.array([[float(r[k]) for k in ('t','x','y','z')] for r in csv.DictReader(stream) if r['name']=='rover01'])
    ts=gt[:,0]
    assert np.all(np.diff(ts)>0) and ts[0]<=t[0] and t[-1]<=ts[-1]
    i=np.searchsorted(ts,t).clip(1,len(ts)-1)
    assert (ts[i]-ts[i-1]).max()<.10
    ref=np.column_stack([np.interp(t,ts,col) for col in gt[:,1:].T])
    ref-=ref[0].copy()
    def score(group):
        xyz,ok,cost=group
        e=np.linalg.norm(xyz-ref,axis=1)
        def rms(m):
            return float(np.sqrt(np.mean(e[m]**2))) if m.any() else None
        return dict(lost=int((~ok).sum()),lost_ratio=float((~ok).mean()),
                    lost_s=float(np.sum(np.diff(t)*(~ok[:-1]))),
                    own_ate_m=rms(ok),common_ate_m=rms(mask),
                    mean_ms=float(cost.mean()),p95_ms=float(np.percentile(cost,95)),
                    last_valid_s=float(t[ok][-1]) if ok.any() else None)
    return dict(n=len(t),common=int(mask.sum()),first=t[0],last=t[-1],
                max_gap=float(np.diff(t).max()),F2F=score(x),F2M=score(y))

def main(folder,action):
    root=folder.parent/'sync-dev-rgbd'
    db=root/'graph.db'
    truth=root/'truth.csv'
    with sqlite3.connect(db.resolve().as_uri()+'?mode=ro',uri=True) as c:
        t=np.array([r[0] for r in c.execute('SELECT stamp FROM Node ORDER BY stamp')])
    assert len(t)==101 and np.all(np.diff(t)>0)
    files={f.name:sha(f) for f in [db,truth,folder/'replay',Path('study.py'),Path('replay.cpp'),Path('build.sh')]}
    def store(name,data):
        with (folder/name).open('x') as f:
            json.dump(data,f,indent=2,ensure_ascii=False,allow_nan=False)
    if action=='plan':
        pilot={}
        for m in ['F2F','F2M']:
            with (folder/('pilot-'+m+'.csv')).open() as stream:
                times=[float(r['ms']) for r in csv.DictReader(stream)]
            pilot[m]=dict(n=len(times),mean_ms=statistics.mean(times),std_ms=statistics.stdev(times))
        store('plan.json',dict(id='D04',created_utc=time.strftime('%FT%TZ',time.gmtime()),
              source='https://arxiv.org/html/2403.06341v1 Table 6',kind='替代验证',
              hypothesis='F2M 相比 F2F 降低失跟率至少5个百分点，共同有效帧 ATE 不恶化超过0.02 m，平均处理时间不超过2倍。若共同覆盖不足80%仅描述，不确认。',
              route='M01 sync-dev-rgbd，种子23，101个存储节点，唯一独立任务。两组各一次，随机种子37，全部节点。开发预试另用 graph-rgbd-1 前16帧。',
              endpoint='空变换/101。首时刻原点平移，三维真值插值间隔低于0.1秒。共同有效位置RMSE、各自RMSE、失跟至下一帧时长和耗时均值与P95。无帧级推断。',
              variants=['F2F/光流','F2M/特征匹配'],env='Ubuntu24.04 RTAB-Map 0.23.14 OpenCV 4.6.0 g++ 13.3.0 NumPy 1.26.4',
              limits='单进程各30秒，总90秒，新增磁盘20MiB，失败保留，无重试，两次结束后停止。',pilot=pilot,sha256=files))
        print(sha(folder/'plan.json'))
        return
    if action=='run':
        assert files==json.loads((folder/'plan.json').read_text())['sha256']
        for m in ('F2F','F2M'):
            now=time.time()
            with (folder/(m+'.log')).open('x') as f:
                cmd=['/usr/bin/time','-v','timeout','30',str(folder/'replay'),str(db),m,'37','101',str(folder/(m+'.csv'))]
                p=subprocess.run(cmd,stdout=f,stderr=subprocess.STDOUT)
            store(m+'.json',dict(cmd=cmd,start=now,end=time.time(),exit=p.returncode))
            p.check_returncode()
    result=evaluate(folder/'F2F.csv',folder/'F2M.csv',t,truth)
    if action=='run':
        store('result.json',result)
        store('outputs.json',{p.name:sha(p) for p in folder.iterdir() if p.is_file()})
    print(json.dumps(result,indent=2))

if __name__=='__main__':
    main(Path(sys.argv[1]),sys.argv[2])
