"""从公开的共同时间网格重新计算建图误差。"""
import hashlib
import json
from pathlib import Path
from statistics import mean
import numpy as np
from paired_map import T,metrics

HERE=Path(__file__).resolve().parent/'results/maps'
LABEL={'planar':'二维激光','cloud':'点云','rgbd':'彩色与深度'}

def require(ok):
    if not ok:
        raise ValueError('配对统计不符')

def replay():
    base=hashlib.sha256((HERE/'map-v1.json').read_bytes()).hexdigest()
    addon=hashlib.sha256((HERE/'map-supplement.json').read_bytes()).hexdigest()
    with np.load(HERE/'poses.npz',allow_pickle=False) as f:
        require(np.array_equal(f['relative_s'],T))
        for name in ('original','complete'):
            doc=json.loads((HERE/(name+'.json')).read_bytes())
            extra=name=='complete'
            require(doc['plan']==base and doc['attempts']==9+extra)
            records={r['id']:r for r in doc['records']}
            require(len(records)==9)
            interrupted=records['rgbd-83']
            if extra:
                require(interrupted['supplement']==addon and interrupted['original_exit']=='interrupted')
            else:
                require(interrupted['exit']=='interrupted' and interrupted['seconds'] is None)
            print(doc['interpretation'],doc['attempts'],'次尝试')
            stats={k:[] for k in LABEL}
            for g in doc['groups']:
                if g.get('missing'):
                    require(not extra and g['seed']==83)
                    continue
                require({r['profile'] for r in g['runs']}==LABEL.keys())
                data=[f[r['run']] for r in g['runs']]
                require(all(a.shape==(410,10) and np.isfinite(a).all() for a in data))
                valid=np.logical_and.reduce([a[:,9]==1 for a in data])
                require(valid.sum()==g['common_samples'])
                for r,a in zip(g['runs'],data):
                    require(r['run']==r['profile']+'-'+str(g['seed']) and records[r['run']]['exit']==0)
                    values=[]
                    for mode,j in [('slam',6),('wheel',3)]:
                        m=metrics(a[:,j:j+3],a[:,:3],valid)
                        for k,v in m.items():
                            require(abs(r[mode][k]-v)<1e-10)
                        values.append(m)
                    s,w=values
                    stats[r['profile']].append((s['ate_m'],s['rpe_1s_m'],s['ate_m']-w['ate_m']))
            for k,rows in stats.items():
                require(len(rows)==2+extra)
                ate,rpe,diff=[1000*mean(column) for column in zip(*rows)]
                v=doc['verdict'][k]
                require(abs(diff-v['delta_m']*1000)<1e-7)
                require(v['eligible']==extra and v['numeric_threshold']==(extra and k!='rgbd'))
                print(f'{LABEL[k]}，{len(rows)} 组，ATE {ate:.3f}，一秒 RPE {rpe:.3f}，相对轮速差 {diff:+.3f} 毫米')

if __name__=='__main__':
    replay()
