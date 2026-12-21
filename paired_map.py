"""三配置按相对出发时刻取交集。仅离线计算，不做配准拟合。"""
import csv
import json
from pathlib import Path
import sys
import numpy as np

T=np.arange(410)/10

def wrap(a):
    return np.arctan2(np.sin(a),np.cos(a))

def read(root,file):
    with (root/file).open() as stream:
        rows=[r for r in csv.DictReader(stream) if r.get('name','rover01')=='rover01']
    def col(k):
        return np.array([float(r[k]) for r in rows])
    if 'yaw' in rows[0]:
        angle=col('yaw')
    else:
        x,y,z,w=[col(k) for k in ['qx','qy','qz','qw']]
        angle=np.arctan2(2*(w*z+x*y),1-2*(y*y+z*z))
    data=np.column_stack([col('t'),col('x'),col('y'),np.unwrap(angle)])
    if len(data)<2 or not np.isfinite(data).all() or np.any(np.diff(data[:,0])<=0):
        raise ValueError(str(root/file)+' 无效样本或时钟倒退')
    return data,col

def align(data,t):
    ts=data[:,0]
    i=np.searchsorted(ts,t).clip(1,len(ts)-1)
    ok=(t>=ts[0])&(t<=ts[-1])&((ts[i]-ts[i-1]<.25)|(ts[i]==t)|(ts[i-1]==t))
    return np.column_stack([np.interp(t,ts,x) for x in data[:,1:].T]),ok

def relative(p):
    d=p[10:]-p[:-10]
    c,s=np.cos(p[:-10,2]),np.sin(p[:-10,2])
    return np.column_stack([c*d[:,0]+s*d[:,1],-s*d[:,0]+c*d[:,1],wrap(d[:,2])])

def metrics(p,ref,mask):
    e=(p-ref)[mask]
    r=(relative(p)-relative(ref))[mask[10:]&mask[:-10]]
    if len(r)==0:
        raise ValueError('无可比较样本')
    def rms(a):
        return float(np.sqrt((a*a).sum()/len(a)))
    return dict(ate_m=rms(e[:,:2]),max_m=float(np.max(np.linalg.norm(e[:,:2],axis=1))),
                yaw_rmse_rad=rms(wrap(e[:,2])),rpe_1s_m=rms(r[:,:2]),
                rpe_1s_rad=rms(wrap(r[:,2])),pairs=len(r))

def load(root):
    if (root/'exit').read_text().strip()!='0':
        raise ValueError('运行失败，须保留在分母内')
    task=json.loads((root/'task.json').read_text())
    grid=json.loads((root/'grid.json').read_text())
    if task['map']!='M01' or not task['mapping'] or grid['drive_end']-grid['drive_start']<41:
        raise ValueError('不符合 M01 往返协议')
    t=T+grid['drive_start']
    pose=task['route_xy_yaw'][0]
    if pose[2]!=0:
        raise ValueError('出生朝向须为零')
    truth,_=read(root,'truth.csv')
    wheel,w=read(root,'wheel.csv')
    est,m=read(root,'mapped.csv')
    gt,g=align(truth,t)
    odom,o=align(wheel,t)
    slam,a=align(est,t)
    wall=np.interp(t,wheel[:,0],w('wall'))
    age=m('received_sim')-est[:,0]
    in_run=(est[:,0]>=t[0])&(est[:,0]<=t[-1])
    out=dict(run=root.name,profile=task['profile'],seed=task['seed'],
             valid_ratio=float((a&g&o).mean()),missing_s=float((~a).sum()/10),
             truth_missing=int((~g).sum()),wheel_missing=int((~o).sum()),
             last_map_age_s=grid['drive_end']-grid['stamp'],
             tf_age_p50_p95_max_s=np.percentile(age[in_run],[50,95,100]).tolist(),
             wheel_receive_rtf=float((t[-1]-t[0])/(wall[-1]-wall[0])))
    return out,gt,odom+pose,slam+pose,a&g&o

def compare(roots):
    data=[load(p) for p in roots]
    if len({row[0]['seed'] for row in data})!=1 or len({row[0]['profile'] for row in data})!=len(data):
        raise ValueError('需要同种子、不同配置')
    mask=np.logical_and.reduce([row[-1] for row in data])
    results=[]
    for out,gt,odom,slam,valid in data:
        out.update(slam=metrics(slam,gt,mask),wheel=metrics(odom,gt,mask),
                   own_grid_slam=metrics(slam,gt,valid))
        results.append(out)
    return dict(common_samples=int(mask.sum()),total=len(T),runs=results)

if __name__=='__main__':
    print(json.dumps(compare(list(map(Path,sys.argv[1:]))),indent=2,allow_nan=False))
