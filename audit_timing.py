"""从旁路订阅到达时间复算，不把发布间隔误称为算法求解时间。"""
import csv
import json
from pathlib import Path
import sys
import numpy as np

def quant(a):
    return np.percentile(a,[50,95,100]).tolist() if len(a) else None

def profile(folder,dispatch=False):
    def lines(f):
        return [json.loads(l) for l in (folder/f).read_text().splitlines()]
    events=lines('goals.jsonl')
    start,end=events[0]['start'],events[-1]['end']
    if not end>start:
        raise ValueError('任务时间区间异常')
    obs=lines('timing.jsonl')
    def topic(k):
        return [r for r in obs if r[0]==k and start<=r[1]<=end]
    clock=np.array([[r[1],r[2]] for r in obs if r[0]=='odom'])
    if dispatch:
        sent=events[0]['sent_wall']
        if not clock[0,1]<=sent<clock[-1,1] or not np.all(np.diff(clock[:,1])>0):
            raise ValueError('发送时刻不在旁路时钟覆盖内')
        start=float(np.interp(sent,clock[:,1],clock[:,0]))
        if start>=end:
            raise ValueError('派发窗口无效')
    if clock[0,0]>start or clock[-1,0]<end or (np.diff(clock[:,0])<0).any():
        raise ValueError('里程计时间未覆盖任务，或时钟倒退')
    wall=float(np.diff(np.interp([start,end],clock[:,0],clock[:,1]))[0])
    sim=end-start
    rates={}
    for k in ('cmd_vel_nav','cmd_vel_smoothed','cmd_vel','drive_cmd','odom','scan','amcl_pose','tf_map','tf_odom','plan'):
        group=topic(k)
        received=[row[2] for row in group]
        delay=[(row[1]-row[3])*1000 for row in group if row[3] is not None]
        rates[k]=dict(n=len(group),hz_sim=len(group)/sim,hz_wall=len(group)/wall,
                      wall_gap_ms=quant(1000*np.diff(received)),signed_stamp_age_ms=quant(delay))
    lengths=[]
    turns=[]
    sent=events[0].get('sent_wall')
    first=next((r[2] for r in obs if r[0]=='plan' and len(r[4])>=2
                and sent is not None and r[2]>=sent and r[1]<=end),None)
    for row in topic('plan'):
        if len(row[4])<2:
            continue
        d=np.diff(np.array(row[4]),axis=0)
        r=np.linalg.norm(d,axis=1)
        lengths.append(float(r.sum()))
        u=d[r>1e-6]
        turns.append(float(np.abs(np.diff(np.unwrap(np.arctan2(u[:,1],u[:,0])))).sum()))
    with (folder/'truth.csv').open() as f:
        truth=[r for r in csv.DictReader(f) if start<=float(r['t'])<=end]
    def xy(name):
        return np.array([[float(r[k]) for k in ('t','x','y')] for r in truth if r['name']==name])
    gt=xy('rover01')
    walker=xy('walker')
    x,y=gt[:,1:].T
    dist=np.full(len(gt),np.inf)
    for b in json.loads((folder/'geometry.json').read_text()):
        if b['z']>.23 or b['z']+b['h']<=.001:
            continue
        dx=np.abs(x-b['x'])-b['w']/2
        dy=np.abs(y-b['y'])-b['d']/2
        dist=np.minimum(dist,np.hypot(dx.clip(min=0),dy.clip(min=0))+np.maximum(dx,dy).clip(max=0))
    if len(walker):
        radius=json.loads((folder/'task.json').read_text())['walker'].get('radius',.22)
        dist=np.minimum(dist,np.hypot(x-np.interp(gt[:,0],walker[:,0],walker[:,1]),
                                    y-np.interp(gt[:,0],walker[:,0],walker[:,2]))-radius)
    elif json.loads((folder/'task.json').read_text())['walker']:
        raise ValueError('没有行人轨迹')
    return dict(run=folder.name,sim_s=sim,wall_s=wall,rtf=sim/wall,topics=rates,
                start_sim=start,dispatch_corrected=dispatch,
                first_path_wall_ms=(first-sent)*1000 if first is not None else None,
                travel_m=float(np.linalg.norm(np.diff(gt[:,1:],axis=0),axis=1).sum()),
                min_circle_clearance_m=float(dist.min()-.26),plans=len(lengths),
                extra_plans=max(0,len(lengths)-len(events)),path_length_m=quant(lengths),
                turn_sum_rad=quant(turns))

if __name__=='__main__':
    print(json.dumps([profile(Path(p)) for p in sys.argv[1:]],indent=2,allow_nan=False))
