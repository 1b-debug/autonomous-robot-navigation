"""用仿真真值核对每个任务点。只在闭环运行结束后读取数据。"""
from pathlib import Path
import bisect
import csv
import json
import math
import sys

def angle(x):
    return math.atan2(math.sin(x),math.cos(x))

def evaluate(path):
    def read(name):
        with (path/name).open() as f:
            return list(csv.DictReader(f))
    expected=json.loads((path/'task.json').read_text())['route_xy_yaw'][1:]
    actual=[json.loads(l) for l in (path/'goals.jsonl').read_text().splitlines()]
    truth=[r for r in read('truth.csv') if r['name']=='rover01']
    times=[float(r['t']) for r in truth]
    if not times or times!=sorted(times):
        raise ValueError('无有效真值')
    def nearest(t):
        i=bisect.bisect_left(times,t)
        k=min([max(0,i-1),min(i,len(times)-1)],key=lambda k:abs(times[k]-t))
        if abs(times[k]-t)>.10:
            raise ValueError('时钟对齐失败')
        r=truth[k]
        return float(r['x']),float(r['y']),2*math.atan2(float(r['qz']),float(r['qw']))
    events=[]
    for g in actual:
        x,y,yaw=nearest(g['end'])
        a,b,c=g['goal']
        events.append(dict(position_error_m=math.hypot(x-a,y-b),angle_error_rad=abs(angle(yaw-c)),
                           success=g['result']=='SUCCEEDED',seconds=g['end']-g['start']))
    loc=[]
    for m in read('amcl.csv'):
        t=float(m['t'])
        if times[0]<=t<=times[-1]:
            x,y,_=nearest(t)
            loc.append((x-float(m['x']))**2+(y-float(m['y']))**2)
    contacts=read('contacts.csv')
    odom=read('trajectory.csv')
    still=[v for v in odom if float(v['t'])>=float(odom[-1]['t'])-.5]
    stopped=len(still)>=5 and all(max(abs(float(v['v'])),abs(float(v['w'])))<.01 for v in still)
    valid=(int((path/'exit').read_text())==0 and expected==[g['goal'] for g in actual] and stopped
           and not contacts and bool(loc) and all(e['success'] and e['position_error_m']<=.30
           and e['angle_error_rad']<=.30 for e in events))
    return dict(verified=valid,goals=events,deck_contact_samples=len(contacts),stopped=stopped,
                amcl_samples=len(loc),amcl_position_rmse_m=math.sqrt(sum(loc)/len(loc)) if loc else None)

if __name__=='__main__':
    result=evaluate(Path(sys.argv[1]))
    print(json.dumps(result,indent=2))
    sys.exit(0 if result['verified'] else 1)
