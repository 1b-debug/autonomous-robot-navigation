"""从目标事件、末端姿态与停稳片段复核成功条件。无需 ROS。"""
import hashlib
import json
import math
from pathlib import Path
from compare_navigation import compare

HERE=Path(__file__).resolve().parent/'results/navigation'

def require(ok,message):
    if not ok:
        raise ValueError(message)

def verify(row,job):
    key=row['id']
    require(key==job['id'],'清单顺序或编号不匹配')
    args=job['args']
    for k in ('seed','scene','mission','strategy','fault','controller','planner'):
        require(str(row[k])==args[args.index('--'+k)+1],key+' 条件不符')
    w=row['witness']
    ok=False
    if w is not None:
        require(row['accepted'] and row['route'][1:]==[w['goal']],key+' 路线不符')
        t,x,y,z,q=w['truth']
        a,b,c=w['goal']
        require(abs(t-w['end'])<=.1,key+' 末端时间不符')
        pos=math.hypot(x-a,y-b)
        yaw=abs(math.remainder(2*math.atan2(z,q)-c,math.tau))
        seconds=w['end']-w['start']
        stop=w['tail']
        require(bool(stop) and all(0<=stop[-1][0]-v[0]<=.500001 for v in stop),key+' 停车窗口不符')
        still=len(stop)>=5 and all(max(abs(v),abs(omega))<.01 for _,v,omega in stop)
        audit=row.get('scan',row.get('route_audit'))
        if audit:
            goal=audit['goals'][0]
            require(abs(pos-goal['position_error_m'])<1e-9 and
                    abs(yaw-goal['angle_error_rad'])<1e-9 and
                    still==audit['stopped'] and seconds==row['duration'] and
                    row['samples']==audit['deck_contact_samples'],key+' 端点证据不符')
            ok=(row['exit']==row['client']==0 and 0<seconds<=75 and still and
                pos<=.30 and yaw<=.30 and row['samples']==0 and
                row['return_state']=='SUCCEEDED' and audit['amcl_samples']>0)
    else:
        require(not row['accepted'],key+' 缺目标')
    require(row['success']==ok and row['penalty']==(seconds if ok else 75),key+' 判定不符')
    if 'timing' in row:
        timing=row['timing']
        real=timing['rtf']>=.9
        for name,target in [('cmd_vel_nav',10),('drive_cmd',20),('amcl_pose',10)]:
            record=timing['topics'][name]
            for k in ('sim','wall'):
                rate=record['n']/timing[k+'_s']
                require(abs(rate-record['hz_'+k])<1e-8,key+' 速率不符')
                real=real and rate>=target
        require(real==row['realtime'],key+' 实时判定不符')

def replay(root=HERE,partial=False):
    data=json.loads((root/'records.json').read_bytes())
    buf=(root/'plan.json').read_bytes()
    plan=json.loads(buf)
    require(data['plan']==hashlib.sha256(buf).hexdigest() and
            data['commit']==plan['commit'] and data['expected']==len(plan['runs']),'输入不符')
    for i,r in enumerate(data['records']):
        verify(r,plan['runs'][i])
    if not partial:
        result=compare(data)
        require(result==data['summary'],'统计表不符')
        for k in ('planners','degradation','policies'):
            for label,s in result[k].items():
                print(f"{label:16} 到达 {s['success']}/{s['n']}，接触 {s['contacts']}，超时 {s['timed_out']}，惩罚均值 {s['penalized_s']:.3f} 秒")
        print('需单列核查的运行',len(result['needs_review']))
    return len(data['records'])

if __name__=='__main__':
    print('已复核',replay(),'次尝试')
