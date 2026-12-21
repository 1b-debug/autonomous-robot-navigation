"""校验 Gazebo 标定动作与原始传感器记录，判据限开发测试。"""
import csv, json, math, sys
from pathlib import Path
from collections import Counter

def check(folder):
    def rows(name):
        with (folder/name).open() as f:
            return list(csv.DictReader(f))
    if (folder/'exit').read_text().strip()!='0':
        raise ValueError('非正常退出')
    task=json.loads((folder/'task.json').read_text())
    profile=json.loads((folder/'calibration.json').read_text())['profile']
    samples=rows('sensors.csv')
    counts=Counter(s['topic'] for s in samples)
    expected={'/scan','/imu','/odom'}|{'planar':set(),'cloud':{'/lidar3d/points'},'rgbd':{'/rgbd/image','/rgbd/depth_image'}}[profile]
    if set(counts)!=expected or min(counts.values())<20:
        raise ValueError(counts)
    for topic in expected:
        series=[s for s in samples if s['topic']==topic]
        if any(float(a['time'])>=float(b['time']) for a,b in zip(series,series[1:])):
            raise ValueError('时戳异常 '+topic)
        if any(int(s['n'])<=0 for s in series):
            raise ValueError('空数据')
    poses=rows('truth.csv')
    p=[r for r in poses if r['name']=='rover01']
    def yaw(r):
        return 2*math.atan2(float(r['qz']),float(r['qw']))
    dx=float(p[-1]['x'])-float(p[0]['x'])
    delta=yaw(p[-1])-yaw(p[0])
    hit=rows('contacts.csv')
    if task.get('contact_test'):
        if not hit or not any('test_barrier' in h['a']+h['b'] for h in hit) or dx>.5:
            raise ValueError('挡板正例未触发')
    elif hit or abs(dx-.9)>.05 or abs(delta-1.3)>.1:
        raise ValueError((dx,delta,len(hit)))
    if task['walker']:
        y=[float(r['y']) for r in poses if r['name']=='walker']
        if not (min(y)<-1 and max(y)>1 and y[-1]<.5):
            raise ValueError('未完成横穿折返')
    return dict(folder=folder.name,profile=profile,counts=counts,dx_m=dx,yaw_rad=delta,contact_samples=len(hit))

if __name__=='__main__':
    print(json.dumps([check(Path(s)) for s in sys.argv[1:]],indent=2))
