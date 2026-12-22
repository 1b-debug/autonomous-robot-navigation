"""离线汇总建图事件。未收到后端消息不等价于算法失跟。"""
from pathlib import Path
import csv
import json
import sys
import numpy as np

def backend(root):
    profile=json.loads((root/'task.json').read_text())['profile']
    start=json.loads((root/'grid.json').read_text())['drive_start']
    with (root/'updates.csv').open() as f:
        obs=list(csv.DictReader(f))
    topics={'planar':['scan','pose'],'cloud':['lidar3d/points','info'],
            'rgbd':['rgbd/image','rgbd/depth_image','info']}[profile]
    out={}
    for topic in [*topics,'map']:
        rows=[r for r in obs if r['topic']==topic and start<=float(r['measurement'])<start+41]
        if not rows:
            raise ValueError('无更新 '+topic)
        stamps=np.array([float(r['measurement']) for r in rows])-start
        age=np.array([float(r['sim']) for r in rows])-start-stamps
        gaps=np.diff(np.r_[0.,np.unique(stamps),41.])
        out[topic]=dict(events=len(rows),distinct=len(np.unique(stamps)),hz=len(rows)/41,
                        max_gap_s=float(gaps.max()),uncovered_after_1s_s=float(np.maximum(gaps-1,0).sum()),
                        age_p50_p95_max_s=np.percentile(age,[50,95,100]).tolist())
        if topic=='info':
            out[topic].update(loop_messages=sum(int(r['closure'])>0 for r in rows),
                              proximity_messages=sum(int(r['proximity'])>0 for r in rows))
    return out

if __name__=='__main__':
    print(json.dumps({p.name:backend(p) for p in map(Path,sys.argv[1:])},indent=2,allow_nan=False))
