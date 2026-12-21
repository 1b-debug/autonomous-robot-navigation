"""关闭数据库后离线核对点云、视觉、约束及轮速基线。"""
import sqlite3
from pathlib import Path
import csv,json,sys
import numpy as np

def inspect(root):
    if int((root/'exit').read_text())!=0:
        raise ValueError('须正常退出后复算')
    with sqlite3.connect((root/'graph.db').resolve().as_uri()+'?mode=ro',uri=True) as db:
        if db.execute('PRAGMA integrity_check').fetchall()!=[('ok',)]:
            raise ValueError('数据库完整性检查失败')
        counts={t:db.execute('SELECT COUNT(*) FROM '+t).fetchone()[0] for t in ('Node','Feature','Word')}
        for field in ('scan','image','depth','obstacle_cells'):
            counts[field]=db.execute('SELECT COUNT(*) FROM Data WHERE length('+field+')>0').fetchone()[0]
        counts['link_types']=dict(db.execute('SELECT type, COUNT(*) FROM Link GROUP BY type'))
    def load(file, cols):
        with (root/file).open() as f:
            return np.array([[float(row[c]) for c in cols] for row in csv.DictReader(f) if row.get('name','rover01')=='rover01'])
    truth=load('truth.csv',['t','x','y'])
    if (root/'wheel.csv').exists():
        from paired_map import compare
        counts['paired']=compare([root])['runs'][0]
    else:
        track=load('mapped.csv',['t','x','y','odom_x','odom_y'])
        # 旧版轮速由最近一次回调填入，时戳可能不同，仅作诊断
        delta=track[:,1:3]-track[:,3:5]
        counts['max_change_from_recent_wheel_m']=float(np.linalg.norm(delta,axis=1).max())
    counts['truth_rows']=len(truth)
    return counts
if __name__=='__main__':
    print(json.dumps(inspect(Path(sys.argv[1])),indent=2))
