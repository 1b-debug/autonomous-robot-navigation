"""从每帧时戳重新核查退化执行情况和恢复后的轨迹。"""
import csv
import json
import statistics
import random
import numpy as np
import sys
from pathlib import Path
from audit_route import evaluate

def check(folder):
    task=json.loads((folder/'task.json').read_text())
    mode=task['fault']
    with (folder/'scans.csv').open() as fh:
        stream=[r for r in csv.DictReader(fh) if float(r['elapsed'])>=0]
    if not stream:
        raise ValueError('未触发')
    delays=[]
    drops=[]
    errors=[]
    if [int(r['index']) for r in stream]!=list(range(1,len(stream)+1)):
        raise ValueError('帧序号异常')
    for r in stream:
        t=float(r['elapsed'])
        missing=r['event']=='drop'
        expected=(mode=='loss' and int(r['index'])%3==0) or (mode=='outage' and 3<=t<5)
        if missing!=expected:
            raise ValueError('丢帧策略不符')
        if missing:
            drops.append(t)
        else:
            delays.append(float(r['published'])-float(r['received']))
        if 'raw_f32' in r:
            raw=np.frombuffer(bytes.fromhex(r['raw_f32']),dtype='<f4')
            if len(raw)!=360 or (missing and r['sent_f32']):
                raise ValueError('扫描长度或丢帧不符')
            if missing:
                continue
            sent=np.frombuffer(bytes.fromhex(r['sent_f32']),dtype='<f4')
            lo,hi=float(r['min']),float(r['max'])
            valid=np.isfinite(raw)&(raw>=lo)&(raw<=hi)
            pred=raw.copy()
            rng=random.Random((task['seed']<<32)+int(r['index']))
            if mode in ('noise','bias'):
                delta=([rng.gauss(0,.08) for _ in range(int(valid.sum()))]
                       if mode=='noise' else min(.2,.02*t))
                pred[valid]=np.clip(raw[valid].astype(float)+delta,lo,hi)
            if not np.array_equal(pred,sent,equal_nan=True):
                raise ValueError('激光束与预期不符，帧 '+r['index'])
            errors.extend((sent[valid]-raw[valid]).tolist())
    if mode=='delay' and min(delays)<.25-1e-6:
        raise ValueError('延迟队列过早释放')
    if mode=='outage' and (not drops or float(stream[-1]['elapsed'])<5):
        raise ValueError('未观察到完整断流和数据恢复')
    result=evaluate(folder)
    if errors:
        result.update(verified_beams=len(errors),mean_change_m=statistics.mean(errors),
                      rms_change_m=float(np.sqrt(np.mean(np.square(errors)))))
    else:
        result.update(verified_beams=0)
    return dict(mode=mode,scan_count=len(stream),dropped=len(drops),
                median_hold_s=statistics.median(delays),**result)

if __name__=='__main__':
    print(json.dumps([check(Path(p)) for p in sys.argv[1:]],indent=2))

