"""按任务核验 AMCL 平面协方差。统计只在独立的离线进程内使用位置真值。"""
import csv
import json
import sys
from pathlib import Path
import numpy as np

def calibrate(root):
    def rows(name):
        with (root/name).open() as f:
            return list(csv.DictReader(f))
    truth=np.array([[float(r[k]) for k in ('t','x','y')] for r in rows('truth.csv') if r['name']=='rover01'])
    start=json.loads((root/'goals.jsonl').read_text().splitlines()[0])['start']
    t,x,y,xx,yy,xy=np.array([[float(r[k]) for k in ('t','x','y','xx','yy','xy')]
        for r in rows('amcl.csv') if start<=float(r['t'])<=truth[-1,0]]).T
    delta=np.array([x-np.interp(t,truth[:,0],truth[:,1]),y-np.interp(t,truth[:,0],truth[:,2])]).T
    cov=np.stack([xx,xy,xy,yy],axis=1).reshape(-1,2,2)
    good=np.linalg.eigvalsh(cov)[:,0]>1e-9
    err=np.linalg.norm(delta[good],axis=1)
    sigma=np.sqrt(xx[good]+yy[good])
    nees=np.einsum('ij,ijk,ik->i',delta[good],np.linalg.inv(cov[good]),delta[good])
    if len(err)<2:
        raise ValueError('有效定位不足')
    return dict(run=root.name,n=len(err),invalid=int(sum(~good)),
        trace_root_quantiles_m=np.percentile(sigma,[10,50,90]).tolist(),
        rmse=float(np.sqrt(np.mean(err**2))),ellipse95=float(np.mean(nees<=5.99146)),
        mean_nees=float(nees.mean()),correlation=float(np.corrcoef(err,sigma)[0,1])
        if sigma.std()>0 and err.std()>0 else None)

if __name__=='__main__':
    print(json.dumps([calibrate(Path(f)) for f in sys.argv[1:]],indent=2,allow_nan=False))
