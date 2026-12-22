"""离线回读。坐标只按已知初始位姿平移，禁止真值参与控制及地图优化。"""
from pathlib import Path
import json, csv, sys
import numpy as np

def evaluate(root,render=True):
    def rows(file):
        with (root/file).open() as stream:
            return list(csv.DictReader(stream))
    grid=json.loads((root/'grid.json').read_text())
    raw=np.fromfile(root/'grid.bin',dtype=np.int8).reshape(grid['height'],grid['width'])
    truth=np.array([[float(r[k]) for k in ['t','x','y']] for r in rows('truth.csv') if r['name']=='rover01'])
    est=np.array([[float(r[k]) for k in ['t','x','y']] for r in rows('mapped.csv')])
    start,end=grid['drive_start'],grid['drive_end']
    t=np.arange(start,end,.1)
    def sample(data,t):
        return np.stack([np.interp(t,data[:,0],data[:,j]) for j in (1,2)],axis=1)
    def valid(data):
        i=np.searchsorted(data[:,0],t)
        return (i>0)&(i<len(data))&(data[np.minimum(i,len(data)-1),0]-data[i-1,0]<.25)
    ok=valid(est)&valid(truth)
    shift=np.array(json.loads((root/'task.json').read_text())['route_xy_yaw'][0][:2])
    error=sample(est,t)+shift-sample(truth,t)
    def rms(d):
        if len(d)==0:
            raise ValueError('有效样本不足')
        return float(np.mean((d**2).sum(axis=1))**.5)
    origin=grid['origin']
    if abs(origin[2])>1e-6:
        raise ValueError('未支持旋转地图')
    y,x=np.indices(raw.shape)
    x=(x+.5)*grid['resolution']+origin[0]+shift[0]
    y=(y+.5)*grid['resolution']+origin[1]+shift[1]
    occupied=raw>=50
    dist=np.full(raw.shape,np.inf)
    for b in json.loads((root/'geometry.json').read_text()):
        if b['z']<=.18<=b['z']+b['h']:
            dx=np.abs(x-b['x'])-b['w']/2
            dy=np.abs(y-b['y'])-b['d']/2
            dist=np.minimum(dist,np.abs(np.hypot(dx.clip(min=0),dy.clip(min=0))+np.maximum(dx,dy).clip(max=0)))
    img=np.where(raw<0,205,np.where(occupied,0,254)).astype('uint8')[::-1]
    if render:
        (root/'mapped.pgm').write_bytes(('P5\n%d %d\n255\n'%(grid['width'],grid['height'])).encode()+img.tobytes())
    gap=float(np.diff(truth[:,0]).max())
    clear=np.full(len(truth),np.inf)
    for b in json.loads((root/'geometry.json').read_text()):
        if b['z']>.32 or b['z']+b['h']<=0:
            continue
        dx=np.abs(truth[:,1]-b['x'])-b['w']/2
        dy=np.abs(truth[:,2]-b['y'])-b['d']/2
        clear=np.minimum(clear,np.hypot(dx.clip(min=0),dy.clip(min=0))-.26)
    return dict(ate_xy_rmse_m=rms(error[ok]),relative_displacement_rmse_1s_m=rms((error[10:]-error[:-10])[ok[10:]&ok[:-10]]),
                coverage=float(ok.mean()),samples=int(ok.sum()),cells=int(occupied.sum()),
                known_area_m2=float((raw>=0).sum()*grid['resolution']**2),
                unknown_area_m2=float((raw<0).sum()*grid['resolution']**2),
                clearance_m=float(clear.min()),max_truth_gap_s=gap,
                swept_clearance_bound_m=float(clear.min()-.46*gap/2),
                occupied_to_surface_median_m=float(np.median(dist[occupied])),
                occupied_to_surface_p95_m=float(np.percentile(dist[occupied],95)),
                deck_contact_samples=len(rows('contacts.csv')))
if __name__=='__main__':
    print(json.dumps(evaluate(Path(sys.argv[1])),indent=2,allow_nan=False))
