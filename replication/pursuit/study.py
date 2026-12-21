"""M02 走廊闭环。纯标准库，真值只在评测中使用。"""
import csv
import hashlib
import json
import math
import platform
import random
import statistics
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from scenes import layout
from rover.build import RADIUS, TRACK

PATH = [(-3.3, 0.), (-2.7, 0.), (-2., .32), (-.9, -.32), (.25, .32),
        (1.3, -.32), (2.15, .32), (2.8, 0.), (3.3, 0.)]
WALLS = [(b['x'], b['y'], b['w']/2, b['d']/2) for b in layout('M02') if b['z'] <= .09]
DT = .05
METHODS = ('PP', 'APP', 'RPP')
SEEDS = [101, 103, 107, 109, 113]
DISK = .26
HEADER = 's x y yaw ox oy oyaw v w left right carrot curvature distance error stop'.split()


def gap(x, y):
    return min(math.hypot(max(0., abs(x-a)-w), max(0., abs(y-b)-d))
               for a,b,w,d in WALLS)


def motion(state, left, right, dt=DT):
    x,y,a = state
    v = RADIUS*(right+left)/2
    w = RADIUS*(right-left)/TRACK
    half = w*dt/2
    ds = v*dt*(math.sin(half)/half if half else 1.)
    return x+ds*math.cos(a+half), y+ds*math.sin(a+half), a+2*half


def closest(x,y):
    options = []
    for i, ((a,b),(c,d)) in enumerate(zip(PATH, PATH[1:])):
        u,v = c-a,d-b
        t = min(1., max(0., ((x-a)*u+(y-b)*v)/(u*u+v*v)))
        options.append((math.hypot(x-a-t*u,y-b-t*v),i,t))
    return min(options)


def target(x,y,r):
    _,i,t = closest(x,y)
    for j in range(i,len(PATH)-1):
        a,b = PATH[j]
        c,d = PATH[j+1]
        u,v = c-a,d-b
        k = (a-x)*u+(b-y)*v
        n = u*u+v*v
        disc = k*k-n*((a-x)**2+(b-y)**2-r*r)
        if disc >= 0:
            s = (math.sqrt(disc)-k)/n
            if (t if i==j else 0.) <= s <= 1.:
                return a+s*u,b+s*v
    return PATH[-1]


def command(method, odom, speed):
    x,y,a = odom
    look = 1.2 if method=='PP' else min(1.2,max(.25,abs(speed)))
    cx,cy = target(x,y,look)
    u,v = cx-x,cy-y
    k = 2*(v*math.cos(a)-u*math.sin(a))/max(1e-9,u*u+v*v)
    requested = .8
    if method=='RPP':
        requested = max(.25,.8*min(1.,1/max(1.,.9*abs(k)),gap(x,y)/.6))
    # 共用末端制动包络与加速限制，紧急停车优先。
    goal = math.dist((x,y),PATH[-1])
    requested = min(requested, math.sqrt(.4*max(0.,goal-.03)))
    v = min(speed+.2*DT,max(speed-.2*DT,requested))
    w = min(3.2,max(-3.2,v*k))
    if goal <= .05:
        v = 0.
        w = min(.8,max(-.8,-3*a)) if abs(a)>.03 else 0.
    left,right = (v-w*TRACK/2)/RADIUS,(v+w*TRACK/2)/RADIUS
    for i in range(1,21):
        if v*i*DT>look:
            break
        if gap(*motion(odom,left,right,i*DT)[:2])<=DISK:
            return 0.,0.,0.,0.,look,k,1
    return v,w,left,right,look,k,0


def simulate(method,seed):
    rng = random.Random(seed)
    actual = (*PATH[0],0.)
    odom = (actual[0],rng.uniform(-.01,.01),rng.uniform(-.003,.003))
    rows = []
    v = 0.
    still = 0
    outcome = 'timeout'
    for i in range(600):
        v,w,l,r,look,k,stop = command(method,odom,v)
        # 轮速积分和独立世界系积分，保留初始化误差。
        odom = motion(odom,l,r)
        actual = motion(actual,l,r)
        x,y,a = actual
        dist = gap(x,y)
        rows.append(((i+1)*DT,*actual,*odom,v,w,l,r,look,k,dist,closest(x,y)[0],stop))
        still = still+1 if v==w==0 else 0
        if dist <= DISK:
            outcome = 'contact'
            break
        if still>=10 and math.dist(PATH[-1],(x,y))<=.10 and abs(a)<=.10:
            outcome = 'success'
            break
    return rows,outcome


def metrics(rows,outcome):
    def vals(key):
        return [row[HEADER.index(key)] for row in rows]
    return dict(outcome=outcome,seconds=len(rows)*DT,penalty=len(rows)*DT if outcome=='success' else 30.,
                length_m=sum(vals('v'))*DT,mean_m_s=statistics.mean(vals('v')),
                obstacle_m=statistics.mean(vals('distance')),clearance_m=min(vals('distance'))-DISK,
                mean_error_m=statistics.mean(vals('error')),stop_steps=sum(vals('stop')))


def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def protocol():
    files = [Path(__file__).resolve(), ROOT/'scenes.py',ROOT/'office.py',ROOT/'rover/build.py']
    return dict(version={p.relative_to(ROOT).as_posix():sha(p) for p in files},
        python=platform.python_version(),system=platform.system(),methods=METHODS,seeds=SEEDS,
        map='M02 原走廊，原几何，不加障碍',route=PATH,wheel_m=RADIUS,track_m=TRACK,
        hypothesis='RPP 比 APP 和 PP 更贴近参考折线，承受有限时间代价。',
        primary='五组各自无接触限时通过率与三法共同成功组的平均路径距离，按种子配对。全部有效启动均计入。',
        target='通过率不下降，RPP 对两个基线分别平均改善至少 0.01 m，配对平均耗时增加不超过 20%。无共同成功时不判改善。',
        secondary='全部试次报时间、超时惩罚、路程、速度、平均中心距、最小净空、停车保护次数、采样接触。单路线五次仅描述。',
        input='每种子 uniform 初始里程计偏置，横向 ±0.01 m、航向 ±0.003 rad。20 Hz，0.8 m/s、0.2 m/s²，3.2 rad/s。无重规划。',
        limits='30 仿真秒，目标位置/航向 0.10 m / 0.10 rad 内静止 0.50 s。采样中心距≤0.26 m 算接触。单次墙钟 3 秒，整组 45 秒，20 MiB，单线程，重试 0 次。超预算或异常保留现场并停止。')


def canonical(obj):
    return json.dumps(obj,ensure_ascii=False,indent=2,allow_nan=False)+'\n'


def main(mode,folder):
    folder.mkdir(parents=True,exist_ok=True)
    plan = folder/'plan.json'
    spec = canonical(protocol())
    if mode=='plan':
        with plan.open('x',encoding='utf8',newline='') as f:
            f.write(spec)
        print(sha(plan))
        return
    if mode=='formal':
        if plan.read_text(encoding='utf8')!=spec or sha(plan)!=sys.argv[3]:
            raise ValueError('方案或版本变动')
        seeds=SEEDS
    elif mode=='pilot':
        seeds=[7,11]
    else:
        raise ValueError(mode)
    out=folder/mode
    out.mkdir()
    begin=time.monotonic()
    results=[]
    for seed in seeds:
        for method in METHODS:
            started=time.monotonic()
            run=f'{seed}-{method}'
            file=out/(run+'.csv')
            rows,outcome=simulate(method,seed)
            with file.open('x',newline='') as f:
                writer=csv.writer(f)
                writer.writerow(HEADER)
                writer.writerows(rows)
            result=dict(run=run,seed=seed,method=method,sha256=sha(file),wall_s=time.monotonic()-started,
                        **metrics(rows,outcome))
            print(run,outcome,round(result['mean_error_m'],5),result['seconds'],flush=True)
            results.append(result)
            tmp=out/'results.tmp'
            tmp.write_text(canonical(results),encoding='utf8')
            tmp.replace(out/'results.json')
            if result['wall_s']>3 or time.monotonic()-begin>45 or sum(p.stat().st_size for p in out.iterdir())>20*2**20:
                raise RuntimeError('超预算')


if __name__=='__main__':
    main(sys.argv[1],Path(sys.argv[2]))
