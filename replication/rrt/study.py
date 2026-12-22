"""二维 M02 固定采样预算替代试验。只使用 Python 标准库。"""
import argparse
import ctypes
import hashlib
import json
import math
import os
from pathlib import Path
import platform
import random
import sys
import time

HERE = Path(__file__).resolve().parent
STEP = .45
RADIUS = .26
N = 700
LIMIT = 3
GAMMA = 10


def boxes(rows):
    for b in rows:
        if b['z'] <= .18 <= b['z'] + b['h']:
            x, y = b['x'], b['y']
            u, v = b['w']/2 + RADIUS, b['d']/2 + RADIUS
            yield x-u, x+u, y-v, y+v


def clear(a, b, obstacles):
    x, y = a
    u, v = b
    dx, dy = u-x, v-y
    for l, r, bottom, top in obstacles:
        if (x < l and u < l or x > r and u > r or
                y < bottom and v < bottom or y > top and v > top):
            continue
        # 每一维投影与盒子相交的参数区间求交，接触边界也视为碰撞
        low, high = 0., 1.
        if dx:
            s, t = (l-x)/dx, (r-x)/dx
            low, high = max(low, min(s,t)), min(high, max(s,t))
        if dy:
            s, t = (bottom-y)/dy, (top-y)/dy
            low, high = max(low, min(s,t)), min(high, max(s,t))
        if low <= high:
            return False
    return True


def draws(seed, obstacles):
    rng = random.Random(seed)
    for _ in range(N):
        for _ in range(10000):
            p = rng.uniform(-4,4), rng.uniform(-3,3)
            if clear(p,p,obstacles):
                yield p
                break
        else:
            raise RuntimeError('自由空间采样失败')


def search(a, b, obstacles, samples, star):
    start = time.perf_counter_ns()
    points, costs, parents, children = [a], [0.], [-1], [set()]
    goals, history, times = [], [], []
    best = math.inf
    rewires = 0
    for k, target in enumerate(samples, 1):
        d = [math.dist(p,target) for p in points]
        i = d.index(min(d))
        x,y = points[i]
        q = target if d[i] <= STEP else (x+(target[0]-x)*STEP/d[i],y+(target[1]-y)*STEP/d[i])
        if d[i] and clear(points[i], q, obstacles):
            j = len(points)
            parent, cost = i, costs[i]+math.dist(points[i], q)
            near = []
            if star:
                rad = min(STEP, GAMMA*math.sqrt(math.log(j+1)/(j+1)))
                for h,p in enumerate(points):
                    dist = math.dist(p,q)
                    if dist <= rad:
                        near.append((h,dist))
                        if costs[h]+dist < cost and clear(p,q,obstacles):
                            parent, cost = h, costs[h]+dist
            points.append(q)
            parents.append(parent)
            children[parent].add(j)
            children.append(set())
            costs.append(cost)
            for h,dist in near:
                diff = cost+dist-costs[h]
                if diff < -1e-12 and clear(points[h], q, obstacles):
                    children[parents[h]].remove(h)
                    children[j].add(h)
                    parents[h] = j
                    rewires += 1
                    stack = [h]
                    while stack:
                        node = stack.pop()
                        costs[node] += diff
                        stack.extend(children[node])
            end = math.dist(q,b)
            if end <= STEP and clear(q,b,obstacles):
                goals.append((j,end))
            if goals:
                c, h = min((costs[t]+s,t) for t,s in goals)
                if c < best-1e-12:
                    best = c
                    path = [b]
                    while h >= 0:
                        path.append(points[h])
                        h = parents[h]
                    history.append([k,c,path[::-1]])
        times.append(time.perf_counter_ns()-start)
        if times[-1] > LIMIT*1e9:
            break
    return dict(elapsed_ns=times, nodes=len(points), rewires=rewires, improvements=history,
                timeout=times[-1] > LIMIT*1e9)


def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def peak():
    if os.name == 'nt':
        class Counters(ctypes.Structure):
            _fields_ = [('size', ctypes.c_uint32), ('faults', ctypes.c_uint32),
                        ('peak', ctypes.c_size_t), ('other', ctypes.c_size_t*7)]
        buf = Counters()
        buf.size = ctypes.sizeof(buf)
        if not ctypes.windll.psapi.GetProcessMemoryInfo(ctypes.c_void_p(-1), ctypes.byref(buf), buf.size):
            raise OSError('内存测量失败')
        return buf.peak
    import resource
    return resource.getrusage(resource.RUSAGE_SELF).ru_maxrss*(1 if sys.platform=='darwin' else 1024)


def execute(out, phase):
    obs = list(boxes(json.loads((HERE/'geometry.json').read_text())))
    route = [p[:2] for p in json.loads((HERE/'task.json').read_text())['route_xy_yaw']]
    inputs = {name:digest(HERE/name) for name in ['study.py','geometry.json','task.json','summary.py']}
    seeds = [7,9]
    if phase == 'formal':
        plan = json.loads((out/'plan.json').read_text(encoding='utf8'))
        if inputs != plan['inputs'] or platform.python_version() != plan['python']:
            raise ValueError('版本或输入不匹配')
        seeds = plan['seeds']
    directory = out/phase
    directory.mkdir(parents=True,exist_ok=False)
    start = time.monotonic()
    for seed in seeds:
        for leg,(a,b) in enumerate(zip(route,route[1:])):
            assert clear(a,a,obs) and clear(b,b,obs)
            samples = list(draws(seed*100+leg,obs))
            for star in ([True,False] if (seed+leg)%2 else [False,True]):
                if time.monotonic()-start > 180:
                    raise TimeoutError('阶段算时已耗尽')
                data = search(a,b,obs,samples,star)
                record = dict(seed=seed, leg=leg, star=star, utc=time.time(), peak_bytes=peak(),
                              inputs=inputs, python=platform.python_version(), **data)
                name = directory/f'{seed}-{leg}-{int(star)}.json'
                tmp = name.with_suffix('.tmp')
                tmp.write_text(json.dumps(record,allow_nan=False))
                tmp.replace(name)
        print(seed, round(time.monotonic()-start,3),peak(),flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('out',type=Path)
    parser.add_argument('phase',choices=['pilot','formal'])
    args = parser.parse_args()
    execute(args.out,args.phase)
