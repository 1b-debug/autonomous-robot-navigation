"""按冻结清单串行执行，受控中断后回读校验。只在 Linux 仿真环境使用。"""
import argparse
import datetime
import fcntl
import hashlib
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time

HERE=Path(__file__).resolve().parent

def sha(f):
    with f.open('rb') as stream:
        return hashlib.file_digest(stream,'sha256').hexdigest()

def utc():
    return datetime.datetime.now(datetime.timezone.utc).isoformat()

def save(p,data):
    tmp=p.with_suffix('.tmp')
    with tmp.open('w') as stream:
        json.dump(data,stream,ensure_ascii=False,indent=2,allow_nan=False)
        stream.flush()
        os.fsync(stream.fileno())
    if json.loads(tmp.read_text())!=data:
        raise IOError(str(tmp))
    tmp.replace(p)

def manifest(folder):
    return {str(f.relative_to(folder)):sha(f) for f in sorted(folder.rglob('*')) if f.is_file()}

def monitor(p):
    status=Path('/proc/meminfo').read_text().splitlines()
    return dict(pid=p.pid,utc=utc(),**{s.split(':')[0]:int(s.split()[1]) for s in status
                if s.startswith(('MemAvailable:','SwapFree:'))})

def run(root,plan,interrupt):
    if interrupt and plan['phase']!='development':
        raise ValueError('中断演练限开发任务')
    if len(set(j['id'] for j in plan['runs']))!=len(plan['runs']):
        raise ValueError('编号重复')
    key=sha(root/'plan.json')
    rows=[]
    for job in plan['runs']:
        name=job['id']
        if not name.isascii() or not name.replace('-','').isalnum():
            raise ValueError(name)
        out=root/name
        receipt=root/(name+'.json')
        if receipt.exists():
            record=json.loads(receipt.read_text())
            if record['plan']!=key or record['files']!=manifest(out):
                raise ValueError('摘要不符，保留现场 '+name)
            print('核对后跳过',name,flush=True)
        else:
            if out.exists() or (root/(name+'.start')).exists():
                raise RuntimeError('存在未结算尝试，核对进程并另行登记 '+name)
            for file,h in plan['inputs'].items():
                if sha(HERE/file)!=h:
                    raise ValueError('输入已变 '+file)
            for disk,min_gib in plan.get('min_free',{}).items():
                if shutil.disk_usage(disk).free<min_gib*2**30:
                    raise RuntimeError('磁盘空间不足 '+disk)
            cmd=[sys.executable,'-B',str(HERE/'run_rover.py'),str(out),*job['args']]
            begin=utc()
            start=time.monotonic()
            save(root/(name+'.start'),dict(cmd=cmd,utc=begin,plan=key))
            print('启动',name,begin,flush=True)
            with (root/(name+'.log')).open('x') as log,(root/(name+'.heartbeat')).open('x') as beats:
                p=subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT)
                try:
                    while p.poll() is None:
                        beat=monitor(p)
                        beat['elapsed_s']=time.monotonic()-start
                        print(json.dumps(beat),file=beats,flush=True)
                        if beat['elapsed_s']>plan['timeout_s']:
                            p.terminate()
                            p.wait(timeout=20)
                            break
                        try:
                            p.wait(timeout=2)
                        except subprocess.TimeoutExpired:
                            pass
                finally:
                    if p.poll() is None:
                        p.terminate()
                        p.wait(timeout=20)
            if not (out/'exit').exists():
                raise RuntimeError('缺少退出证据 '+name)
            record=dict(id=name,plan=key,utc=begin,end=utc(),seconds=time.monotonic()-start,
                        returncode=p.returncode,files=manifest(out))
            save(receipt,record)
            if interrupt:
                print('受控中断，已落盘，索引未刷新',name,flush=True)
                return 75
        rows.append({k:v for k,v in record.items() if k!='files'})
        save(root/'index.json',rows)
    return int(any(r['returncode'] for r in rows))

if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('root',type=Path)
    ap.add_argument('--exercise',action='store_true')
    args=ap.parse_args()
    root=args.root.resolve()
    signal.signal(signal.SIGTERM,lambda *_:sys.exit(143))
    with (root/'batch.lock').open('a') as f:
        fcntl.flock(f,fcntl.LOCK_EX|fcntl.LOCK_NB)
        raise SystemExit(run(root,json.loads((root/'plan.json').read_text()),args.exercise))
