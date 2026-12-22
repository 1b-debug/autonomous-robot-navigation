"""只读取已结算的正式导航记录，缺失和失败均可追溯。"""
import csv
import hashlib
import json
from pathlib import Path
import statistics
import sys

from audit_gate import audit
from audit_scans import check
from audit_route import evaluate
from audit_timing import profile
from calibrate import calibrate


def sha(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream,'sha256').hexdigest()


def load(path):
    return json.loads(path.read_bytes())


def score(folder,job,key):
    name=job['id']
    p=folder/name
    receipt=folder/(name+'.json')
    info=load(receipt)
    if info['plan']!=key or info['id']!=name or info['files']!={
        f.relative_to(p).as_posix():sha(f) for f in p.rglob('*') if f.is_file()
    }:
        raise ValueError('摘要不符 '+name)
    args=job['args']
    params={k[2:]:args[i+1] for i,k in enumerate(args)
            if k.startswith('--') and k not in ('--recover','--command-loss')}
    if '--command-loss' in args:
        params['command_loss']=True
    params['seed']=int(params['seed'])
    row=dict(id=name,block=name.split('-')[0],**params,receipt=sha(receipt),
             exit=info['returncode'],client=info.get('client_exit'),bytes=info['bytes'],
             elapsed=None if info.get('seconds_lower_bound_only') else info['seconds'],
             success=False,penalty=75.,contact=None,issues={})
    if (p/'task.json').exists():
        task=load(p/'task.json')
        if any(task['map' if k=='scene' else k]!=v for k,v in params.items()) or not task['recovery']:
            raise ValueError('任务参数不符 '+name)
        row.update(route=task['route_xy_yaw'],split=task['split'],walker=task['walker'])
    row['accepted']=(p/'goals.jsonl').exists()
    row['timeout_wall']=any('TimeoutError: 任务超时' in f.read_text(encoding='utf8',errors='replace')
                            for f in [folder/(name+'.log')] if f.exists())
    row['timeout_goal']=False
    if (p/'scans.csv').exists():
        with (p/'scans.csv').open() as f:
            samples=list(csv.DictReader(f))
        row['triggered']=any(float(s['elapsed'])>=0 for s in samples)
    if (p/'nav2.log').exists():
        log=(p/'nav2.log').read_text(encoding='utf8',errors='replace')
        row['global_failures']=log.count('plugin failed to plan')
        row['progress_failures']=log.count('Failed to make progress')
    if (p/'contacts.csv').exists():
        with (p/'contacts.csv').open() as f:
            contacts=list(csv.DictReader(f))
        row.update(contact=bool(contacts),samples=len(contacts),
                   first_contact=contacts[0] if contacts else None)
    for label,fn in [('scan',check),('timing',profile),('gate',audit),('consistency',calibrate)]:
        try:
            row[label]=fn(p)
        except (OSError,ValueError,IndexError,KeyError,ZeroDivisionError,statistics.StatisticsError) as e:
            row['issues'][label]=str(e).replace(str(p),name)
    if 'timing' in row:
        try:
            sensitivity=profile(p,dispatch=True)
            row['dispatch']=dict(duration=sensitivity['sim_s'],rtf=sensitivity['rtf'],
                start_lag_s=sensitivity['start_sim']-row['timing']['start_sim'],
                hz={name:[v['hz_sim'],v['hz_wall']] for name,v in sensitivity['topics'].items()})
        except (OSError,ValueError,IndexError,KeyError) as e:
            row['issues']['dispatch']=str(e)
    if (p/'recovery.json').exists():
        event=load(p/'recovery.json')[0]
        row.update(recovery=event,recovery_s=event['resume']-event['cancelled'] if 'resume' in event else None)
    if 'scan' in row:
        route=row['scan']
    else:
        try:
            route=row['route_audit']=evaluate(p)
        except (OSError,ValueError,IndexError,KeyError):
            return row
    if len(row.get('route',[]))>2:
        goals=route['goals']
        row.pop('penalty')
        row['duration']=sum(g['seconds'] for g in goals)
        row['timeout_goal']=any(g['seconds']>75 for g in goals)
        row['success']=bool(info['returncode']==info.get('client_exit')==0 and
                            route['verified'] and row['contact'] is False and
                            len(goals)==len(row['route'])-1 and all(0<g['seconds']<=75 for g in goals))
    elif len(route['goals'])==1:
        duration=route['goals'][0]['seconds']
        row['timeout_goal']=duration>75
        row['return_state']=json.loads((p/'goals.jsonl').read_text().splitlines()[0])['result']
        row['duration']=duration
        row['success']=bool(info['returncode']==info.get('client_exit')==0 and
                            route['verified'] and 0<duration<=75 and row['contact'] is False)
        if row['success']:
            row['penalty']=duration
    timing=row.get('timing')
    if timing:
        row['realtime']=bool(timing['rtf']>=.9 and all(
            min(timing['topics'][k][field] for field in ('hz_sim','hz_wall'))>=target
            for k,target in [('cmd_vel_nav',10),('drive_cmd',20),('amcl_pose',10)]))
    return row


def collect(folder,partial=False,registered=None):
    key=sha(folder/'plan.json')
    if registered is None:
        registered=(folder/'registered.sha256').read_text().strip()
    if registered!=key:
        raise ValueError('预注册摘要不匹配')
    plan=load(folder/'plan.json')
    if sha(folder/'environment.tsv')!=plan['environment'] or any(
        sha(folder/'source'/f)!=h for f,h in plan['inputs'].items()):
        raise ValueError('冻结输入已变')
    jobs=plan['runs']
    index=load(folder/'index.json')
    if len(index)>len(jobs) or (not partial and len(jobs)!=len(index)):
        raise ValueError('批次未完成或重复')
    rows=[]
    for entry,job in zip(index,jobs):
        receipt=load(folder/(job['id']+'.json'))
        if entry!={k:v for k,v in receipt.items() if k!='files'}:
            raise ValueError('索引与收据不符')
        rows.append(score(folder,job,key))
    return dict(commit=plan['commit'],plan=key,expected=len(jobs),records=rows)


if __name__=='__main__':
    print(json.dumps(collect(Path(sys.argv[1]),'--partial' in sys.argv),indent=2,allow_nan=False))
