"""在本地复测原版，不改变归档的原始计划或运行目录。"""
import argparse
import datetime
import hashlib
import json
from pathlib import Path
import shutil
import subprocess

ROOT=Path(__file__).resolve().parent
FILES={'maps':'maps/map-v1.json','navigation':'navigation/plan.json','startup':'startup/plan.json',
       'turn':'turn/plan.json','stride':'stride/plan.json'}

def digest(data):
    return hashlib.sha256(data).hexdigest()

def prepare(kind,src,out,reserve):
    raw=(ROOT/'results'/FILES[kind]).read_bytes()
    spec=json.loads(raw)
    head=subprocess.check_output(['git','-C',str(src),'rev-parse','HEAD'],text=True).strip()
    if head!=spec['commit']:
        raise ValueError('源提交不符，应使用 '+spec['commit'])
    for path,expected in spec['inputs'].items():
        if digest((src/path).read_bytes())!=expected:
            raise ValueError('源码摘要不符 '+path)
    if reserve<1 or shutil.disk_usage(out.parent).free<(reserve*1024+500*len(spec['runs']))*2**20:
        raise ValueError('请检查磁盘余量及批次预算')
    packages=subprocess.check_output(['dpkg-query','-W','-f=${Package}\\t${Version}\\n'])
    spec.update(original_plan=digest(raw),original_environment=spec['environment'],
                environment=digest(packages),id=out.name,min_free={str(out.parent):reserve},
                utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),local_replication=True)
    out.mkdir()
    for path,expected in spec['inputs'].items():
        target=out/'source'/path
        target.parent.mkdir(parents=True,exist_ok=True)
        shutil.copy2(src/path,target)
        if digest(target.read_bytes())!=expected:
            raise ValueError('复制后摘要不符 '+path)
    (out/'environment.tsv').write_bytes(packages)
    data=(json.dumps(spec,indent=2,ensure_ascii=False)+'\n').encode()
    (out/'plan.json').write_bytes(data)
    (out/'registered.sha256').write_text(digest(data)+'\n')
    print('本地复测计划',digest(data),'依赖完全一致',spec['original_environment']==spec['environment'])

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('kind',choices=FILES)
    p.add_argument('source',type=Path,help='与计划提交一致的工作树')
    p.add_argument('target',type=Path,help='尚不存在的输出目录')
    p.add_argument('--reserve',type=int,default=10,help='运行盘最低可用 GiB')
    args=p.parse_args()
    prepare(args.kind,args.source.resolve(),args.target.resolve(),args.reserve)
