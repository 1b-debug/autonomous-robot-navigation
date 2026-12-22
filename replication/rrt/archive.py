"""按种子与路段压缩逐次计时和轨迹，避免文件名和本机信息入库。"""
from pathlib import Path
import argparse
import gzip
import json
from study import HERE, digest


def archive(directory, target):
    if digest(directory/'plan.json')!=digest(HERE/'plan.json'):
        raise ValueError('计划不匹配')
    files=sorted((directory/'formal').glob('*.json'))
    if len(files)!=160:
        raise ValueError('试次数不符')
    with target.open('xb') as raw:
        with gzip.GzipFile(filename='',fileobj=raw,mode='wb',mtime=0) as z:
            for f in files:
                z.write(f.read_bytes()+b'\n')


def extract(target, directory):
    directory.mkdir(parents=True,exist_ok=False)
    (directory/'plan.json').write_bytes((HERE/'plan.json').read_bytes())
    (directory/'formal').mkdir()
    with gzip.open(target,'rt',encoding='utf8') as stream:
        for line in stream:
            item=json.loads(line)
            key='-'.join(str(int(item[k])) for k in ['seed','leg','star'])
            with (directory/'formal'/(key+'.json')).open('xb') as f:
                f.write(line.rstrip('\n').encode())


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('directory',type=Path)
    parser.add_argument('--pack',action='store_true')
    args=parser.parse_args()
    target=HERE/'records.jsonl.gz'
    if args.pack:
        archive(args.directory,target)
    else:
        extract(target,args.directory)
