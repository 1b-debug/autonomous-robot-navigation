"""离线核查文档相对链接和发行附件，网络引用另行检查。"""
from pathlib import Path
from urllib.parse import unquote,urlsplit
import hashlib
import re

def check(root):
    total=0
    for md in root.rglob('*.md'):
        if any(p.startswith('.') for p in md.relative_to(root).parts):
            continue
        text=md.read_text(encoding='utf8')
        for href in re.findall(r'\]\(([^\s)]+)\)',text):
            url=urlsplit(href)
            if url.scheme in ('https','http') or href.startswith('#'):
                continue
            path=(md.parent/unquote(url.path)).resolve()
            if not path.is_relative_to(root) or not path.exists():
                raise ValueError((md.name,href))
            total+=1
    print('已核对相对链接',total)
    log=(root/'CHANGELOG.md').read_text(encoding='utf8')
    files=re.findall(r'\]\(([^)]+)\) \| `([0-9a-f]{64})`',log)
    if len(files)!=len(set(p for p,h in files)) or len(files)<2:
        raise ValueError('附件清单为空或重复')
    for p,digest in files:
        if hashlib.sha256((root/p).read_bytes()).hexdigest()!=digest:
            raise ValueError(p)
    print('已核对附件',len(files))

if __name__=='__main__':
    check(Path(__file__).resolve().parent)
