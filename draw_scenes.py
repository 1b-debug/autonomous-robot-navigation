"""按场景生成器绘制同尺度任务示意图，路线只表示目标次序。"""
from pathlib import Path
from scenes import layout

def render():
    parts=['''<svg xmlns="http://www.w3.org/2000/svg" width="1200" height="468" viewBox="0 0 1200 468" role="img" aria-label="同尺度室内场景。办公室直行、对称走廊穿门和移动障碍交叉通道。">
<defs><pattern id="floor" patternUnits="userSpaceOnUse" width="44" height="44"><path d="M0 44V0H44" fill="none" stroke="#dce5e7" stroke-width="1.5"/></pattern></defs>
<rect width="1200" height="468" rx="18" fill="#f7f9f8"/>
<g font-family="Microsoft YaHei, Noto Sans CJK SC, sans-serif" fill="#152d39">''']
    route=[ [(-2.5,0),(2.4,0)], [(-2.5,0),(-2,0),(-2,1.65)], [(-2.5,0),(2.7,.35)] ]
    for i,title in enumerate(['办公室','对称走廊','交叉通道']):
        x=208+i*392
        name=f'M0{i+1}'
        parts.append(f'<g transform="translate({x} 218)"><text x="-176" y="-165" fill="#15675f" font-size="21" font-weight="bold">{name}</text><text x="-101" y="-165" font-size="23" font-weight="bold">{title}</text>')
        parts.append('<rect x="-176" y="-132" width="352" height="264" fill="url(#floor)"/>')
        for j,b in enumerate(layout(name)):
            if b['z']>1.6:
                continue
            color='#294757' if j<8 or b['name'].startswith(('w_','div_')) else '#7896a4'
            parts.append(f'<rect x="{(b["x"]-b["w"]/2)*44:.2f}" y="{(-b["y"]-b["d"]/2)*44:.2f}" width="{b["w"]*44:.2f}" height="{b["d"]*44:.2f}" rx="1" fill="{color}"/>')
        if i==2:
            parts.append('<path d="M0 -72.6V72.6" stroke="#bd501d" stroke-width="3" stroke-dasharray="6 5"/><circle cy="72.6" r="9.68" fill="#bd501d"/>')
        points=' '.join(f'{px*44:.2f},{-py*44:.2f}' for px,py in route[i])
        end=route[i][-1]
        parts.append(f'<polyline points="{points}" fill="none" stroke="#067463" stroke-width="3" stroke-dasharray="8 4"/><circle cx="-110" r="11.44" fill="#138573" stroke="#fff" stroke-width="2"/><circle cx="{44*end[0]}" cy="{-44*end[1]}" r="8" stroke="#067463" stroke-width="3" fill="white"/>')
        desc=['起点与目标相距 4.9 米','门宽 1 米，走廊宽 1.38 米','移动障碍沿橙色虚线往返'][i]
        parts.append(f'<text x="-176" y="172" font-size="18">{desc}</text></g>')
    parts.append('''<path d="M32 428H120M32 423V433M120 423V433" stroke="#294757" stroke-width="3"/><text x="136" y="435" font-size="17">2 米</text>
<circle cx="328" cy="428" r="8" fill="#138573"/><text x="350" y="435" font-size="17">起点</text><circle cx="475" cy="428" r="7" fill="white" stroke="#067463" stroke-width="3"/><text x="498" y="435" font-size="17">目标</text>
<text x="1160" y="435" text-anchor="end" font-size="17" fill="#476170">同尺度俯视图　·　虚线示意任务方向，实际轨迹见回放</text>
</g></svg>''')
    return '\n'.join(parts)+'\n'

if __name__=='__main__':
    Path(__file__).with_name('docs').joinpath('scenes.svg').write_bytes(render().encode())
