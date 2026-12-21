"""室内任务定义。仅在正式冻结且摘要一致时加载留出路线。"""
from pathlib import Path
from xml.etree import ElementTree as ET
import json
import hashlib
from scenes import pedestrian

MODES=('standard','door','closure','hold-a','hold-b','relocalize','corridor')

def mission(root,task,kind):
    task['mission']=kind
    scene=task['map']
    if kind=='standard':
        return
    if kind in ('closure','door','corridor'):
        if scene!='M02':
            raise ValueError('仅限走廊')
        task['route_xy_yaw']=[[-2.5,0,0],[2.7,0,0]]
        if kind=='door':
            task['route_xy_yaw']=[[-2.5,0,0],[-2.,1.65,1.5708]]
        if kind=='closure':
            file=root/'world.sdf'
            tree=ET.parse(file)
            world=tree.find('world')
            pedestrian(world)
            walker=world.find("model[@name='walker']")
            walker.find('pose').text='2 -1.65 0.86 0 0 0'
            for cyl in walker.findall('.//cylinder/radius'):
                cyl.text='.32'
            tree.write(file,encoding='utf-8')
            task['walker']=dict(x=2.,start_y=-1.65,speed_m_s=.33,radius=.32,
                                delay_s=1.,cross_s=5.,wait_s=10.)
    elif kind.startswith('hold-'):
        if scene!='M03':
            raise ValueError('仅限交叉通道')
        plan=root.parent/'plan.json'
        digest=hashlib.sha256(plan.read_bytes()).hexdigest()
        spec=json.loads(plan.read_text())
        if spec['phase']!='formal' or spec['holdout'].get(root.name)!=kind or (
                root.parent/'registered.sha256').read_text().strip()!=digest:
            raise ValueError('留出未登记')
        route=spec['routes'][kind]
        task.update(split='holdout',route_xy_yaw=route['points'])
        task['walker'].update(delay_s=route['delay_s'])
    elif kind=='relocalize' and scene!='M01':
        raise ValueError('定位专项限办公室')

def velocity(mover,dt):
    if dt<0:
        return 0.
    if 'cross_s' in mover:
        cross=mover['cross_s']
        back=cross+mover['wait_s']
        if dt<cross:
            return mover['speed_m_s']
        if back<=dt<back+cross:
            return -mover['speed_m_s']
        return 0.
    return mover['speed_m_s']*(-1 if int(dt/mover['half_cycle_s'])%2 else 1)
