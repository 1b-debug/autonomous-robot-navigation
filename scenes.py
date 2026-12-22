"""确定性场景生成。只生成开发任务，留出任务由冻结清单单独载入。"""
import argparse
import json
from pathlib import Path
from xml.etree import ElementTree as ET
from office import box, office, generate

def layout(name):
    if name=='M01':
        return office()
    shell=office()[:9]
    if name=='M02':
        for side in (-1,1):
            # 两扇 1.0 m 门，中心分别在 ±2 m。两侧房间关于走廊对称。
            for i,(x,width) in enumerate([(-3.25,1.5),(0,3),(3.25,1.5)]):
                shell.append(box(f'w_{side}_{i}',x,side*.74,width,.1,2.5,'0.67 0.7 0.74'))
            shell.append(box(f'div_{side}',0,side*1.865,.1,2.15,2.5,'0.61 0.63 0.7'))
            for x in (-3.3,3.3):
                if side==1 and x<0:
                    # 与高柜相交的部分已经由高柜覆盖。仅保留外侧两块，外轮廓不变。
                    shell.append(box('cabinet_1_-3',-3.0525,2.1,.305,.8,.9,'0.49 0.31 0.15'))
                    shell.append(box('cabinet_1_-3_top',-3.3,2.6,.8,.2,.9,'0.49 0.31 0.15'))
                    continue
                shell.append(box(f'cabinet_{side}_{int(x)}',x,side*2.2,.8,1,.9,'0.49 0.31 0.15'))
    elif name=='M03':
        for side in (-1,1):
            for x in (-2,2):
                shell.append(box(f'bench_{side}_{x}',x,side*1.55,1.25,.78,.8,'0.42 0.31 0.2'))
                shell.append(box(f'chair_{side}_{x}',x,side*2.29,.45,.45,.45,'0.1 0.27 0.34'))
    else:
        raise ValueError(name)
    return shell

def pedestrian(world):
    # 行人用具有质量和实体碰撞体的圆柱代理；避障算法不读取代理运动脚本。
    model=ET.SubElement(world,'model',name='walker')
    ET.SubElement(model,'pose').text='0 -1.65 0.86 0 0 0'
    link=ET.SubElement(model,'link',name='torso')
    ET.SubElement(link,'gravity').text='false'
    inertial=ET.SubElement(link,'inertial')
    ET.SubElement(inertial,'mass').text='65'
    inertia=ET.SubElement(inertial,'inertia')
    for name,value in [('ixx','16.5'),('iyy','16.5'),('izz','1.573')]:
        ET.SubElement(inertia,name).text=value
    for kind in ('collision','visual'):
        part=ET.SubElement(link,kind,name=kind)
        cylinder=ET.SubElement(ET.SubElement(part,'geometry'),'cylinder')
        ET.SubElement(cylinder,'radius').text='0.22'
        ET.SubElement(cylinder,'length').text='1.70'
        if kind=='visual':
            mat=ET.SubElement(part,'material')
            ET.SubElement(mat,'diffuse').text='0.8 0.23 0.07 1'
    v=ET.SubElement(model,'plugin',filename='gz-sim-velocity-control-system',name='gz::sim::systems::VelocityControl')
    ET.SubElement(v,'topic').text='/walker/velocity'

def build(name,path,robot=None,contact_test=False):
    boxes=layout(name)
    if contact_test:
        boxes.append(box('test_barrier',-1.9,0,.10,1,.5,'0.9 0.2 0.1'))
    generate(path,boxes)
    tree=ET.parse(path/'world.sdf')
    world=tree.find('world')
    ET.SubElement(world,'plugin',filename='gz-sim-contact-system',name='gz::sim::systems::Contact')
    if name=='M03':
        pedestrian(world)
    if robot:
        model=ET.parse(robot).find('model')
        pose=model.find('pose')
        if pose is None:
            pose=ET.SubElement(model,'pose')
        pose.text='-2.5 0 0.001 0 0 0'
        world.append(model)
    ET.indent(tree)
    tree.write(path/'world.sdf',encoding='utf-8')
    route=[[-2.5,0,0],[2.4,0,0]]
    if name=='M02':
        route=[[-2.5,0,0],[-2,1.8,1.571],[-2,0,-1.571],[2,0,0],[2,-1.7,-1.571]]
    data={'map':name,'split':'development','route_xy_yaw':route,'seed':17,'unit':'m,rad',
          'minimum_door_width_m':1.0 if name=='M02' else None,
          'walker':{'x':0,'start_y':-1.65,'speed_m_s':0.55,'half_cycle_s':6} if name=='M03' else None}
    data['contact_test']=contact_test
    (path/'task.json').write_text(json.dumps(data,indent=2))

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('map',choices=['M01','M02','M03'])
    p.add_argument('out',type=Path)
    p.add_argument('--robot',type=Path)
    p.add_argument('--contact-test',action='store_true')
    args=p.parse_args()
    build(args.map,args.out,args.robot,args.contact_test)
