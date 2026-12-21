"""生成 M01 标准办公室，尺寸为米，地面中心为原点。"""
from pathlib import Path
from xml.etree import ElementTree as E
import json
import sys

def box(name, x, y, w, d, h, color, z=0):
    return dict(name=name, x=x, y=y, w=w, d=d, h=h, z=z, color=color)

def office():
    wall = '0.76 0.82 0.85'
    wood = '0.54 0.34 0.18'
    boxes = [
        box('west', -4,0,.12,6,2.6,wall), box('east',4,0,.12,6,2.6,wall),
        box('north',0,3,8,.12,2.6,wall),
        box('front_left',-2.25,-3,3.5,.12,2.6,wall),
        box('front_right',2.25,-3,3.5,.12,2.6,wall),
        box('door',0,-3,1,.08,2.1,wood),box('lintel',0,-3,1,.12,.5,wall,2.1),
        box('window',1.5,2.93,2.2,.02,1,'0.38 0.65 0.85',1),
        box('closet',-3.53,1.8,.65,1.4,1.9,wood),
        box('files',3.56,-1.4,.6,2,1.25,wood)]
    for i,(x,y) in enumerate([(-1.65,1.85),(1.35,1.95),(-.2,-1.7)]):
        boxes.append(box(f'desk{i}',x,y,1.5,.72,.76,wood))
        sign = 1 if y<0 else -1
        boxes.append(box(f'seat{i}',x,y+sign*.75,.45,.45,.47,'0.1 0.27 0.34'))
        boxes.append(box(f'back{i}',x,y+sign*.96,.45,.05,.43,'0.1 0.27 0.34',.47))
    return boxes

def generate(folder, boxes):
    folder.mkdir(exist_ok=True, parents=True)
    (folder/'geometry.json').write_text(json.dumps(boxes,indent=2))
    sdf=E.Element('sdf',version='1.9')
    world=E.SubElement(sdf,'world',name='default')
    for lib,cls in [('physics','Physics'),('user-commands','UserCommands'),('scene-broadcaster','SceneBroadcaster'),('sensors','Sensors'),('imu','Imu')]:
        plugin=E.SubElement(world,'plugin',filename=f'gz-sim-{lib}-system',name='gz::sim::systems::'+cls)
        if lib=='sensors':
            E.SubElement(plugin,'render_engine').text='ogre2'
    physics=E.SubElement(world,'physics',name='office',type='ode')
    E.SubElement(physics,'max_step_size').text='0.003'
    E.SubElement(physics,'real_time_factor').text='1'
    light=E.SubElement(world,'light',type='directional',name='day')
    E.SubElement(light,'direction').text='0.3 0.1 -1'
    E.SubElement(light,'diffuse').text='0.85 0.85 0.85 1'
    for b in boxes+[box('floor',0,0,10,8,.1,'0.65 0.65 0.65',-.1)]:
        model=E.SubElement(world,'model',name=b['name'])
        E.SubElement(model,'static').text='true'
        E.SubElement(model,'pose').text=f"{b['x']} {b['y']} {b['z']+b['h']/2} 0 0 0"
        link=E.SubElement(model,'link',name='body')
        for kind in ('collision','visual'):
            part=E.SubElement(link,kind,name=kind)
            geom=E.SubElement(E.SubElement(part,'geometry'),'box')
            E.SubElement(geom,'size').text=f"{b['w']} {b['d']} {b['h']}"
            if kind=='visual':
                mat=E.SubElement(part,'material')
                for field in ('ambient','diffuse'):
                    E.SubElement(mat,field).text=b['color']+' 1'
    E.indent(sdf)
    E.ElementTree(sdf).write(folder/'world.sdf',encoding='utf-8')
    # PGM 行从上到下，地图原点位于左下角。只采样激光平面上的障碍物。
    grid=bytearray()
    for j in range(160):
        y=4-(j+.5)*.05
        for i in range(200):
            x=-5+(i+.5)*.05
            hit=any(b['z']<=.18<=b['z']+b['h'] and abs(x-b['x'])<=b['w']/2 and abs(y-b['y'])<=b['d']/2 for b in boxes)
            grid.append(0 if hit else 205 if abs(x)>4 or abs(y)>3 else 254)
    (folder/'map.pgm').write_bytes(b'P5\n200 160\n255\n'+grid)
    (folder/'map.yaml').write_text('image: map.pgm\nresolution: 0.05\norigin: [-5.0, -4.0, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')

if __name__=='__main__':
    generate(Path(sys.argv[1]),office())
