"""导航专项传感器配置。保留原 5 Hz 标定和建图配置。"""
import json
from xml.etree import ElementTree as ET

def sensors(out):
    rover=ET.parse(out/'rover.sdf')
    rover.find(".//sensor[@name='base_scan_sensor']/update_rate").text='15'
    extra=[]
    for link in rover.findall('model/link'):
        for c in link.findall('collision'):
            name=c.attrib['name']
            if name=='deck_collision':
                continue
            key=name+'_contact'
            sensor=ET.SubElement(link,'sensor',type='contact',name=key)
            ET.SubElement(sensor,'always_on').text='true'
            ET.SubElement(sensor,'update_rate').text='0'
            ET.SubElement(ET.SubElement(sensor,'contact'),'collision').text=name
            extra.append('/world/default/model/rover01/link/'+link.attrib['name']+'/sensor/'+key+'/contact')
    rover.write(out/'rover.sdf',encoding='utf8')
    f=out/'calibration.json'
    cfg=json.loads(f.read_text())
    cfg['sensors']['base_scan']['hz']=15
    cfg['extra_contact_topics']=extra
    f.write_text(json.dumps(cfg,indent=2))
    return extra

def tune(cfg):
    cfg['amcl']['ros__parameters'].update(update_min_d=.005,update_min_a=.008,
        alpha1=.04,alpha2=.04,alpha3=.04,alpha4=.04)
    cfg['controller_server']['ros__parameters']['general_goal_checker'].update(
        xy_goal_tolerance=.16,yaw_goal_tolerance=.18)
    smooth=cfg['velocity_smoother']['ros__parameters']
    smooth.update(smoothing_frequency=30.,velocity_timeout=.25)
    return cfg
