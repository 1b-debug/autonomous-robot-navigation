"""独立 Gazebo 真值记录器。仅订阅实体位置和接触，M03 对行人按仿真时钟下发速度。"""
import csv
import json
import sys
import threading
import time
from pathlib import Path
from gz.transport13 import Node
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.contacts_pb2 import Contacts
from gz.msgs10.twist_pb2 import Twist

def stamp(msg):
    return msg.header.stamp.sec+msg.header.stamp.nsec*1e-9

def record(out,duration):
    config=json.loads((out/'task.json').read_text())
    done=threading.Event()
    node=Node()
    mover=config['walker']
    pub=node.advertise('/walker/velocity',Twist) if mover else None
    start=None
    moving=threading.Event()
    phase=None
    def command(m):
        if abs(m.linear.x)+abs(m.angular.z)>.001:
            moving.set()
    if mover and not node.subscribe(Twist,'/cmd_vel',command):
        raise RuntimeError('无法订阅运动起始信号')
    names={'rover01','turtlebot3_waffle','walker'}
    with (out/'truth.csv').open('x',buffering=1) as f,(out/'contacts.csv').open('x',buffering=1) as g:
        xyz=csv.writer(f)
        xyz.writerow(['t','name','x','y','z','qx','qy','qz','qw'])
        contact=csv.writer(g)
        contact.writerow(['t','a','b'])
        def tick(msg):
            nonlocal start,phase
            t=stamp(msg)
            if start is None:
                start=t
            if mover and moving.is_set():
                if phase is None:
                    phase=t
                    print('行人启动',phase,flush=True)
                cmd=Twist()
                dt=t-phase-mover.get('delay_s',0)
                if dt>=0:
                    cmd.linear.y=mover['speed_m_s']*(-1 if int(dt/mover['half_cycle_s'])%2 else 1)
                pub.publish(cmd)
            for p in msg.pose:
                if p.name in names:
                    q=p.orientation
                    xyz.writerow([t,p.name,p.position.x,p.position.y,p.position.z,q.x,q.y,q.z,q.w])
            if t-start>=duration:
                done.set()
        def hit(msg):
            for c in msg.contact:
                a,b=c.collision1.name,c.collision2.name
                if 'floor::' not in a+b:
                    contact.writerow([stamp(msg),a,b])
        pose_topic='/world/default/dynamic_pose/info'
        # Harmonic 的 Contact 系统实际发布实体路径，忽略 SDF 中的自定义 topic。
        contact_topic='/world/default/model/rover01/link/base_link/sensor/deck_contact/contact'
        if not node.subscribe(Pose_V,pose_topic,tick) or not node.subscribe(Contacts,contact_topic,hit):
            raise RuntimeError('无法订阅仿真真值')
        for topic in config.get('extra_contacts',[]):
            if not node.subscribe(Contacts,topic,hit):
                raise RuntimeError(topic)
        try:
            if not done.wait(duration*6+15):
                raise TimeoutError('未收到足够的动态位姿')
        finally:
            node.unsubscribe(pose_topic)
            node.unsubscribe(contact_topic)
            for topic in config.get('extra_contacts',[]):
                node.unsubscribe(topic)
            if pub:
                node.unsubscribe('/cmd_vel')
                pub.publish(Twist())
            time.sleep(.1)

if __name__=='__main__':
    record(Path(sys.argv[1]),float(sys.argv[2]))
