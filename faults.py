"""按首条运动指令的仿真时刻触发激光退化。保留测量时戳。"""
import csv
from collections import deque
from pathlib import Path
import math
import random
import sys
import rclpy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data

MODES=('clean','noise','bias','delay','loss','outage')

def alter(m,mode,t,index,seed):
    if mode=='outage' and 3<=t<5:
        return None
    if mode=='loss' and t>=0 and index%3==0:
        return None
    if mode in ('noise','bias') and t>=0:
        rng=random.Random((seed<<32)+index)
        for i,v in enumerate(m.ranges):
            if math.isfinite(v) and m.range_min<=v<=m.range_max:
                shift=rng.gauss(0,.08) if mode=='noise' else min(.20,.02*t)
                m.ranges[i]=max(m.range_min,min(m.range_max,v+shift))
    return m

def main(out,mode,seed):
    rclpy.init()
    node=rclpy.create_node('scan_faults')
    pub=node.create_publisher(LaserScan,'scan',10)
    queue=deque()
    origin=None
    index=0
    def now():
        return node.get_clock().now().nanoseconds/1e9
    def command(m):
        nonlocal origin
        if origin is None and abs(m.linear.x)+abs(m.angular.z)>.001 and now()>0:
            origin=now()
    with (out/'scans.csv').open('x',buffering=1) as f:
        writer=csv.writer(f)
        writer.writerow(['measured','elapsed','received','published','event','index',
                         'min','max','raw_f32','sent_f32'])
        def scan(m):
            nonlocal index
            stamp=m.header.stamp.sec+m.header.stamp.nanosec/1e9
            elapsed=-1 if origin is None else stamp-origin
            if elapsed>=0:
                index+=1
            recv=now()
            raw=[m.range_min,m.range_max,m.ranges.tobytes().hex()]
            x=alter(m,mode,elapsed,index,seed)
            if x is None:
                writer.writerow([stamp,elapsed,recv,'','drop',index,*raw,''])
                return
            delay=.25 if mode=='delay' and elapsed>=0 else 0.
            queue.append((recv+delay,x,stamp,elapsed,recv,index,raw))
            drain()
        def drain():
            while queue and queue[0][0]<=now():
                _,x,stamp,t,recv,k,raw=queue.popleft()
                pub.publish(x)
                writer.writerow([stamp,t,recv,now(),'sent',k,*raw,x.ranges.tobytes().hex()])
        node.create_subscription(LaserScan,'scan_raw',scan,qos_profile_sensor_data)
        node.create_subscription(Twist,'cmd_vel',command,qos_profile_sensor_data)
        node.create_timer(.01,drain)
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
        finally:
            node.destroy_node()
            rclpy.try_shutdown()

if __name__=='__main__':
    main(Path(sys.argv[1]),sys.argv[2],int(sys.argv[3]))
