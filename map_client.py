"""开发用固定时序往返。只向底盘发速度指令，独立保存地图和估计。"""
import csv
import json
from pathlib import Path
import sys
import time
import math
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from tf2_ros import Buffer, TransformListener, TransformException
from rclpy.time import Time

def main(out):
    rclpy.init()
    node=rclpy.create_node('map_probe')
    buf=Buffer()
    listener=TransformListener(buf,node)
    pub=node.create_publisher(Twist,'cmd_vel',10)
    grids=[]
    odom=[]
    qos=qos_profile_sensor_data
    if json.loads((out/'task.json').read_text())['profile']!='planar':
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(OccupancyGrid,'map',lambda m:grids.__setitem__(slice(None),[m]),qos)
    def record(m):
        odom[:]=[m]
        p=m.pose.pose.position
        q=m.pose.pose.orientation
        wheels.writerow([m.header.stamp.sec+m.header.stamp.nanosec/1e9,p.x,p.y,
                         2*math.atan2(q.z,q.w),time.monotonic()])
    node.create_subscription(Odometry,'odom',record,qos_profile_sensor_data)
    deadline=time.monotonic()+120
    start=None
    last=-1
    seen=-1
    try:
        with (out/'mapped.csv').open('x',buffering=1) as f, (out/'wheel.csv').open('x',buffering=1) as wf:
            wheels=csv.writer(wf)
            wheels.writerow(['t','x','y','yaw','wall'])
            w=csv.writer(f)
            w.writerow(['t','x','y','yaw','received_sim','wall'])
            while time.monotonic()<deadline:
                rclpy.spin_once(node,timeout_sec=.05)
                now=node.get_clock().now().nanoseconds/1e9
                if not odom or now<=0 or now-last<.05:
                    continue
                last=now
                try:
                    pose=buf.lookup_transform('map','base_footprint',Time())
                except TransformException:
                    pose=None
                if pose is not None:
                    stamp=pose.header.stamp.sec+pose.header.stamp.nanosec/1e9
                    p=pose.transform.translation
                    q=pose.transform.rotation
                    if stamp>seen:
                        w.writerow([stamp,p.x,p.y,2*math.atan2(q.z,q.w),now,time.monotonic()])
                        seen=stamp
                if start is None:
                    if not grids or pose is None:
                        continue
                    start=now
                    print('首张地图就绪',now)
                dt=now-start
                cmd=Twist()
                if 1<=dt<13:
                    cmd.linear.x=.28
                elif 14<=dt<19 or 33<=dt<38:
                    cmd.angular.z=math.pi/5
                elif 20<=dt<32:
                    cmd.linear.x=.28
                pub.publish(cmd)
                if dt>=41:
                    break
            else:
                raise TimeoutError('未完成建图往返')
        m=grids[0]
        info=m.info
        origin=info.origin
        meta=dict(width=info.width,height=info.height,resolution=info.resolution,
                  origin=[origin.position.x,origin.position.y,2*math.atan2(origin.orientation.z,origin.orientation.w)],
                  stamp=m.header.stamp.sec+m.header.stamp.nanosec/1e9,drive_start=start,drive_end=last)
        (out/'grid.json').write_text(json.dumps(meta,indent=2))
        (out/'grid.bin').write_bytes(m.data.tobytes())
        print(meta)
        if meta['stamp']<start+25 or max(m.data)<50 or min(m.data)>0:
            raise ValueError('地图过期或无有效观测')
    finally:
        pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()

if __name__=='__main__':
    main(Path(sys.argv[1]))
