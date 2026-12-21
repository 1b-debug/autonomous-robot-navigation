"""通过仿真时钟驱动，控制器不读取位置真值。"""
import sys
from pathlib import Path
import threading
import csv
import time
from gz.transport13 import Node
from gz.msgs10.clock_pb2 import Clock
from gz.msgs10.twist_pb2 import Twist
from gz.msgs10.laserscan_pb2 import LaserScan
from gz.msgs10.imu_pb2 import IMU
from gz.msgs10.odometry_pb2 import Odometry
from gz.msgs10.pointcloud_packed_pb2 import PointCloudPacked
from gz.msgs10.image_pb2 import Image

def drive(folder, mode):
    node=Node()
    pub=node.advertise('/cmd_vel',Twist)
    done=threading.Event()
    start=prev=None
    streams={'/scan':LaserScan,'/imu':IMU,'/odom':Odometry}
    if mode=='cloud':
        streams['/lidar3d/points']=PointCloudPacked
    if mode=='rgbd':
        streams.update({'/rgbd/image':Image,'/rgbd/depth_image':Image})
    counts={s:0 for s in streams}
    with (folder/'sensors.csv').open('x',buffering=1) as f:
        writer=csv.writer(f)
        writer.writerow(['topic','time','n','x','y','angle_or_rate'])
        def receive(topic):
            def handle(m):
                t=m.header.stamp.sec+m.header.stamp.nsec*1e-9
                if topic=='/scan':
                    row=(len(m.ranges),m.ranges[0],m.ranges[len(m.ranges)//2],m.angle_min)
                elif topic=='/odom':
                    row=(1,m.pose.position.x,m.pose.position.y,m.twist.angular.z)
                elif topic=='/imu':
                    row=(1,m.linear_acceleration.x,m.linear_acceleration.y,m.angular_velocity.z)
                else:
                    row=(len(m.data),m.width,m.height,None)
                counts[topic]+=1
                writer.writerow([topic,t,*row])
            return handle
        for topic,cls in streams.items():
            if not node.subscribe(cls,topic,receive(topic)):
                raise ValueError(topic)
        def tick(m):
            nonlocal start,prev
            t=m.sim.sec+m.sim.nsec*1e-9
            if start is None:
                start=t
            if prev is not None and t-prev<.04:
                return
            prev=t
            elapsed=t-start
            cmd=Twist()
            if 1<elapsed<4:
                cmd.linear.x=.3
            if 5<elapsed<7:
                cmd.angular.z=.65
            pub.publish(cmd)
            if elapsed>=8.5:
                done.set()
        node.subscribe(Clock,'/clock',tick)
        try:
            if not done.wait(68):
                raise TimeoutError('无足够仿真时钟')
        finally:
            node.unsubscribe('/clock')
            pub.publish(Twist())
            for topic in streams:
                node.unsubscribe(topic)
            time.sleep(.1)
        print(counts)
        if min(counts.values())<3:
            raise ValueError('传感器缺少有效观测')

if __name__=='__main__':
    drive(Path(sys.argv[1]),sys.argv[2])
