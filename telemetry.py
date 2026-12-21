"""旁路记录速度链、位姿更新与路径，不发送任何控制指令。"""
import json
from pathlib import Path
import sys
import time
import rclpy
from nav_msgs.msg import Path as Route,Odometry
from geometry_msgs.msg import Twist,PoseWithCovarianceStamped
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
from rclpy.qos import qos_profile_sensor_data

def main(root):
    rclpy.init()
    node=rclpy.create_node('timing_probe')
    with (root/'timing.jsonl').open('x',buffering=1) as stream:
        def record(topic,msg,values):
            stamp=msg.header.stamp if msg is not None else None
            t=None if stamp is None else stamp.sec+stamp.nanosec/1e9
            print(json.dumps([topic,node.get_clock().now().nanoseconds/1e9,time.monotonic(),t,values],
                  separators=(',',':')),file=stream)
        def sub(kind,topic,cb):
            node.create_subscription(kind,topic,cb,qos_profile_sensor_data)
        for name in ('cmd_vel_nav','cmd_vel_smoothed','cmd_vel','drive_cmd'):
            sub(Twist,name,lambda m,k=name:record(k,None,[m.linear.x,m.angular.z]))
        for name,kind in [('amcl_pose',PoseWithCovarianceStamped),('odom',Odometry),('scan',LaserScan)]:
            sub(kind,name,lambda m,k=name:record(k,m,None))
        sub(Route,'plan',lambda m:record('plan',m,[[p.pose.position.x,p.pose.position.y] for p in m.poses]))
        def tf(m):
            for tr in m.transforms:
                if tr.header.frame_id in ('map','odom'):
                    record('tf_'+tr.header.frame_id,tr,tr.child_frame_id)
        sub(TFMessage,'tf',tf)
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
        finally:
            node.destroy_node()
            rclpy.try_shutdown()

if __name__=='__main__':
    main(Path(sys.argv[1]))
