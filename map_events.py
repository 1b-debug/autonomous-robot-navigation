"""对建图系统的实际后端更新与传感器接收计数，和 TF 输出分列。"""
import csv
from pathlib import Path
import sys
import time
import rclpy
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan,PointCloud2,Image

def main(root,profile):
    rclpy.init()
    node=rclpy.create_node('map_events')
    with (root/'updates.csv').open('x',buffering=1) as f:
        w=csv.writer(f)
        w.writerow(['topic','measurement','sim','wall','ref','closure','proximity'])
        def record(key,m):
            stamp=m.header.stamp
            w.writerow([key,stamp.sec+stamp.nanosec/1e9,node.get_clock().now().nanoseconds/1e9,
                        time.monotonic(),getattr(m,'ref_id',''),getattr(m,'loop_closure_id',''),
                        getattr(m,'proximity_detection_id','')])
        def listen(kind,topic):
            node.create_subscription(kind,topic,lambda m:record(topic,m),qos_profile_sensor_data)
        listen(OccupancyGrid,'map')
        if profile=='planar':
            listen(LaserScan,'scan')
            listen(PoseWithCovarianceStamped,'pose')
        else:
            from rtabmap_msgs.msg import Info
            listen(Info,'info')
            if profile=='cloud':
                listen(PointCloud2,'lidar3d/points')
            else:
                listen(Image,'rgbd/image')
                listen(Image,'rgbd/depth_image')
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
        finally:
            node.destroy_node()
            rclpy.try_shutdown()

if __name__=='__main__':
    main(Path(sys.argv[1]),sys.argv[2])
