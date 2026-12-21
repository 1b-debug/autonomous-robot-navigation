"""以三维点云或 RGB-D 观测构图。轮式里程计作为共同运动先验。"""
from pathlib import Path
import yaml

def graph(start,out,profile):
    cloud=profile=='cloud'
    params=dict(use_sim_time=True,frame_id='base_footprint',map_frame_id='map',
                odom_frame_id='odom',database_path=str(out/'graph.db'),
                subscribe_rgb=not cloud,subscribe_depth=not cloud,subscribe_scan_cloud=cloud,
                subscribe_scan=False,subscribe_rgbd=False,approx_sync=True,
                approx_sync_max_interval=.05,qos=2,qos_camera_info=2,qos_scan=2,
                wait_for_transform=.5,tf_delay=.05,publish_tf=True,
                **{'Rtabmap/DetectionRate':'3','RGBD/LinearUpdate':'0.08',
                   'RGBD/AngularUpdate':'0.08','RGBD/ProximityBySpace':'true',
                   'Grid/Sensor':'0' if cloud else '1','Grid/3D':'true',
                   'Grid/CellSize':'0.05','Grid/RangeMax':'8.0',
                   'Grid/MaxGroundHeight':'0.05','Grid/MaxObstacleHeight':'2.5',
                   'Grid/NormalsSegmentation':'false','Grid/RayTracing':'true',
                   'Reg/Strategy':'1' if cloud else '0','Reg/Force3DoF':'true',
                   'Icp/VoxelSize':'0.06','Icp/PointToPlane':'true',
                   'Icp/MaxCorrespondenceDistance':'0.2','Icp/CorrespondenceRatio':'0.12',
                   'Mem/STMSize':'5','Kp/MaxFeatures':'-1' if cloud else '500'})
    path=out/'rtab.yaml'
    path.write_text(yaml.safe_dump({'/**':{'ros__parameters':params}}))
    remaps=['scan_cloud:=/lidar3d/points'] if cloud else [
        'rgb/image:=/rgbd/image','depth/image:=/rgbd/depth_image','rgb/camera_info:=/rgbd/camera_info']
    # 原始 IMU 不含绝对姿态，显式隔离，避免将其当作姿态先验。
    remaps.append('imu:=/unused/imu_orientation')
    args=[s for pair in [('-r',r) for r in remaps] for s in pair]
    start('slam','ros2','run','rtabmap_slam','rtabmap','--ros-args','--params-file',path,*args)
