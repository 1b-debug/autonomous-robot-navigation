"""在已加载 Jazzy 环境中串行运行，无需图形界面。"""
import argparse
import fcntl
import json
import os
from pathlib import Path
import signal
import subprocess as sp
import time
import yaml
from scenes import build
from rover.build import build as make_robot

HERE=Path(__file__).resolve().parent
SHARE=Path('/opt/ros/jazzy/share')

def run(out, scene, profile, mapping=False, guarded=False, fault=None, seed=17, recovery=False,
        planner='navfn',controller='mppi',strategy=None,command_loss=False,mission_name='standard',motion='standard'):
    out.mkdir(parents=True,exist_ok=False)
    make_robot(out,profile)
    contacts=[]
    if strategy:
        from nav_setup import sensors,tune
        contacts=sensors(out)
    build(scene,out,out/'rover.sdf')
    task=json.loads((out/'task.json').read_text())
    from missions import mission
    mission(out,task,mission_name)
    task.update(seed=seed,motion=motion,fault=fault,guarded=guarded,mapping=mapping,profile=profile,recovery=recovery,
                planner=planner,controller=controller,strategy=strategy,extra_contacts=contacts,command_loss=command_loss)
    (out/'task.json').write_text(json.dumps(task,indent=2))
    params=(SHARE/'nav2_bringup/params/nav2_params.yaml').read_text()
    params=params.replace('robot_radius: 0.22','robot_radius: 0.26')
    if guarded:
        cfg=yaml.safe_load(params)
        cm=cfg['collision_monitor']['ros__parameters']
        cm['polygons'].append('FrontStop')
        cm['FrontStop']=dict(type='polygon',action_type='stop',
                             points='[[0.85, 0.49], [0.85, -0.49], [0.02, -0.49], [0.02, 0.49]]',
                             min_points=3,visualize=False,enabled=True)
        cfg['controller_server']['ros__parameters']['FollowPath']['vx_max']=.35
        cfg['velocity_smoother']['ros__parameters']['max_velocity'][0]=.35
        params=yaml.safe_dump(cfg)
    if not mapping:
        from planner_config import configure
        cfg=configure(yaml.safe_load(params),planner,controller,seed)
        if strategy:
            tune(cfg)
        if motion=='bench':
            # 仅限低滑移仿真。减少转动时引入的虚假平移噪声。
            cfg['amcl']['ros__parameters'].update(alpha4=.0004)
        elif motion=='stride':
            # 多点掉头时，避免反向微小步长的方向歧义。低速输出频率会下降。
            cfg['amcl']['ros__parameters'].update(update_min_d=.025,update_min_a=.12)
        params=yaml.safe_dump(cfg)
    (out/'params.yaml').write_text(params)
    config=yaml.safe_load((SHARE/'nav2_minimal_tb3_sim/configs/turtlebot3_waffle_bridge.yaml').read_text())
    if strategy:
        drive,=[r for r in config if r['topic_name'].strip('/')=='cmd_vel']
        drive.pop('topic_name')
        drive.update(gz_topic_name='/cmd_vel',ros_topic_name='/drive_cmd')
    if fault:
        laser,=[r for r in config if r.get('topic_name','').strip('/')=='scan']
        laser.pop('topic_name')
        laser.update(gz_topic_name='/scan',ros_topic_name='/scan_raw')
    if profile=='cloud':
        config.append(dict(topic_name='/lidar3d/points',ros_type_name='sensor_msgs/msg/PointCloud2',gz_type_name='gz.msgs.PointCloudPacked',direction='GZ_TO_ROS'))
    if profile=='rgbd':
        for suffix,kind in [('image','Image'),('depth_image','Image'),('camera_info','CameraInfo')]:
            config.append(dict(topic_name='/rgbd/'+suffix,ros_type_name='sensor_msgs/msg/'+kind,gz_type_name='gz.msgs.'+kind,direction='GZ_TO_ROS'))
    (out/'bridge.yaml').write_text(yaml.safe_dump(config))
    jobs=[]
    def start(name,*cmd):
        with (out/(name+'.log')).open('w') as f:
            p=sp.Popen([str(x) for x in cmd],stdout=f,stderr=sp.STDOUT,start_new_session=True)
        jobs.append((name,p))
        with (out/'jobs.jsonl').open('a') as j:
            print(json.dumps([time.time(),name,p.pid,p.args]),file=j)
        return p
    def interrupt(*_):
        raise KeyboardInterrupt()
    signal.signal(signal.SIGTERM,interrupt)
    status=1
    try:
        start('sim','gz','sim','-s','-r','--seed',str(seed),out/'world.sdf')
        if fault:
            start('faults','python3','-u',HERE/'faults.py',out,fault,str(seed),'--ros-args','-p','use_sim_time:=true')
        start('observe','python3','-u',HERE/'observe.py',out,'180')
        if mapping:
            start('events','python3','-u',HERE/'map_events.py',out,profile,'--ros-args','-p','use_sim_time:=true')
        if not mapping:
            if strategy:
                start('gate','python3','-u',HERE/'drive_gate.py',out,strategy,'loss' if command_loss else 'normal',
                      '--ros-args','-p','use_sim_time:=true')
            start('timing','python3','-u',HERE/'telemetry.py',out,'--ros-args','-p','use_sim_time:=true')
        start('tf','ros2','run','robot_state_publisher','robot_state_publisher','--ros-args','-p','robot_description:='+(out/'robot.urdf').read_text(),'-p','use_sim_time:=true')
        start('bridge','ros2','run','ros_gz_bridge','parameter_bridge','--ros-args','-p','config_file:='+str(out/'bridge.yaml'))
        if mapping and profile!='planar':
            from graph_slam import graph
            graph(start,out,profile)
        elif mapping:
            config=yaml.safe_load((SHARE/'slam_toolbox/config/mapper_params_online_async.yaml').read_text())
            config['slam_toolbox']['ros__parameters'].update(map_update_interval=1.0,
                minimum_time_interval=.15,minimum_travel_distance=.08,minimum_travel_heading=.08,
                enable_interactive_mode=False,min_laser_range=.06)
            (out/'mapper.yaml').write_text(yaml.safe_dump(config))
            start('slam','ros2','launch','slam_toolbox','online_async_launch.py','use_sim_time:=true',
                  'slam_params_file:='+str(out/'mapper.yaml'))
        else:
            start('nav2','ros2','launch','nav2_bringup','bringup_launch.py','map:='+str(out/'map.yaml'),'params_file:='+str(out/'params.yaml'),'use_sim_time:=True','use_composition:=True')
        time.sleep(7)
        entry='map_client' if mapping else 'navigate'
        client=start(entry,'python3','-u',HERE/(entry+'.py'),out,'--ros-args','-p','use_sim_time:=true')
        deadline=time.monotonic()+135
        while client.poll() is None:
            for name,p in jobs[:-1]:
                if p.poll() is not None:
                    raise RuntimeError(name+' 提前退出')
            if time.monotonic()>deadline:
                raise TimeoutError('任务超时')
            time.sleep(.5)
        status=client.returncode
    finally:
        signal.signal(signal.SIGINT,signal.SIG_IGN)
        signal.signal(signal.SIGTERM,signal.SIG_IGN)
        for sig,delay in [(signal.SIGINT,6),(signal.SIGTERM,3),(signal.SIGKILL,1)]:
            for name,p in reversed(jobs):
                try:
                    os.killpg(p.pid,sig)
                    with (out/'shutdown.log').open('a') as f:
                        print(name,sig.name,file=f)
                except ProcessLookupError:
                    pass
            time.sleep(delay)
            for _,p in jobs:
                p.poll()
        (out/'exit').write_text(str(status)+'\n')
    return status

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('out',type=Path)
    parser.add_argument('--recover',action='store_true')
    from policy import MODES
    from missions import MODES as missions
    parser.add_argument('--mission',choices=missions,default='standard')
    parser.add_argument('--strategy',choices=MODES)
    parser.add_argument('--command-loss',action='store_true')
    parser.add_argument('--planner',choices=['navfn','rrt'],default='navfn')
    parser.add_argument('--controller',choices=['mppi','dwb'],default='mppi')
    parser.add_argument('--fault',choices=['clean','noise','bias','loss','delay','outage'])
    parser.add_argument('--seed',type=int,default=17)
    parser.add_argument('--guarded',action='store_true',help='启用前向激光停车区及低速配置')
    parser.add_argument('--mapping',action='store_true',help='二维激光自主建图，完全禁用 AMCL 与静态地图服务器')
    parser.add_argument('--scene',choices=['M01','M02','M03'],default='M01')
    parser.add_argument('--motion',choices=['standard','bench','stride'],default='standard',help='多点定位参数配置')
    parser.add_argument('--profile',choices=['planar','cloud','rgbd'],default='planar')
    args=parser.parse_args()
    if args.motion!='standard' and (not args.strategy or args.scene!='M02' or args.mission!='standard'):
        parser.error('专项定位参数仅用于 M02 多点策略试验')
    if (args.strategy and args.mapping) or (args.command_loss and not args.strategy):
        parser.error('策略仅用于导航，失联测试须指定策略')
    state=Path.home()/'robotics-autonomy'
    state.mkdir(exist_ok=True)
    with (state/'office.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        os.environ.update(ROS_DOMAIN_ID='84',GZ_PARTITION='rover84',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',ROS_LOG_DIR=str(state/'log'/args.out.name))
        raise SystemExit(run(args.out.resolve(),args.scene,args.profile,args.mapping,args.guarded,args.fault,args.seed,args.recover,args.planner,args.controller,args.strategy,args.command_loss,args.mission,args.motion))
