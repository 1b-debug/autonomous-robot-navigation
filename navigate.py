"""M01 闭环冒烟测试。里程计为局部观测，不能替代仿真真值。"""
import csv
import json
import math
import sys
import time
from pathlib import Path
import rclpy
from geometry_msgs.msg import PoseStamped, Twist, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.qos import qos_profile_sensor_data

def main():
    rclpy.init()
    nav=BasicNavigator()
    stop=nav.create_publisher(Twist,'cmd_vel',10)
    counts={'scan':0,'odom':0,'cmd':0}
    last=[]
    stationary=[]
    with (Path(sys.argv[1])/'trajectory.csv').open('w',buffering=1) as f:
        writer=csv.writer(f)
        writer.writerow(['t','x_odom','y_odom','v','w'])
        def odom(m):
            counts['odom']+=1
            p=m.pose.pose.position
            t=m.header.stamp
            v=m.twist.twist
            last[:]=[v.linear.x,v.angular.z]
            stamp=t.sec+t.nanosec*1e-9
            if max(map(abs,last))>=.01:
                stationary.clear()
            else:
                stationary.append(stamp)
            writer.writerow([t.sec+t.nanosec*1e-9,p.x,p.y,*last])
        def scan(m):
            if recovery:
                recovery.scan(m)
            counts['scan']+=1
        def cmd(m):
            if abs(m.linear.x)+abs(m.angular.z)>0.001:
                counts['cmd']+=1
        nav.create_subscription(Odometry,'odom',odom,qos_profile_sensor_data)
        nav.create_subscription(LaserScan,'scan',scan,qos_profile_sensor_data)
        nav.create_subscription(Twist,'cmd_vel',cmd,10)
        folder=Path(sys.argv[1])
        task=folder/'task.json'
        recovery=None
        relocation=None
        if task.exists() and json.loads(task.read_text()).get('mission')=='relocalize':
            from relocate import Relocation
            relocation=Relocation(nav,stop,stationary,folder)
        if task.exists() and json.loads(task.read_text()).get('recovery'):
            from recovery import Recovery
            recovery=Recovery(nav,stop,stationary)
        route=json.loads(task.read_text())['route_xy_yaw'] if task.exists() else [[-2.5,0,0],[2.4,0,0]]
        estimate=(folder/'amcl.csv').open('w',buffering=1)
        ew=csv.writer(estimate)
        ew.writerow(['t','x','y','yaw','xx','yy','xy','aa'])
        def localized(m):
            p=m.pose.pose
            q=p.orientation
            c=m.pose.covariance
            if recovery:
                recovery.cov=c[0]+c[7]
                recovery.cov_stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
            ew.writerow([m.header.stamp.sec+m.header.stamp.nanosec*1e-9,p.position.x,p.position.y,
                         2*math.atan2(q.z,q.w),c[0],c[7],c[1],c[35]])
        nav.create_subscription(PoseWithCovarianceStamped,'amcl_pose',localized,qos_profile_sensor_data)
        def pose(x,y,a):
            p=PoseStamped()
            p.header.frame_id='map'
            p.header.stamp=nav.get_clock().now().to_msg()
            p.pose.position.x=float(x)
            p.pose.position.y=float(y)
            p.pose.orientation.z=math.sin(a/2)
            p.pose.orientation.w=math.cos(a/2)
            return p
        try:
            # 首次发布可能早于定位节点发现。仅在静止初始化阶段重发。
            deadline=time.monotonic()+35
            next_pose=0.
            while not nav.initial_pose_received:
                now=time.monotonic()
                if now>=deadline:
                    raise RuntimeError('初始化期间未收到定位消息')
                if now>=next_pose and counts['scan'] and counts['odom']:
                    nav.setInitialPose(pose(*route[0]))
                    next_pose=now+1.
                rclpy.spin_once(nav,timeout_sec=.02)
            nav.waitUntilNav2Active()
            # Jazzy 的生命周期等待含阻塞休眠，先排空积压的时钟和扫描。
            deadline=time.monotonic()+10
            begin=time.monotonic()
            recent=[]
            max_span=.35 if task.exists() else 1.
            def sync_scan(msg):
                recent.append(msg.header.stamp.sec+msg.header.stamp.nanosec/1e9)
            probe=nav.create_subscription(LaserScan,'scan',sync_scan,qos_profile_sensor_data)
            while True:
                rclpy.spin_once(nav,timeout_sec=.02)
                current=nav.get_clock().now().nanoseconds/1e9
                if time.monotonic()>=deadline:
                    raise RuntimeError('派发前未取得连续新鲜扫描和静止里程计')
                if (time.monotonic()-begin>.5 and len(recent)>=4 and
                        0<=current-recent[-1]<.15 and .05<recent[-1]-recent[-4]<max_span and
                        stationary and 0<=current-stationary[-1]<.15 and
                        (not recovery or (recovery.last is not None and 0<=current-recovery.last<.15))):
                    break
            nav.destroy_subscription(probe)
            (folder/'ready.json').write_text(json.dumps(dict(sim=current,wall=time.monotonic(),
                scan=recent[-4:],odom=stationary[-1])))
            print('导航就绪',counts)
            for goal in route[1:]:
                sent_wall=time.monotonic()
                if not nav.goToPose(pose(*goal)):
                    raise RuntimeError('目标被拒绝')
                start=nav.get_clock().now()
                while not nav.isTaskComplete():
                    if relocation and not relocation.tick(pose(*goal)):
                        raise RuntimeError('定位恢复未通过')
                    if recovery and recovery.stale():
                        if recovery.events:
                            nav.cancelTask()
                            break
                        ok=recovery.resume(pose(*goal))
                        (folder/'recovery.json').write_text(json.dumps(recovery.events,indent=2))
                        if not ok:
                            break
                    if (nav.get_clock().now()-start).nanoseconds>75e9:
                        nav.cancelTask()
                        break
                result=nav.getResult()
                with (folder/'goals.jsonl').open('a') as stream:
                    print(json.dumps(dict(goal=goal,start=start.nanoseconds/1e9,sent_wall=sent_wall,
                        end=nav.get_clock().now().nanoseconds/1e9,result=result.name)),file=stream)
                if result!=TaskResult.SUCCEEDED:
                    break
            before=counts['odom']
            stationary.clear()
            end_sim=nav.get_clock().now().nanoseconds/1e9
            deadline=time.monotonic()+8
            next_stop=0.
            while time.monotonic()<deadline:
                if time.monotonic()>=next_stop:
                    stop.publish(Twist())
                    next_stop=time.monotonic()+.05
                rclpy.spin_once(nav,timeout_sec=.02)
                if stationary and stationary[-1]-max(end_sim,stationary[0])>=.65:
                    break
            else:
                raise TimeoutError('未取得连续 0.65 秒静止观测')
            print(result,counts,'末速度',last)
            if not (result==TaskResult.SUCCEEDED and min(counts.values())>0 and counts['odom']>before and max(map(abs,last))<.01):
                raise RuntimeError('导航或停车核验未通过')
        finally:
            estimate.close()
            stop.publish(Twist())
            nav.destroy_node()
            rclpy.shutdown()

if __name__=='__main__':
    main()
