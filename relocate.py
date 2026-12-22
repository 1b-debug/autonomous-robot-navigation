"""M01 定位专项。人为重置粒子先验，检测定位跳变，停车后用最后可信位姿与轮速重新初始化。"""
import copy
import json
import math
import time
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped,Twist
from std_srvs.srv import Empty
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry

def yaw(q):
    return 2*math.atan2(q.z,q.w)

def rotate(x,y,a):
    return x*math.cos(a)-y*math.sin(a),x*math.sin(a)+y*math.cos(a)

class Relocation:
    def __init__(self,nav,stop,stationary,root):
        self.nav=nav
        self.stop=stop
        self.stationary=stationary
        self.file=root/'relocation.json'
        self.out=nav.create_publisher(PoseWithCovarianceStamped,'initialpose',10)
        self.update=nav.create_client(Empty,'request_nomotion_update')
        self.odom=self.last=self.good=self.anchor=None
        self.started=None
        self.events={}
        nav.create_subscription(Odometry,'odom',self.wheel,qos_profile_sensor_data)
        nav.create_subscription(PoseWithCovarianceStamped,'amcl_pose',self.localization,qos_profile_sensor_data)
    def now(self):
        return self.nav.get_clock().now().nanoseconds/1e9
    def log(self,tag,**kw):
        self.events[tag]=dict(t=self.now(),**kw)
        self.file.write_text(json.dumps(self.events,indent=2))
    def wheel(self,m):
        self.odom=m.pose.pose
    def localization(self,m):
        p=m.pose.pose.position
        self.last=m
        if not self.odom or 'jump' in self.events:
            return
        if self.good is not None:
            b=self.good.pose.pose.position
            jump=math.hypot(p.x-b.x,p.y-b.y)
            dt=(m.header.stamp.sec-self.good.header.stamp.sec+
                (m.header.stamp.nanosec-self.good.header.stamp.nanosec)/1e9)
            if jump>.30+max(0.,dt)*.46:
                self.log('jump',distance_m=jump)
                return
        self.good=m
        self.anchor=self.odom
    def tick(self,goal):
        if 'resumed' in self.events:
            return True
        if self.started is None:
            self.started=self.now()
        if self.now()-self.started>=3. and self.good is not None and 'injected' not in self.events:
            shifted=copy.deepcopy(self.good)
            shifted.header.stamp=self.nav.get_clock().now().to_msg()
            shifted.pose.pose.position.y+=.7
            self.out.publish(shifted)
            self.log('injected',y_offset=.7)
        if 'jump' not in self.events:
            return True
        self.nav.cancelTask()
        self.log('cancelled')
        self.stationary.clear()
        deadline=time.monotonic()+12
        next_request=0.
        while time.monotonic()<deadline:
            self.stop.publish(Twist())
            rclpy.spin_once(self.nav,timeout_sec=.01)
            if not self.stationary or self.stationary[-1]-self.stationary[0]<.5:
                continue
            if 'reset' not in self.events:
                msg=copy.deepcopy(self.good)
                msg.header.stamp=self.nav.get_clock().now().to_msg()
                p=msg.pose.pose
                delta=yaw(p.orientation)-yaw(self.anchor.orientation)
                dx,dy=rotate(self.odom.position.x-self.anchor.position.x,
                             self.odom.position.y-self.anchor.position.y,delta)
                p.position.x+=dx
                p.position.y+=dy
                a=yaw(self.odom.orientation)+delta
                p.orientation.z,p.orientation.w=math.sin(a/2),math.cos(a/2)
                msg.pose.covariance[0]=msg.pose.covariance[7]=.01
                msg.pose.covariance[35]=.01
                msg.pose.covariance[1]=msg.pose.covariance[6]=0.
                self.out.publish(msg)
                self.log('reset',x=p.position.x,y=p.position.y)
                continue
            if time.monotonic()>=next_request and self.update.service_is_ready():
                self.update.call_async(Empty.Request())
                next_request=time.monotonic()+.2
            r=self.events['reset']
            stamp=self.last.header.stamp.sec+self.last.header.stamp.nanosec/1e9
            p=self.last.pose.pose.position
            c=self.last.pose.covariance
            if stamp>r['t']+.35 and math.hypot(p.x-r['x'],p.y-r['y'])<.2 and 0<=c[0]+c[7]<.03:
                self.log('resumed',measurement_s=stamp,trace=c[0]+c[7])
                goal.header.stamp=self.nav.get_clock().now().to_msg()
                return self.nav.goToPose(goal)
        self.log('expired')
        return False
