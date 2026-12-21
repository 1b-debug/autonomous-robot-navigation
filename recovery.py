"""只在连续新扫描、TF 可用、定位协方差和静止观测均通过检查后恢复。"""
import time
from math import isfinite
import rclpy
from geometry_msgs.msg import Twist
from tf2_ros import Buffer, TransformListener
from rclpy.time import Time

class Recovery:
    def __init__(self,nav,stop,stationary):
        self.nav=nav
        self.stop=stop
        self.tf=Buffer()
        self.listener=TransformListener(self.tf,nav)
        self.stationary=stationary
        self.last=None
        self.good=0
        self.cov=None
        self.cov_stamp=None
        self.first=None
        self.events=[]
    def scan(self,m):
        t=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
        if self.last is None or not 0<t-self.last<.35:
            self.good=0
            self.first=t
        self.good+=1
        self.last=t
    def stale(self):
        return self.last is not None and self.nav.get_clock().now().nanoseconds/1e9-self.last>.65
    def resume(self,goal):
        nav=self.nav
        stamp=lambda:nav.get_clock().now().nanoseconds/1e9
        event=dict(cancelled=stamp(),last_scan=self.last)
        self.events.append(event)
        nav.cancelTask()
        self.good=0
        self.stationary.clear()
        deadline=time.monotonic()+12
        next_pub=0.
        while time.monotonic()<deadline:
            if time.monotonic()>=next_pub:
                self.stop.publish(Twist())
                next_pub=time.monotonic()+.05
            rclpy.spin_once(nav,timeout_sec=.02)
            if self.good<3 or self.stale() or stamp()-self.last>.30:
                continue
            if not self.stationary or self.stationary[-1]-self.stationary[0]<.4:
                continue
            if self.cov is None or not isfinite(self.cov) or not 0<=self.cov<.25:
                continue
            if (self.first is None or self.first<=event['cancelled'] or self.cov_stamp is None
                    or self.cov_stamp<self.first or not 0<=stamp()-self.cov_stamp<=.8):
                continue
            now=nav.get_clock().now()
            if not self.tf.can_transform('map','odom',now):
                continue
            if not self.tf.can_transform('odom','base_footprint',Time()):
                continue
            event.update(resume=stamp(),scan_count=self.good,trace=self.cov,
                         localization_time=self.cov_stamp,first_fresh=self.first)
            goal.header.stamp=now.to_msg()
            return nav.goToPose(goal)
        return False
