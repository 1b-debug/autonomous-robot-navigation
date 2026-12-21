"""单一底盘指令出口。定时检查上游超时、激光新鲜度以及速度上限。"""
import csv
import math
import sys
import time
from pathlib import Path
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped,Twist
from sensor_msgs.msg import LaserScan
from rcl_interfaces.srv import SetParameters
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from policy import bounded,limits,triggers

def main(root,mode,loss):
    rclpy.init()
    node=rclpy.create_node('drive_gate')
    def now():
        return node.get_clock().now().nanoseconds*1e-9
    def stamp(m):
        return m.header.stamp.sec+m.header.stamp.nanosec*1e-9
    latest=[-1.,0.,0.]
    scan=[-1.]
    initial=[None]
    spread=[0.,-1.]
    def command(m):
        t=now()
        if initial[0] is None and abs(m.linear.x)+abs(m.angular.z)>.001:
            initial[0]=t
        if loss and initial[0] is not None and t-initial[0]>=2.:
            return
        latest[:]=[t,m.linear.x,m.angular.z]
    def pose(m):
        c=m.pose.covariance
        spread[:]=[math.sqrt(max(0.,c[0]+c[7])),stamp(m)]
    def measure(m):
        scan[0]=stamp(m)
    node.create_subscription(Twist,'cmd_vel',command,10)
    node.create_subscription(LaserScan,'scan',measure,qos_profile_sensor_data)
    node.create_subscription(PoseWithCovarianceStamped,'amcl_pose',pose,qos_profile_sensor_data)
    pub=node.create_publisher(Twist,'drive_cmd',10)
    pending={}
    applied={'global':.70,'local':.70}
    services={k:node.create_client(SetParameters,'/'+k+'_costmap/'+k+'_costmap/set_parameters')
              for k in applied}
    last_request=[-1.]
    with (root/'drive.csv').open('x',buffering=1) as f,(root/'inflation.csv').open('x',buffering=1) as g:
        writer=csv.writer(f)
        writer.writerow('sim wall command scan loc spread limit radius global local v_in w_in v w reason spread_level age_level'.split())
        updates=csv.writer(g)
        updates.writerow('sim map radius success reason'.split())
        def update(t,target):
            for k,(future,r) in list(pending.items()):
                if future.done():
                    answer=future.result().results[0]
                    updates.writerow([t,k,r,answer.successful,answer.reason])
                    if answer.successful:
                        applied[k]=r
                    del pending[k]
            if pending or t-last_request[0]<.5:
                return
            for k,svc in services.items():
                if applied[k]!=target and svc.service_is_ready():
                    req=SetParameters.Request()
                    req.parameters=[Parameter('inflation_layer.inflation_radius',value=target).to_parameter_msg()]
                    pending[k]=(svc.call_async(req),target)
                    last_request[0]=t
        def tick():
            t=now()
            tc,v,w=latest
            age=t-scan[0]
            cap,radius=limits(mode,spread[0],age)
            reason='ok'
            if tc<0 or t-tc>.20:
                reason='timeout'
            elif scan[0]<0 or age>.50:
                reason='scan'
            cmd=Twist()
            if reason=='ok':
                cmd.linear.x,cmd.angular.z=bounded(v,w,cap)
            pub.publish(cmd)
            update(t,radius)
            writer.writerow([t,time.monotonic(),tc,scan[0],spread[1],spread[0],cap,radius,
                             applied['global'],applied['local'],v,w,cmd.linear.x,cmd.angular.z,reason,
                             *triggers(spread[0],age)])
        node.create_timer(1/30,tick)
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
        finally:
            if rclpy.ok():
                pub.publish(Twist())
            node.destroy_node()
            rclpy.try_shutdown()

if __name__=='__main__':
    main(Path(sys.argv[1]),sys.argv[2],sys.argv[3]=='loss')
