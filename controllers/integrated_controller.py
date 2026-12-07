#!/usr/bin/env python3
"""Integrated F1Tenth Task-1 (static obstacle avoidance) + Task-2 (multi-car).
Launch one node per car, with unique scan/odom/drive topics. role=ego enables
opponent-aware passing and lap counting; role=opp drives obstacle avoidance only.
"""
import math, time
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from ackermann_msgs.msg import AckermannDriveStamped

def yaw_of(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))

class IntegratedController(Node):
    DEFAULTS = {
        "role":"ego", "scan_topic":"/ego_racecar/scan",
        "odom_topic":"/ego_racecar/odom", "drive_topic":"/ego_racecar/drive",
        "other_odom_topics":"/opp_racecar/odom,/opp2_racecar/odom,/opp3_racecar/odom",
        "max_speed":8.0,"min_speed":1.0,"max_steering":0.42,
        "steer_gain":0.80,"steer_alpha":0.72,"car_width":0.30,
        "safety_margin":0.15,"disparity_threshold":0.50,"max_lidar_range":12.0,
        "fov_deg":90.0,"gap_tolerance":0.25,"lat_accel":7.0,"decel":9.5,
        "front_decel":8.5,"front_half_angle_deg":7.0,"stop_dist":0.40,
        "scan_timeout":0.5,"overtake_dist":5.0,"overtake_release_dist":2.0,
        "side_bias":0.22,"side_clearance":0.75,"target_laps":10,
        "stop_after_laps":True,"finish_line_half_width":2.0,
        "arm_distance":3.0,"min_lap_time":3.0
    }
    def __init__(self):
        super().__init__("integrated_controller")
        for k,v in self.DEFAULTS.items(): self.declare_parameter(k,v)
        self.P=lambda k:self.get_parameter(k).value
        self.last_scan=None; self.last_steer=0.0; self.ego=None
        self.opps={}; self.pass_side=0; self.origin=None; self.heading=(1.,0.)
        self.prev_s=0.; self.lap_start=None; self.armed=False; self.laps=[]; self.done=False
        self.create_subscription(LaserScan,self.P("scan_topic"),self.scan_cb,10)
        self.create_subscription(Odometry,self.P("odom_topic"),self.ego_cb,10)
        for topic in filter(None,(x.strip() for x in self.P("other_odom_topics").split(","))):
            self.create_subscription(Odometry,topic,lambda m,t=topic:self.opp_cb(m,t),10)
        self.pub=self.create_publisher(AckermannDriveStamped,self.P("drive_topic"),10)
        self.create_timer(.05,self.watchdog)
        self.get_logger().info("Integrated Task-1/Task-2 controller started: role="+self.P("role"))
    def opp_cb(self,msg,topic):
        p=msg.pose.pose.position
        self.opps[topic]=(p.x,p.y,yaw_of(msg.pose.pose.orientation),time.monotonic())
    def ego_cb(self,msg):
        p=msg.pose.pose.position; yaw=yaw_of(msg.pose.pose.orientation)
        speed=math.hypot(msg.twist.twist.linear.x,msg.twist.twist.linear.y)
        self.ego=(p.x,p.y,yaw,speed)
        if self.P("role")!="ego" or self.done:return
        st=msg.header.stamp; t=st.sec+st.nanosec*1e-9
        if t<=0:t=self.get_clock().now().nanoseconds*1e-9
        if self.origin is None:
            self.origin=(p.x,p.y); self.heading=(math.cos(yaw),math.sin(yaw)); return
        dx,dy=p.x-self.origin[0],p.y-self.origin[1]
        s=dx*self.heading[0]+dy*self.heading[1]; d=-dx*self.heading[1]+dy*self.heading[0]
        if self.lap_start is None:
            if speed>.3:self.lap_start=t
            self.prev_s=s; return
        if math.hypot(dx,dy)>self.P("arm_distance"):self.armed=True
        if self.armed and self.prev_s<0<=s and abs(d)<self.P("finish_line_half_width") and t-self.lap_start>self.P("min_lap_time"):
            self.laps.append(t-self.lap_start); self.get_logger().info(f"Lap {len(self.laps)}/{self.P('target_laps')}: {self.laps[-1]:.3f}s")
            self.lap_start=t; self.armed=False
            if len(self.laps)>=self.P("target_laps") and self.P("stop_after_laps"):
                self.done=True; self.drive(0,0); self.get_logger().info(f"Finished. Best lap {min(self.laps):.3f}s")
        self.prev_s=s
    def drive(self,v,steer):
        m=AckermannDriveStamped(); m.header.stamp=self.get_clock().now().to_msg()
        m.drive.speed=max(0.,float(v)); m.drive.steering_angle=float(steer); self.pub.publish(m)
    def watchdog(self):
        if self.done or self.last_scan is None or time.monotonic()-self.last_scan>self.P("scan_timeout"):self.drive(0,0)
    def scan_cb(self,scan):
        self.last_scan=time.monotonic()
        if self.done:self.drive(0,0);return
        n=len(scan.ranges); inc=scan.angle_increment
        if n<10 or inc<=0:self.drive(0,0);return
        maxr=self.P("max_lidar_range")
        r=np.asarray(scan.ranges,dtype=float); r=np.where(np.isfinite(r),r,maxr); r=np.clip(r,0,maxr)
        angles=scan.angle_min+np.arange(n)*inc
        ids=np.where(np.abs(angles)<=math.radians(self.P("fov_deg")))[0]
        if len(ids)<5:self.drive(0,0);return
        i0,i1=int(ids[0]),int(ids[-1]); proc=r.copy()
        half=self.P("car_width")/2+self.P("safety_margin")
        for k in np.where(np.abs(np.diff(r[i0:i1+1]))>self.P("disparity_threshold"))[0]:
            i=i0+int(k); near=min(r[i],r[i+1])
            count=int(math.ceil(math.atan2(half,max(near,.05))/inc))
            if r[i]<r[i+1]:
                for j in range(i+1,min(i1+1,i+1+count)):proc[j]=min(proc[j],near)
            else:
                for j in range(max(i0,i-count+1),i+1):proc[j]=min(proc[j],near)
        raw=proc[i0:i1+1]
        seg=np.convolve(np.pad(raw,2,mode="edge"),np.ones(5)/5,mode="valid")
        a=int(np.argmax(seg)); good=seg>=seg[a]-self.P("gap_tolerance")
        lo=hi=a
        while lo>0 and good[lo-1]:lo-=1
        while hi<len(seg)-1 and good[hi+1]:hi+=1
        target=(lo+hi)//2; angle=float(angles[i0+target]); free=float(seg[target])
        # Overtake behavior: detect closest opponent in ego-local coordinates,
        # bias toward a side with LiDAR clearance, and keep offset until passed.
        bias=0.
        if self.P("role")=="ego" and self.ego:
            ex,ey,eyaw,_=self.ego; c,s=math.cos(eyaw),math.sin(eyaw); now=time.monotonic()
            ahead=[]
            for topic,(ox,oy,_,stamp) in self.opps.items():
                if now-stamp>1.:continue
                dx,dy=ox-ex,oy-ey; f=dx*c+dy*s; lat=-dx*s+dy*c
                if .3<f<self.P("overtake_dist") and abs(lat)<1.5:ahead.append((f,topic))
            left=np.where((angles>=math.radians(15))&(angles<=math.radians(50)))[0]
            right=np.where((angles<=math.radians(-15))&(angles>=math.radians(-50)))[0]
            lc=float(np.min(r[left])) if len(left) else 0.
            rc=float(np.min(r[right])) if len(right) else 0.
            clear=self.P("side_clearance")
            if ahead:
                if self.pass_side==0:
                    if lc>rc and lc>clear:self.pass_side=-1
                    elif rc>clear:self.pass_side=1
                    elif lc>clear:self.pass_side=-1
                if self.pass_side==-1 and lc<=clear:self.pass_side=1 if rc>clear else 0
                if self.pass_side==1 and rc<=clear:self.pass_side=-1 if lc>clear else 0
                bias=self.pass_side*self.P("side_bias")
            elif self.pass_side:
                if all((now-stamp>1.) or ((ox-ex)*c+(oy-ey)*s < -self.P("overtake_release_dist"))
                       for ox,oy,_,stamp in self.opps.values()):
                    self.pass_side=0
            angle+=bias
        ms=self.P("max_steering"); rawsteer=max(-ms,min(ms,self.P("steer_gain")*angle))
        steer=self.P("steer_alpha")*rawsteer+(1-self.P("steer_alpha"))*self.last_steer; self.last_steer=steer
        curvature=2*abs(math.sin(angle))/max(free,.5)
        vlat=math.sqrt(self.P("lat_accel")/max(curvature,1e-3))
        vbrake=math.sqrt(max(0.,2*self.P("decel")*max(0.,free-self.P("stop_dist"))))
        fids=np.where(np.abs(angles)<=math.radians(self.P("front_half_angle_deg")))[0]
        front=float(np.min(r[fids])) if len(fids) else free
        vf=math.sqrt(max(0.,2*self.P("front_decel")*max(0.,front-self.P("stop_dist"))))
        speed=min(self.P("max_speed"),vlat,vbrake,vf)
        if min(vlat,vbrake,vf)>=self.P("min_speed"):speed=max(speed,self.P("min_speed"))
        self.drive(speed,steer)

def main(args=None):
    rclpy.init(args=args); node=IntegratedController()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        node.drive(0,0); node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
if __name__=="__main__":main()
