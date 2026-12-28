#!/usr/bin/env python3
"""비교용 위치 추정 입력을 만든다.
/wheel_odom : 바퀴 회전수와 조향각만으로 적분 (바퀴 지름 오차 1 %)
/gnss_xy    : GNSS를 지도 좌표로 바꾸고 단독 측위 수준의 오차를 더한다 (느리게 변하는 1.5 m + 흔들림 0.3 m, 가정값)"""
import math, numpy as np, rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, JointState, NavSatFix
L, W, R = .247, .193, .10
POS = {'fl': (L, W), 'fr': (L, -W), 'rl': (-L, W), 'rr': (-L, -W)}
class B(Node):
    def __init__(s):
        super().__init__('baselines'); s.rng = np.random.default_rng(s.declare_parameter('seed', 1).value); s.sig = s.declare_parameter('gnss_sigma', 1.5).value; s.wh = s.declare_parameter('gnss_white', .3).value; s.k = s.declare_parameter('wheel_scale', 1.01).value
        s.x = s.y = s.a = 0.; s.wz = 0.; s.t = None; s.org = None; s.b = s.rng.normal(0, s.sig, 2); s.tg = None
        s.po = s.create_publisher(Odometry, '/wheel_odom', 20); s.pg = s.create_publisher(Odometry, '/gnss_xy', 5)
        s.create_subscription(Imu, '/imu', lambda m: setattr(s, 'wz', m.angular_velocity.z), 50); s.create_subscription(JointState, '/joint_states', s.js, 50); s.create_subscription(NavSatFix, '/gnss', s.g, 5)
        s.o0 = (float(s.declare_parameter('lat0', 36.3665).value), float(s.declare_parameter('lon0', 127.3445).value)); s.a0 = float(s.declare_parameter('init_yaw', 0.).value); s.ant = (-.285, .215)
    def js(s, m):
        t = m.header.stamp.sec+m.header.stamp.nanosec*1e-9; q = dict(zip(m.name, zip(m.position, m.velocity)))
        if s.t is None or t-s.t < .02:
            s.t = t if s.t is None else s.t; return
        dt, s.t = t-s.t, t; A, b = [], []
        for k, (px, py) in POS.items():
            try: a, v = q[f'{k}_steering_joint'][0], q[f'{k}_wheel'][1]*R*s.k
            except KeyError: return
            A += [(1, 0, -py), (0, 1, px)]; b += [v*math.cos(a), v*math.sin(a)]
        vx, vy, _ = np.linalg.lstsq(np.array(A), np.array(b), rcond=None)[0]; s.a += s.wz*dt; s.x += (vx*math.cos(s.a)-vy*math.sin(s.a))*dt; s.y += (vx*math.sin(s.a)+vy*math.cos(s.a))*dt
        o = Odometry(); o.header.stamp = m.header.stamp; o.header.frame_id = 'odom'; o.child_frame_id = 'base_footprint'; p = o.pose.pose; p.position.x, p.position.y, p.orientation.z, p.orientation.w = s.x, s.y, math.sin(s.a/2), math.cos(s.a/2)
        o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.angular.z = float(vx), float(vy), s.wz; o.twist.covariance = [.0025 if i % 7 == 0 else 0. for i in range(36)]; s.po.publish(o)
    def g(s, m):
        t = m.header.stamp.sec+m.header.stamp.nanosec*1e-9; dt = .2 if s.tg is None else max(0, t-s.tg); s.tg = t; k = math.exp(-dt/60.); s.b = k*s.b+s.rng.normal(0, s.sig*math.sqrt(1-k*k), 2)
        e = 6378137*math.radians(m.longitude-s.o0[1])*math.cos(math.radians(s.o0[0]))/math.sqrt(1-.00669438*math.sin(math.radians(s.o0[0]))**2); n = 6378137*(1-.00669438)*math.radians(m.latitude-s.o0[0])/(1-.00669438*math.sin(math.radians(s.o0[0]))**2)**1.5
        c, d = math.cos(s.a+s.a0), math.sin(s.a+s.a0); w = s.rng.normal(0, s.wh, 2); o = Odometry(); o.header.stamp = m.header.stamp; o.header.frame_id = 'map'; o.child_frame_id = 'base_footprint'
        o.pose.pose.position.x = e-(c*s.ant[0]-d*s.ant[1])+s.b[0]+w[0]; o.pose.pose.position.y = n-(d*s.ant[0]+c*s.ant[1])+s.b[1]+w[1]; o.pose.pose.orientation.w = 1.; o.pose.covariance = [s.sig**2+s.wh**2 if i % 7 == 0 else 0. for i in range(36)]; s.pg.publish(o)
rclpy.init()
try: rclpy.spin(B())
except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException): pass
