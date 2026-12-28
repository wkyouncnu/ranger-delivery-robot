#!/usr/bin/env python3
"""지도 제작 주행: 사람이 조종기로 한 바퀴 도는 것을 대신한다. 정답 위치로 점을 따라가며 점군을 모아 지도를 저장한다.
drive_route.py <출력 폴더> [route.json]  ->  cloud.pcd, track.npy(시각, 정답 xyθ, 추정 xyθ)"""
import math, os, sys, numpy as np, rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
import json
OUT = sys.argv[1]; os.makedirs(OUT, exist_ok=True); PITCH = .2618
WP = [(4, 0), (44.6, 0), (46, 1.6), (46, 29), (44, 31.2), (42.5, 30.2), (43.5, 28.9), (45.4, 27), (46, 24), (46, -12.5), (44.5, -14), (15.5, -14), (14, -12.5), (14, -1.5), (12.5, 0), (0, 0)]
S = (0., 0., 0.)      # 시작 자세 (지도 좌표). 추정값을 지도 좌표로 옮길 때 쓴다
if len(sys.argv) > 2: J = json.load(open(sys.argv[2], encoding='utf-8')); R = np.array(J['route']); WP = [tuple(p) for p in R[2::1, :2]]; S = (*R[0, :2], math.atan2(*(R[3, :2]-R[0, :2])[::-1]))
yaw = lambda q: math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
class D(Node):
    def __init__(s):
        super().__init__('drive_route', parameter_overrides=[Parameter('use_sim_time', value=True)]); s.g = s.e = None; s.z = 0.; s.create_subscription(Odometry, '/odom3d', lambda m: setattr(s, 'z', m.pose.pose.position.z), 20); s.i = 0; s.tr = []; s.buf = []; s.keys = np.zeros(0, 'i8'); s.pts = np.zeros((0, 3), 'f4'); s.n = 0; s.done = False; s.last = 0
        s.p = s.create_publisher(Twist, '/cmd_vel', 5); s.create_subscription(Odometry, '/ground_truth', lambda m: setattr(s, 'g', m), 20); s.create_subscription(Odometry, '/odom', s.od, 20); s.create_subscription(PointCloud2, '/cloud_registered', s.pc, 20); s.create_timer(.05, s.step)
    def od(s, m):
        if s.g is None: return
        a, b = s.g.pose.pose, m.pose.pose; t = m.header.stamp.sec+m.header.stamp.nanosec*1e-9; s.tr.append((t, s.g.header.stamp.sec+s.g.header.stamp.nanosec*1e-9, a.position.x, a.position.y, yaw(a.orientation), b.position.x, b.position.y, yaw(b.orientation), a.position.z, s.z)); s.e = m
    def pc(s, m):
        s.n += 1
        if s.n < 15 or s.n % 2: return
        o = {f.name: f.offset for f in m.fields}; a = np.frombuffer(m.data, 'u1').reshape(-1, m.point_step); v = np.stack([a[:, o[k]:o[k]+4].copy().view('<f4')[:, 0] for k in 'xyz'], 1); s.buf.append(v[np.hypot(v[:, 0], v[:, 1]) < 1e4])
        if len(s.buf) >= 100: s.merge()
    def merge(s):       # 0.1 m 칸마다 점 하나만 남긴다
        if not s.buf: return
        v = np.concatenate([s.pts]+s.buf); s.buf = []; q = np.floor(v/.1).astype('i8')+(1 << 20); k = (q[:, 0] << 42) | (q[:, 1] << 21) | q[:, 2]; s.pts = v[np.unique(k, return_index=True)[1]]
    def step(s):
        if s.g is None or s.e is None: return
        p = s.g.pose.pose; x, y, a = p.position.x, p.position.y, yaw(p.orientation); m = Twist(); now = s.get_clock().now().nanoseconds*1e-9
        if now-s.last > 10: s.last = now; print(f't={now:.0f} wp={s.i} x={x:.1f} y={y:.1f}', flush=True)
        if now < 6: s.p.publish(m); return
        while s.i < len(WP) and math.hypot(WP[s.i][0]-x, WP[s.i][1]-y) < (1.0 if len(sys.argv) < 3 else 2.0): s.i += 1
        if s.i >= len(WP): s.p.publish(m); s.done = True; return
        e = math.remainder(math.atan2(WP[s.i][1]-y, WP[s.i][0]-x)-a, 2*math.pi); m.linear.x = 1.0*max(.35, math.cos(e)) if abs(e) < 1.2 else .3; m.angular.z = max(-.8, min(.8, 1.6*e)); m.angular.z = max(-m.linear.x/.9, min(m.linear.x/.9, m.angular.z)); s.p.publish(m)
rclpy.init(); n = D()
while rclpy.ok() and not n.done: rclpy.spin_once(n, timeout_sec=.5)
n.merge(); C = n.pts; tr = np.array(n.tr); c, k = math.cos(S[2]), math.sin(S[2]); tr[:, 5], tr[:, 6], tr[:, 7] = S[0]+c*tr[:, 5]-k*tr[:, 6], S[1]+k*tr[:, 5]+c*tr[:, 6], tr[:, 7]+S[2]; np.save(f'{OUT}/track.npy', tr)
# camera_init(기울어진 IMU 시작 자세) -> 지도 좌표. odom_bridge 와 같은 고정 변환
from tf2_ros import Buffer, TransformListener
b = Buffer(); TransformListener(b, n); 
for _ in range(200):
    rclpy.spin_once(n, timeout_sec=.05)
    if b.can_transform('odom', 'camera_init', rclpy.time.Time()): break
t = b.lookup_transform('odom', 'camera_init', rclpy.time.Time()).transform; q = t.rotation; x, y, z, w = q.x, q.y, q.z, q.w
M = np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)], [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]]); C = (C@M.T+np.array([t.translation.x, t.translation.y, t.translation.z])); C = np.stack([S[0]+c*C[:, 0]-k*C[:, 1], S[1]+k*C[:, 0]+c*C[:, 1], C[:, 2]], 1).astype('<f4')
with open(f'{OUT}/cloud.pcd', 'wb') as f: f.write(f'# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH {len(C)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(C)}\nDATA binary\n'.encode()+C.tobytes())
print('DONE', len(C), 'points', len(n.tr), 'poses', flush=True)
