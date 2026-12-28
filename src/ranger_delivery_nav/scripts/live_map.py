#!/usr/bin/env python3
"""달리면서 쌓은 3D 지도를 화면에 보낸다 (/map_points). 주행 판단에는 쓰지 않는다. 끝나면 save 폴더에 cloud.pcd 로 저장."""
import math, numpy as np, rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField
from tf2_ros import Buffer, TransformListener
class M(Node):
    def __init__(s):
        super().__init__('live_map'); s.out = s.declare_parameter('save', '').value; s.vx = .25; s.n = 0; s.buf = []; s.P = np.zeros((0, 3), 'f4'); s.K = np.zeros(0, 'i8'); s.C = np.zeros(0, 'i4'); s.b = Buffer(); s.l = TransformListener(s.b, s)
        s.pub = s.create_publisher(PointCloud2, '/map_points', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)); s.create_subscription(PointCloud2, '/cloud_registered', s.pc, 5); s.now = s.create_publisher(PointCloud2, '/lidar_now', 3); s.z = 0.; s.create_subscription(Odometry, '/odom3d', lambda o: setattr(s, 'z', o.pose.pose.position.z), 5); s.create_timer(2., s.show)
    def pc(s, m):
        s.n += 1
        if s.n < 15 or s.n % 2: return
        try: q = s.b.lookup_transform('map', 'camera_init', Time()).transform
        except Exception: return
        x, y, z, w = q.rotation.x, q.rotation.y, q.rotation.z, q.rotation.w; R = np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)], [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]]); o = {f.name: f.offset for f in m.fields}; a = np.frombuffer(m.data, 'u1').reshape(-1, m.point_step)
        v = np.stack([a[:, o[k]:o[k]+4].copy().view('<f4')[:, 0] for k in 'xyz'], 1)@R.T+np.array([q.translation.x, q.translation.y, q.translation.z]); s.buf.append(v.astype('f4')); s.now.publish(s.msg(np.c_[v[:, :2], v[:, 2]-s.z]))
    def show(s):
        if not s.buf: return
        v = np.concatenate(s.buf); s.buf = []; q = np.floor(v/s.vx).astype('i8')+(1 << 20); k = (q[:, 0] << 42) | (q[:, 1] << 21) | q[:, 2]; k, i, c = np.unique(k, return_index=True, return_counts=True); K = np.r_[s.K, k]; P = np.r_[s.P, v[i]]; C = np.r_[s.C, np.minimum(c, 1)]; s.K, j, r = np.unique(K, return_index=True, return_inverse=True); s.P = P[j]; s.C = np.bincount(r, C).astype('i4')
        p = s.P[s.C >= 2]          # 두 번 이상 본 자리만: 지나가는 차와 사람의 흔적을 줄인다
        if not len(p): return
        g = np.floor(p[:, :2]/2).astype('i8')+(1 << 20); g = (g[:, 0] << 21) | g[:, 1]; u, r = np.unique(g, return_inverse=True); lo = np.full(len(u), 1e9); np.minimum.at(lo, r, p[:, 2]); h = p[:, 2]-lo[r]; k = (h > .4) & (h < 16); p = np.c_[p[k, :2], h[k]]      # 바닥은 빼고, 언덕에서도 화면이 맞도록 땅 위 높이로 보여 준다
        s.pub.publish(s.msg(p))
    def msg(s, p):
        p = p.astype('<f4')
        m = PointCloud2(); m.header.frame_id = 'map'; m.height = 1; m.width = len(p); m.fields = [PointField(name=n, offset=4*i, datatype=7, count=1) for i, n in enumerate('xyz')]; m.point_step = 12; m.row_step = 12*len(p); m.is_dense = True; m.data = p.tobytes(); return m
rclpy.init(); n = M()
try: rclpy.spin(n)
except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException): pass
if n.out and len(n.P): C = n.P.astype('<f4'); open(f'{n.out}/cloud.pcd', 'wb').write(f'# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH {len(C)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(C)}\nDATA binary\n'.encode()+C.tobytes())
