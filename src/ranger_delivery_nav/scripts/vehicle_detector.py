#!/usr/bin/env python3
"""실시간 라이다로 움직이는 차 찾기. 도로 구역(공개 지도) 안에서 세로로 두꺼운 점 덩어리를 묶어 추적하고, 시속 6 km 넘게 움직이면 차로 본다.
출력: /perception/vehicles (String, JSON: [{x, y, vx, vy}]), /vehicle_markers"""
import json, math, os, sys, cv2, numpy as np, rclpy
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import Buffer, TransformListener
from motion_predictor import Track
class V(Node):
    def __init__(s):
        super().__init__('vehicle_detector'); j = json.load(open(s.declare_parameter('roads', '').value, encoding='utf-8')); s.x0, s.y0, s.y1, s.r = j['x0'], j['y0'], j['y1'], .5; s.m = np.zeros((int((j['y1']-j['y0'])/s.r), int((j['x1']-j['x0'])/s.r)), 'u1')
        for w, p in j['roads']: cv2.polylines(s.m, [np.round((np.array(p)-(s.x0, s.y0))/s.r).astype('i4')], False, 1, max(1, int((w+.5)/s.r)))
        s.T = []; s.q = []; s.b = Buffer(); s.l = TransformListener(s.b, s); s.p = s.create_publisher(String, '/perception/vehicles', 5); s.mk = s.create_publisher(MarkerArray, '/vehicle_markers', 5); s.create_subscription(PointCloud2, '/cloud_registered', s.pc, 5)
    def pc(s, m):
        try: q = s.b.lookup_transform('map', 'camera_init', Time()).transform; o = s.b.lookup_transform('map', 'base_footprint', Time()).transform.translation
        except Exception: return
        x, y, z, w = q.rotation.x, q.rotation.y, q.rotation.z, q.rotation.w; R = np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)], [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]]); f = {k.name: k.offset for k in m.fields}; a = np.frombuffer(m.data, 'u1').reshape(-1, m.point_step)
        v = np.stack([a[:, f[k]:f[k]+4].copy().view('<f4')[:, 0] for k in 'xyz'], 1)@R.T+np.array([q.translation.x, q.translation.y, q.translation.z]); d = np.hypot(v[:, 0]-o.x, v[:, 1]-o.y); v = v[(d > 1.5) & (d < 55)]; i, j = ((v[:, 1]-s.y0)/s.r).astype(int), ((v[:, 0]-s.x0)/s.r).astype(int); k = (i >= 0) & (j >= 0) & (i < s.m.shape[0]) & (j < s.m.shape[1]); k[k] = s.m[i[k], j[k]] > 0
        s.q.append(v[k]); s.q = s.q[-2:]; P = np.concatenate(s.q); t = m.header.stamp.sec+m.header.stamp.nanosec*1e-9; C = []
        if len(P):
            c = np.floor((P[:, :2]-(s.x0, s.y0))).astype(int); H, W = int(s.m.shape[0]*s.r)+2, int(s.m.shape[1]*s.r)+2; key = c[:, 1]*W+c[:, 0]; lo = np.full(H*W, 1e9); hi = np.full(H*W, -1e9); np.minimum.at(lo, key, P[:, 2]); np.maximum.at(hi, key, P[:, 2]); g = ((hi-lo > .40) & (hi-lo < 4)).astype('u1').reshape(H, W); n, lab = cv2.connectedComponents(cv2.dilate(g, np.ones((3, 3), 'u1'))); L = lab.ravel()[key]*(g.ravel()[key])
            for q_ in range(1, n):
                e = P[L == q_]
                if len(e) >= 4 and np.hypot(*np.ptp(e[:, :2], 0)) < 7.5: C.append((e[:, :2].min(0)+e[:, :2].max(0))/2)
        for x in s.T: x.predict(t)
        used = set()
        for x in sorted(s.T, key=lambda x: -x.hit):
            d = [np.hypot(*(c-x.x[:2])) if j not in used else 99. for j, c in enumerate(C)]; j = int(np.argmin(d)) if d else -1
            if j >= 0 and d[j] < 2.6: x.update(C[j]); used.add(j)
            else: x.miss += 1
        s.T = [x for x in s.T if x.miss < 10]+[Track(c, t) for j, c in enumerate(C) if j not in used]; mv = [x for x in s.T if x.hit >= 5 and np.hypot(*x.x[2:]) > 1.7 and np.hypot(*(x.x[:2]-x.p0)) > 1.8]
        s.p.publish(String(data=json.dumps([dict(x=round(float(x.x[0]), 2), y=round(float(x.x[1]), 2), vx=round(float(x.x[2]), 2), vy=round(float(x.x[3]), 2)) for x in mv]))); ma = MarkerArray(); e = Marker(); e.action = 3; ma.markers.append(e)
        for x in mv:
            e = Marker(); e.header.frame_id = 'map'; e.ns = 'car'; e.id = x.id; e.type = 1; h = math.atan2(x.x[3], x.x[2]); e.pose.position.x, e.pose.position.y, e.pose.position.z = float(x.x[0]), float(x.x[1]), .8; e.pose.orientation.z, e.pose.orientation.w = math.sin(h/2), math.cos(h/2); e.scale.x, e.scale.y, e.scale.z = 4.4, 1.9, 1.5; e.color.r, e.color.g, e.color.b, e.color.a = 1., .82, .1, .8; ma.markers.append(e)
        s.mk.publish(ma)
if __name__ == '__main__':
    rclpy.init()
    try: rclpy.spin(V())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException): pass
