#!/usr/bin/env python3
"""움직이는 물체 추적과 만남 지점 예측 (라이다만 사용, 사람인지 구별하지 않음)
/scan_fused -> 군집 -> 등속 칼만 필터 추적 -> 로봇이 지금 경로로 갈 때 가장 가까워질 시각의 위치를 비용 지도에 표시
출력: /predicted_people (PointCloud2, map), /predicted_clear (비용 지도 지우기용 빈 스캔), /tracks (화면 표시), /perception/people (PoseArray: 위치와 방향)"""
import math, cv2, numpy as np, rclpy, yaml, os
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import Pose, PoseArray
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import LaserScan, PointCloud2, PointField
from std_msgs.msg import Float32
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import Buffer, TransformListener
class Track:
    n = 0
    def __init__(s, p, t): Track.n += 1; s.id = Track.n; s.x = np.r_[p, 0., 0.]; s.P = np.diag([.05, .05, 1.5, 1.5]); s.t = t; s.p0 = np.array(p); s.hit = 1; s.miss = 0
    def predict(s, t): d = t-s.t; F = np.eye(4); F[0, 2] = F[1, 3] = d; q = .6; s.x = F@s.x; s.P = F@s.P@F.T+q*np.diag([d**3/3, d**3/3, d, d])+1e-6*np.eye(4); s.t = t
    def update(s, z): S = s.P[:2, :2]+np.eye(2)*.01; K = s.P[:, :2]@np.linalg.inv(S); s.x = s.x+K@(z-s.x[:2]); s.P = s.P-K@s.P[:2]; s.hit += 1; s.miss = 0
    def moving(s): return s.hit >= 6 and np.hypot(*s.x[2:]) > .3 and np.hypot(*(s.x[:2]-s.p0)) > .45
class M(Node):
    def __init__(s):
        super().__init__('motion_predictor'); g = lambda n, v: s.declare_parameter(n, v).value
        s.on = g('enabled', True); s.H = g('horizon', 6.); s.near = g('conflict_distance', 2.2); s.rad = g('personal_radius', .45); s.v = g('robot_speed', .95); d = g('map_dir', '')
        s.static = None
        if d and os.path.exists(f'{d}/static.pgm'): y = yaml.safe_load(open(f'{d}/walkway.yaml')); s.R = y['resolution']; s.O = y['origin']; st = cv2.imread(f'{d}/static.pgm', 0)[::-1]; s.static = cv2.dilate((st < 100).astype('u1'), np.ones((7, 7), 'u1'))      # 사전 지도가 있을 때만: 알려진 고정물 주변 0.3 m 제외
        s.b = Buffer(); s.l = TransformListener(s.b, s); s.T = []; s.path = None; s.sp = 0.; s.create_subscription(Odometry, '/odom', lambda m: setattr(s, 'sp', .8*s.sp+.2*m.twist.twist.linear.x), 5); s.create_subscription(LaserScan, '/scan_fused', s.scan, 5); s.create_subscription(Path, '/plan', lambda m: setattr(s, 'path', np.array([(p.pose.position.x, p.pose.position.y) for p in m.poses])), 2)
        s.pc = s.create_publisher(PointCloud2, '/predicted_people', 5); s.cl = s.create_publisher(LaserScan, '/predicted_clear', 5); s.mk = s.create_publisher(MarkerArray, '/tracks', 5); s.ys = s.create_publisher(Float32, '/yield_speed', 5); s.pa = s.create_publisher(PoseArray, '/perception/people', 5)
    def yield_speed(s, mv, r0):
        """가로지르는 사람과 시간·장소가 겹치면 속도를 낮춘다. 앞으로 5초 동안 차체와 0.65 m 이상 떨어지는 가장 빠른 속도를 고른다"""
        if s.path is None or len(s.path) < 3: return 1.
        i0 = int(np.argmin(np.hypot(*(s.path-r0).T))); w = s.path[i0:]
        if len(w) < 3: return 1.
        L = np.r_[0, np.cumsum(np.hypot(*np.diff(w, axis=0).T))]; g = np.gradient(w, axis=0); h = np.unwrap(np.arctan2(g[:, 1], g[:, 0])); t = np.arange(0, 5.01, .2); C = []
        for x in mv:
            v = x.x[2:]; a = abs(math.remainder(math.atan2(v[1], v[0])-h[min(len(h)-1, 10)], 2*math.pi))
            if math.radians(35) < a < math.radians(145) and np.hypot(*(x.x[:2]-r0)) < 9: C.append(x)
        if not C: return 1.
        best = (0., -1.)
        for sp in (1., .8, .6, .4, .2, 0.):
            q = s.sp+(sp-s.sp)*np.minimum(1, t/.6); l = np.r_[0, np.cumsum((q[1:]+q[:-1])/2*.2)]; rx, ry, rh = np.interp(l, L, w[:, 0]), np.interp(l, L, w[:, 1]), np.interp(l, L, h); m = 9.
            for x in C: dx, dy = x.x[0]+t*x.x[2]-rx, x.x[1]+t*x.x[3]-ry; u, v = np.cos(rh)*dx+np.sin(rh)*dy, -np.sin(rh)*dx+np.cos(rh)*dy; m = min(m, float(np.hypot(np.maximum(0, np.abs(u)-.40), np.maximum(0, np.abs(v)-.27)).min()))
            if m >= .65: return sp
            if m > best[1]+.05: best = (sp, m)
        return best[0]
    def known(s, P): ij = ((P-np.array(s.O[:2]))/s.R).astype(int); ok = (ij[:, 0] >= 0) & (ij[:, 1] >= 0) & (ij[:, 0] < s.static.shape[1]) & (ij[:, 1] < s.static.shape[0]); ok[ok] = s.static[ij[ok, 1], ij[ok, 0]] == 0; return P[ok]
    def scan(s, m):
        try: q = s.b.lookup_transform('map', 'base_footprint', Time.from_msg(m.header.stamp)).transform
        except Exception:
            try: q = s.b.lookup_transform('map', 'base_footprint', Time()).transform
            except Exception: return
        a = 2*math.atan2(q.rotation.z, q.rotation.w); c, k = math.cos(a), math.sin(a); r0 = np.array((q.translation.x, q.translation.y)); t = m.header.stamp.sec+m.header.stamp.nanosec*1e-9
        r = np.array(m.ranges); i = np.flatnonzero(np.isfinite(r)); th = m.angle_min+i*m.angle_increment; u, v = r[i]*np.cos(th), r[i]*np.sin(th); P = np.stack([r0[0]+c*u-k*v, r0[1]+k*u+c*v], 1)
        if s.static is not None: P = s.known(P)
        C = []
        if len(P):
            cut = np.flatnonzero(np.hypot(*np.diff(P, axis=0).T) > .40)+1; G = np.split(P, cut)
            if len(G) > 1 and np.hypot(*(G[0][0]-G[-1][-1])) < .4: G[0] = np.r_[G[-1], G[0]]; G.pop()
            C = [(g.min(0)+g.max(0))/2 for g in G if len(g) >= 2 and np.hypot(*(g.max(0)-g.min(0))) < 1.5]
        for x in s.T: x.predict(t)
        used = set()
        for x in sorted(s.T, key=lambda x: -x.hit):
            d = [np.hypot(*(z-x.x[:2])) if j not in used else 9. for j, z in enumerate(C)]; j = int(np.argmin(d)) if d else -1
            if j >= 0 and d[j] < .7: x.update(C[j]); used.add(j)
            else: x.miss += 1
        s.T = [x for x in s.T if x.miss < 8]+[Track(z, t) for j, z in enumerate(C) if j not in used]
        mv = [x for x in s.T if x.moving()]; pts = []; ma = MarkerArray(); dl = Marker(); dl.action = 3; ma.markers.append(dl); pa = PoseArray(); pa.header.frame_id = 'map'; pa.header.stamp = m.header.stamp
        tau = np.arange(0, s.H+.01, .2); rob = np.repeat(r0[None], len(tau), 0); spd = float(np.clip(s.sp, .4, s.v))
        if s.path is not None and len(s.path) > 2:
            i0 = int(np.argmin(np.hypot(*(s.path-r0).T))); w = s.path[i0:]
            if len(w) > 1: L = np.r_[0, np.cumsum(np.hypot(*np.diff(w, axis=0).T))]; rob = np.stack([np.interp(tau*spd, L, w[:, 0]), np.interp(tau*spd, L, w[:, 1])], 1)
        ring = [(rr*math.cos(b), rr*math.sin(b)) for rr in (0., s.rad*.33, s.rad*.67, s.rad) for b in np.linspace(0, 2*math.pi, 1 if rr == 0 else 14, endpoint=False)]
        for x in mv:
            vel = x.x[2:]; f = x.x[:2]+tau[:, None]*vel; d = np.hypot(*(f-rob).T); j = int(np.argmin(d)); hd = math.atan2(vel[1], vel[0]); use = [0] if np.hypot(*(x.x[:2]-r0)) < 6 else []
            if d[j] < s.near: use += [q for q in range(max(0, j-3), min(len(tau), j+4))]
            for q in use:
                for dx, dy in ring: pts.append((f[q, 0]+dx, f[q, 1]+dy))
            p = Pose(); p.position.x, p.position.y = map(float, x.x[:2]); p.orientation.z, p.orientation.w = math.sin(hd/2), math.cos(hd/2); pa.poses.append(p)
            e = Marker(); e.header.frame_id = 'map'; e.ns = 'move'; e.id = x.id; e.type = 0; e.pose = p; e.pose.position.z = 1.9; e.scale.x, e.scale.y, e.scale.z = float(max(.4, np.hypot(*vel)*1.2)), .16, .16; e.color.r, e.color.g, e.color.b, e.color.a = 1., .55, .1, 1.; ma.markers.append(e)
            if d[j] < s.near: h = Marker(); h.header.frame_id = 'map'; h.ns = 'meet'; h.id = x.id; h.type = 3; h.pose.position.x, h.pose.position.y, h.pose.position.z = float(f[j, 0]), float(f[j, 1]), .05; h.pose.orientation.w = 1.; h.scale.x = h.scale.y = 2*s.rad; h.scale.z = .06; h.color.r, h.color.g, h.color.b, h.color.a = 1., .25, .2, .75; ma.markers.append(h)
        if pts:           # 로봇 몸체 가까이는 표시하지 않는다 (가까운 물체는 실제 스캔이 맡는다)
            pts = np.array(pts); g = pts-r0; u, v = c*g[:, 0]+k*g[:, 1], -k*g[:, 0]+c*g[:, 1]; pts = pts[np.hypot(np.maximum(0, np.abs(u)-.40), np.maximum(0, np.abs(v)-.27)) > .20]
        o = PointCloud2(); o.header.frame_id = 'map'; o.header.stamp = m.header.stamp; o.height = 1; o.width = len(pts); o.fields = [PointField(name=n, offset=4*i, datatype=7, count=1) for i, n in enumerate('xyz')]; o.point_step = 12; o.row_step = 12*len(pts); o.is_dense = True
        o.data = (np.c_[pts, np.full(len(pts), .5)] if len(pts) else np.zeros((0, 3))).astype('<f4').tobytes()
        e = LaserScan(); e.header = m.header; e.angle_min, e.angle_max, e.angle_increment, e.range_min, e.range_max = m.angle_min, m.angle_max, m.angle_increment, .05, 14.; e.ranges = [float('inf')]*len(m.ranges)
        if s.on: s.pc.publish(o); s.cl.publish(e)
        s.mk.publish(ma); s.pa.publish(pa); s.ys.publish(Float32(data=float(s.yield_speed(mv, r0))))
if __name__ == '__main__':
    rclpy.init()
    try: rclpy.spin(M())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException): pass
