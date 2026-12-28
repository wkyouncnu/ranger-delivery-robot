#!/usr/bin/env python3
"""목적지를 보내고 정답과 비교해 기록한다: run_scenario.py <scene.json> <출력 폴더> [제한 시간 s] [record]
result.json: 도착 여부, 충돌, 보행자 최소 거리, 위치 추정 오차 / log.npz: 시간별 기록"""
import json, math, os, sys, numpy as np, rclpy
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from make_scenario import pos, car_y, car_pose
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import CollisionMonitorState
from lifecycle_msgs.srv import GetState
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray
SC = json.load(open(sys.argv[1], encoding='utf-8')); OUT = sys.argv[2]; LIM = float(sys.argv[3]) if len(sys.argv) > 3 else 240.; REC = len(sys.argv) > 4; os.makedirs(OUT, exist_ok=True)
RT = SC.get('route'); GOAL = SC.get('goal', [46., 31., math.pi/2]); F, B, H = .394, .394, .263; PR = .25     # 로봇 외곽(반길이·반폭)과 보행자 반지름
yaw = lambda q: math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)); st = lambda h: h.stamp.sec+h.stamp.nanosec*1e-9
def rect(px, py, x, y, a):   # 로봇 외곽에서 점까지 거리(안이면 0)와 로봇 기준 좌표
    c, s = math.cos(a), math.sin(a); u, v = c*(px-x)+s*(py-y), -s*(px-x)+c*(py-y); return math.hypot(max(0, u-F, -B-u), max(0, abs(v)-H)), u, v
class E(Node):
    def __init__(s):
        super().__init__('run_scenario', parameter_overrides=[Parameter('use_sim_time', value=True)]); s.g = None; s.gt = []; s.est = {k: [] for k in ('localization', 'odom', 'gnss_xy', 'wheel_odom', 'ekf_gnss')}; s.log = []; s.state = 'init'; s.res = None; s.cm = 0; s.stops = 0; s.gap = 0; s.cmd = 0.; s.ready = False; s.nf = 0; s.frames = []; s.plan = 0; s.end = None; s.rec = 0; s.sc = None; s.wait = 0; s.create_subscription(String, '/crosswalk_state', lambda m: setattr(s, 'wait', s.wait+(m.data == 'wait')), 5); s.create_subscription(LaserScan, '/scan_fused', lambda m: setattr(s, 'sc', m), 5)
        s.create_subscription(Odometry, '/ground_truth', s.on_g, 50); [s.create_subscription(Odometry, '/'+k, lambda m, k=k: s.est[k].append((st(m.header), m.pose.pose.position.x, m.pose.pose.position.y, yaw(m.pose.pose.orientation))), 20) for k in s.est]
        s.create_subscription(CollisionMonitorState, '/collision_monitor_state', s.on_cm, 10); s.create_subscription(Twist, '/cmd_vel', lambda m: setattr(s, 'cmd', m.linear.x), 10); s.create_subscription(Path, '/plan', lambda m: setattr(s, 'plan', s.plan+1), 5)
        s.ac = ActionClient(s, NavigateToPose, '/navigate_to_pose'); s.gs = s.create_client(GetState, '/bt_navigator/get_state'); s.mk = s.create_publisher(MarkerArray, '/people_truth', 2); s.create_timer(.1, s.step)
        if REC: s.fh = open(f'{OUT}/chase.rgb', 'wb'); s.create_subscription(Image, '/chase', s.img, 5)
    def on_cm(s, m):
        if m.action_type == 1 and s.cm != 1:
            s.stops += 1
            if s.sc is not None:
                r = np.array(s.sc.ranges); a = s.sc.angle_min+np.arange(len(r))*s.sc.angle_increment; x, y = r*np.cos(a), r*np.sin(a); q = np.isfinite(r) & (np.abs(y) < .30) & (np.abs(x) < .95); s.gap += not q.any(); print(f'stop t={s.now():.1f} v={s.cmd:.2f} pts={[(round(float(u), 2), round(float(v), 2)) for u, v in zip(x[q], y[q])][:8]}', flush=True)
        s.cm = m.action_type
    def img(s, m): s.frames.append(st(m.header)); s.fh.write(bytes(m.data))
    def now(s): return s.get_clock().now().nanoseconds*1e-9
    def on_g(s, m):
        t = st(m.header); p = m.pose.pose; s.g = (t, p.position.x, p.position.y, yaw(p.orientation), m.twist.twist.linear.x, m.twist.twist.linear.y)
        if len(s.gt) == 0 or t-s.gt[-1][0] > .019: s.gt.append(s.g)
    def step(s):
        t = s.now()
        if s.g is None: return
        P = [pos(w, t) for w in SC['people']]; ma = MarkerArray()
        for i, (x, y) in enumerate(P):
            k = Marker(); k.header.frame_id = 'map'; k.ns = 'p'; k.id = i; k.type = 3; k.pose.position.x, k.pose.position.y, k.pose.position.z = float(x), float(y), .85; k.pose.orientation.w = 1.; k.scale.x = k.scale.y = .5; k.scale.z = 1.7; k.color.r, k.color.g, k.color.b, k.color.a = 1., .45, .1, .55; ma.markers.append(k)
        s.mk.publish(ma); g = s.g; dp = [rect(x, y, *g[1:4]) for x, y in P]; d = [q[0]-PR for q in dp]; j = int(np.argmin(d)) if d else -1
        bx = [min(rect(b[0]+u*b[2]/2, b[1]+v*b[3]/2, *g[1:4])[0] for u in np.linspace(-1, 1, 7) for v in np.linspace(-1, 1, 7)) for b in SC['boxes']]
        cd = [min(rect(c[0]+u*.875, car_y(c, t)+v*2.15, *g[1:4])[0] for u in np.linspace(-1, 1, 5) for v in np.linspace(-1, 1, 9)) for c in SC.get('cars', [])]
        for w in SC.get('vehicles', []):
            vx, vy, va = car_pose(w, t); ca, sa = math.cos(va), math.sin(va)
            if w[0][0] <= t <= w[-1][0] and math.hypot(vx-g[1], vy-g[2]) < 40: cd.append(min(rect(vx+ca*u*2.15-sa*v*.875, vy+sa*u*2.15+ca*v*.875, *g[1:4])[0] for u in np.linspace(-1, 1, 9) for v in np.linspace(-1, 1, 5)))
        s.log.append((t, *g[1:4], math.hypot(g[4], g[5]), s.cmd, d[j] if d else 99, dp[j][1] if d else 0, dp[j][2] if d else 0, min(bx) if bx else 99, s.cm, min(cd) if cd else 99))
        if s.state == 'init' and t > 12:
            if not s.ready and s.gs.service_is_ready() and int(t*10) % 5 == 0: s.gs.call_async(GetState.Request()).add_done_callback(lambda f: setattr(s, 'ready', s.ready or f.result().current_state.id == 3))
            if t >= SC['t0'] and s.ready and s.ac.server_is_ready():
                s.state = 'go'; s.tgo = t; s.k = -1; s.send(0 if RT else None); print(f'goal sent t={t:.1f}', flush=True)
            elif t > 90: s.finish('준비 실패')
        if s.state == 'go' and RT and s.end is None and s.k < len(RT)-1:
            j0 = max(0, s.k-60); i = j0+int(np.argmin([math.hypot(p[0]-g[1], p[1]-g[2]) for p in RT[j0:s.k+1]]))
            if s.k-i < 22: s.send(i)
        if s.state == 'go' and t-s.tgo > LIM: s.finish('시간 초과')
        if int(t*10) % 100 == 0: print(f't={t:.0f} x={g[1]:.1f} y={g[2]:.1f} v={math.hypot(g[4], g[5]):.2f} near={d[j] if d else 99:.2f} cm={s.cm}', flush=True)
        if s.end and t > s.end+2.: s.state = 'over'
    def send(s, i):          # i: 지금 있는 경로 번호. 40 m 앞을 다음 목표로 (짧은 코스는 끝점 하나)
        if i is None: p, last = GOAL, True
        else: s.k = min(len(RT)-1, i+40); s.k = len(RT)-1 if len(RT)-1-s.k < 12 else s.k; last = s.k == len(RT)-1; p = RT[s.k]
        q = NavigateToPose.Goal(); q.pose.header.frame_id = 'map'; o = q.pose.pose; o.position.x, o.position.y = map(float, p[:2]); o.orientation.z, o.orientation.w = math.sin(p[2]/2), math.cos(p[2]/2); s.ac.send_goal_async(q).add_done_callback(lambda f: s.acc(f, last, s.k if RT else 0))
    def acc(s, f, last, k):
        h = f.result()
        if not h.accepted: return s.finish('목표 거부')
        h.get_result_async().add_done_callback(lambda r: (last or k == s.k) and s.finish({4: '도착', 5: '취소', 6: '실패'}.get(r.result().status, '?')))
    def finish(s, r):
        if s.end is None: s.res = r; s.end = s.now(); print('finish', r, flush=True)
rclpy.init(); n = E()
while rclpy.ok() and n.state != 'over': rclpy.spin_once(n, timeout_sec=.5)
L = np.array(n.log); G = np.array(n.gt); t0 = getattr(n, 'tgo', 0); K = L[(L[:, 0] >= t0) & (L[:, 0] <= n.end)] if len(L) else L; mv = K[:, 4] > .05; e = {}
for k, v in n.est.items():
    if 'start' in SC and k in ('odom', 'wheel_odom', 'ekf_gnss'): continue      # 시작 자세가 달라 바로 비교할 수 없음
    if len(v) < 5: continue
    v = np.array(v); v = v[(v[:, 0] >= t0) & (v[:, 0] <= n.end) & (v[:, 0] < G[-1, 0])]
    if len(v) < 5: continue
    x, y = np.interp(v[:, 0], G[:, 0], G[:, 1]), np.interp(v[:, 0], G[:, 0], G[:, 2]); a = np.interp(v[:, 0], G[:, 0], np.unwrap(G[:, 3])); d = np.hypot(v[:, 1]-x, v[:, 2]-y); da = np.abs(np.degrees(np.angle(np.exp(1j*(v[:, 3]-a))))); e[k] = dict(mean=round(float(d.mean()), 3), p95=round(float(np.percentile(d, 95)), 3), max=round(float(d.max()), 3), end=round(float(d[-1]), 3), yaw_mean=round(float(da.mean()), 2)); np.save(f'{OUT}/{k}.npy', np.c_[v, x, y, a])
import cv2, yaml
from ament_index_python.packages import get_package_share_directory as share
md = f"{share('ranger_delivery_nav')}/maps/{'route_cnu' if 'start' in SC else 'route_campus'}"; RD = cv2.imread(f'{md}/road.png', 0)[::-1]; RY = yaml.safe_load(open(f'{md}/walkway.yaml')); off = np.zeros(len(K), bool)      # 차체 네 모서리가 차도에 들어간 거리
for u, v in ((F, H), (F, -H), (-B, H), (-B, -H)): qx, qy = K[:, 1]+u*np.cos(K[:, 3])-v*np.sin(K[:, 3]), K[:, 2]+u*np.sin(K[:, 3])+v*np.cos(K[:, 3]); off |= RD[np.clip(((qy-RY['origin'][1])/.1).astype(int), 0, RD.shape[0]-1), np.clip(((qx-RY['origin'][0])/.1).astype(int), 0, RD.shape[1]-1)] > 0
road_m = float((np.r_[0, np.hypot(np.diff(K[:, 1]), np.diff(K[:, 2]))]*off).sum())
ped, bx = K[:, 6], K[:, 9]; front = K[:, 7] > 0; r = dict(scenario=SC['name'], title=SC['title'], seed=SC['seed'], result=n.res, time=round(float(n.end-t0), 1), distance=round(float(np.hypot(np.diff(K[:, 1]), np.diff(K[:, 2])).sum()), 1), goal_error=round(math.hypot(K[-1, 1]-GOAL[0], K[-1, 2]-GOAL[1]), 3),
    ped_min=round(float(ped.min()), 3), ped_min_moving=round(float(ped[mv].min()), 3) if mv.any() else None, hit_person=bool((ped <= 0).any()), hit_person_moving=bool(((ped <= 0) & mv).any()), box_min=round(float(bx.min()), 3), hit_box=bool((bx <= 0).any()), waits=n.wait, stops_obstacle=n.stops-n.gap, stops_data_gap=n.gap, road_m=round(road_m, 2), car_min=round(float(K[:, 11].min()), 2), hit_car=bool((K[:, 11] <= 0).any()), error=e)
r['ok'] = r['result'] == '도착' and not r['hit_person_moving'] and not r['hit_box'] and not r['hit_car'] and r['road_m'] < .1; json.dump(r, open(f'{OUT}/result.json', 'w'), ensure_ascii=False, indent=1); np.savez(f'{OUT}/log.npz', log=L, gt=G)
if REC: np.save(f'{OUT}/chase_t.npy', np.array(n.frames))
print('DONE', json.dumps(r, ensure_ascii=False), flush=True)
