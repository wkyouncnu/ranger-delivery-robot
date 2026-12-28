#!/usr/bin/env python3
"""횡단보도 통과 판단. /cmd_vel_smoothed -> /cmd_vel_guarded
신호가 없는 곳(route 지정): 다가오는 차가 건너는 시간 안에 닿을 거리면 정지선 앞에서 기다린다. 큰길을 지나가는 차도 꺾어 들어올 수 있다고 본다.
정지선 앞에서는 /traffic_light 가 초록이고 남은 시간이 건너는 데 충분할 때만 통과시킨다. 신호 정보가 2초 넘게 끊기면 멈춘다.
신호 정보는 지금 시뮬레이터가 준다. 카메라 신호등 인식이나 신호 정보 연계(V2I)가 같은 토픽을 내면 그대로 바꿔 끼울 수 있다."""
import json, math, numpy as np, rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseArray, Twist
from std_msgs.msg import Float32, String
from tf2_ros import Buffer, TransformListener
# (정지선 x, 진행 방향, 보도 중심 y)
LINES = [(25.0, 1, 0.), (33.0, -1, 0.), (25.0, 1, -14.), (33.0, -1, -14.)]
class G(Node):
    def __init__(s):
        super().__init__('crosswalk_guard'); s.on = s.declare_parameter('enabled', False).value; s.need = 8.0/s.declare_parameter('cross_speed', .75).value+2.; s.sig = None; s.t = -9.; s.hold = False; f = s.declare_parameter('route', '').value; s.R = None; s.i = 0; s.st0 = False; s.veh = []; s.tv = -9.; s.clear = 0; s.passed = set()
        if f: j = json.load(open(f, encoding='utf-8')); s.R = np.array(j['route'])[:, :2]; s.X = j['crossings']; s.sh = j.get('shared', [0, -1]); s.create_subscription(String, '/perception/vehicles', s.cars, 5)
        s.lim = 1.; s.tl = -9.; s.create_subscription(Float32, '/yield_speed', s.slow, 5); s.ppl = []; s.tp = -9.; s.create_subscription(PoseArray, '/perception/people', s.people, 5)
        s.b = Buffer(); s.l = TransformListener(s.b, s); s.p = s.create_publisher(Twist, '/cmd_vel_guarded', 5); s.st = s.create_publisher(String, '/crosswalk_state', 5)
        s.create_subscription(Twist, '/cmd_vel_smoothed', s.cmd, 5); s.create_subscription(String, '/traffic_light', s.light, 5)
    def now(s): return s.get_clock().now().nanoseconds*1e-9
    def light(s, m): s.sig = json.loads(m.data); s.t = s.now()
    def cars(s, m): s.veh = json.loads(m.data); s.tv = s.now()
    def danger(s, c):        # 다가오는 차가 건너는 시간 안에 닿을 수 있는 거리인가. 어느 길로 꺾을지 모르므로 직진한다고 보지 않는다
        T = (2*c['half']+.8)/.85+2.5
        for v in s.veh:
            dx, dy = c['c'][0]-v['x'], c['c'][1]-v['y']; d, sp = math.hypot(dx, dy), math.hypot(v['vx'], v['vy'])
            if d < 7. or (d < sp*T+5. and dx*v['vx']+dy*v['vy'] > .2*d*sp): return True
        return s.now()-s.tv > 1.5      # 차량 정보가 끊기면 건너지 않는다
    def unsignaled(s, m):
        try: q = s.b.lookup_transform('map', 'base_footprint', rclpy.time.Time()).transform.translation
        except Exception: return m
        a = max(0, s.i-10) if s.st0 else 0; s.i = a+int(np.argmin(np.hypot(*(s.R[a:(s.i+40 if s.st0 else None)]-(q.x, q.y)).T))); s.st0 = True; h = False
        for n, c in enumerate(s.X):
            gap = c['s']-c['half']-s.i-.40
            if gap < -.3: s.passed.add(n)
            if n in s.passed or gap > 2.5: continue
            s.clear = 0 if s.danger(c) else s.clear+1
            if s.clear < 12:         # 0.6초 이어서 안전해야 출발
                if gap < .35: h = True
                else: m.linear.x = min(m.linear.x, max(.15, .5*gap))
        if s.sh[0] <= s.i <= s.sh[1]:       # 차와 사람이 함께 쓰는 골목: 0.6 m/s, 차가 다가오면 가장자리에 멈춘다
            if m.linear.x > .6: k = .6/m.linear.x; m.linear.x *= k; m.angular.z *= k
            for v in s.veh:
                dx, dy = q.x-v['x'], q.y-v['y']; d, sp = math.hypot(dx, dy), math.hypot(v['vx'], v['vy'])
                if d < 4. or (d < sp*4.+4. and dx*v['vx']+dy*v['vy'] > .5*d*sp): h = True
        if h and m.linear.x > 0: m = Twist()
        if h != s.hold: s.hold = h; s.st.publish(String(data='wait' if h else 'go'))
        return m
    def people(s, m): s.ppl = [(p.position.x, p.position.y) for p in m.poses]; s.tp = s.now()
    def slow(s, m): s.lim, s.tl = (min(m.data, s.lim) if s.now()-s.tl < .3 else m.data), (s.now() if m.data < 1. or s.now()-s.tl > .3 else s.tl)
    def cmd(s, m):
        if s.now()-s.tl < .5 and m.linear.x > s.lim: k = s.lim/m.linear.x; m.linear.x *= k; m.angular.z *= k      # 가로지르는 사람에게 양보
        if m.linear.x < 0 and s.ppl and s.now()-s.tp < 1.:       # 움직이는 사람이 3.5 m 안에 있으면 후진하지 않는다
            try: q = s.b.lookup_transform('map', 'base_footprint', rclpy.time.Time()).transform.translation
            except Exception: q = None
            if q is None or min(math.hypot(x-q.x, y-q.y) for x, y in s.ppl) < 3.5: s.p.publish(Twist()); return
        if s.R is not None: s.p.publish(s.unsignaled(m)); return
        if s.on:
            try: q = s.b.lookup_transform('map', 'base_footprint', rclpy.time.Time()).transform; x, y, a = q.translation.x, q.translation.y, 2*math.atan2(q.rotation.z, q.rotation.w); ok = True
            except Exception: ok = False
            go = s.sig is not None and s.now()-s.t < 2. and s.sig['state'] == 'green' and s.sig['remain'] >= s.need; h = not ok
            if ok:
                for lx, d, ly in LINES:
                    gap = d*(lx-x)-.40              # 앞 범퍼에서 정지선까지
                    if abs(y-ly) < 2.2 and d*math.cos(a) > .5 and -.35 < gap < .9 and not go:
                        h = True
                        if gap > .15: h = False; m.linear.x = min(m.linear.x, max(.12, .7*gap))
            if h and m.linear.x > 0: m = Twist()
            if h != s.hold: s.hold = h; s.st.publish(String(data='wait' if h else 'go'))
        s.p.publish(m)
rclpy.init()
try: rclpy.spin(G())
except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException): pass
