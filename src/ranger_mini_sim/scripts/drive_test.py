#!/usr/bin/env python3
"""직진, 옆걸음, 제자리 회전, 곡선을 달려 정답 위치와 비교하고 화면을 저장한다."""
import math, os, sys, json, rclpy, numpy as np
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image, NavSatFix, Imu, PointCloud2
OUT = sys.argv[1] if len(sys.argv) > 1 else 'out'
os.makedirs(OUT, exist_ok=True)
SEG = [('정지', 0, 0, 0, 2), ('직진 0.5 m/s', .5, 0, 0, 8), ('정지', 0, 0, 0, 1.5), ('옆걸음 0.3 m/s', 0, .3, 0, 3), ('정지', 0, 0, 0, 1.5),
       ('옆걸음 복귀', 0, -.3, 0, 3), ('정지', 0, 0, 0, 1.5), ('제자리 회전', 0, 0, .6, math.pi/.6), ('정지', 0, 0, 0, 1.5), ('곡선', .3, 0, .5, 4), ('정지', 0, 0, 0, 1.5)]
class T(Node):
    def __init__(s):
        super().__init__('drive_test', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        s.p = s.create_publisher(Twist, '/cmd_vel', 5); s.o = None; s.i = 0; s.t0 = None; s.st = None; s.res = []; s.n = 0; s.cnt = {}
        s.create_subscription(Odometry, '/ground_truth', s.odo, 10); s.create_subscription(Image, '/chase', s.img, 2)
        for t, m in (('/gnss', NavSatFix), ('/imu', Imu), ('/d456/points', PointCloud2)): s.create_subscription(m, t, lambda x, t=t: s.c(t, x), 10)
        try:
            from livox_ros_driver2.msg import CustomMsg
            s.create_subscription(CustomMsg, '/livox/lidar', lambda x: s.c('/livox/lidar', x), 10)
        except ImportError: pass
        s.create_timer(.05, s.step)
    def c(s, t, x):
        d = s.cnt.setdefault(t, [0, s.now(), None]); d[0] += 1; d[2] = getattr(x, 'point_num', None)
        if t == '/livox/lidar' and d[0] == 30: np.save(f'{OUT}/lidar.npy', np.array([(q.x, q.y, q.z) for q in x.points], 'f4'))
    def now(s): return s.get_clock().now().nanoseconds*1e-9
    def odo(s, m): q = m.pose.pose.orientation; s.o = (m.pose.pose.position.x, m.pose.pose.position.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)))
    def img(s, m):
        if s.t0 is None: return
        a = np.frombuffer(m.data, 'u1').reshape(m.height, m.width, 3)
        with open(f'{OUT}/f{s.n:04d}.ppm', 'wb') as f: f.write(f'P6 {m.width} {m.height} 255\n'.encode()+a.tobytes())
        s.n += 1
    def step(s):
        if s.o is None or s.now() < 3: return
        t = s.now()
        if s.t0 is None: s.t0, s.st = t, s.o
        n, vx, vy, wz, d = SEG[s.i]
        if t-s.t0 >= d:
            if n != '정지': s.pend = (n, vx, vy, wz, d, s.st)
            elif hasattr(s, 'pend'):
                n, vx, vy, wz, d, a = s.pend; del s.pend; b = s.o; dx, dy = b[0]-a[0], b[1]-a[1]
                x, y = math.cos(a[2])*dx+math.sin(a[2])*dy, -math.sin(a[2])*dx+math.cos(a[2])*dy; r = math.atan2(math.sin(b[2]-a[2]), math.cos(b[2]-a[2]))
                if abs(wz) > 1e-6: ex, ey = (vx/wz*math.sin(wz*d)-vy/wz*(1-math.cos(wz*d)), vx/wz*(1-math.cos(wz*d))+vy/wz*math.sin(wz*d))
                else: ex, ey = vx*d, vy*d
                e = math.atan2(math.sin(wz*d), math.cos(wz*d)); s.res.append(dict(시험=n, 명령=[round(ex, 3), round(ey, 3), round(math.degrees(e), 1)], 실제=[round(x, 3), round(y, 3), round(math.degrees(r), 1)]))
                s.get_logger().info(str(s.res[-1]))
            s.i += 1; s.t0 = t
            if n != '정지' or s.i < len(SEG) and SEG[s.i][0] != '정지': s.st = s.o if SEG[min(s.i, len(SEG)-1)][0] != '정지' else s.st
            if s.i >= len(SEG):
                s.p.publish(Twist()); hz = {k: dict(Hz=round(v[0]/max(.1, t-v[1]), 1), 점=v[2]) for k, v in s.cnt.items()}
                json.dump(dict(결과=s.res, 센서=hz, 화면=s.n), open(f'{OUT}/result.json', 'w'), ensure_ascii=False, indent=1); print('DONE', hz, flush=True); raise SystemExit
            return
        m = Twist(); m.linear.x, m.linear.y, m.angular.z = map(float, (vx, vy, wz)); s.p.publish(m)
rclpy.init(); n = T()
try: rclpy.spin(n)
except SystemExit: pass
