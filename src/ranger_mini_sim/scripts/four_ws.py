#!/usr/bin/env python3
"""/cmd_vel(vx, vy, wz) -> 바퀴 4개 조향각과 속도. 정방향, 옆걸음, 제자리 회전, 곡선 모두 같은 식."""
import math, rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64
from sensor_msgs.msg import JointState
L, W, R = 0.494/2, 0.386/2, 0.10
POS = {'fl': (L, W), 'fr': (L, -W), 'rl': (-L, W), 'rr': (-L, -W)}
class FourWS(Node):
    def __init__(s):
        super().__init__('four_ws')
        s.vmax = s.declare_parameter('max_speed', 1.0).value
        s.cmd, s.t, s.ang, s.now = (0., 0., 0.), -9., dict.fromkeys(POS, 0.), dict.fromkeys(POS, 0.)
        s.ps = {k: s.create_publisher(Float64, f'/{k}_steer_cmd', 5) for k in POS}
        s.pw = {k: s.create_publisher(Float64, f'/{k}_wheel_cmd', 5) for k in POS}
        s.create_subscription(Twist, '/cmd_vel', s.on_cmd, 5)
        s.create_subscription(JointState, '/joint_states', s.on_js, 5)
        s.create_timer(0.02, s.step)
    def sec(s): return s.get_clock().now().nanoseconds*1e-9
    def on_cmd(s, m):
        c = [m.linear.x, m.linear.y, m.angular.z]; n = math.hypot(c[0], c[1])
        if n > s.vmax: c[0] *= s.vmax/n; c[1] *= s.vmax/n
        s.cmd, s.t = tuple(c), s.sec()
    def on_js(s, m):
        for n, p in zip(m.name, m.position):
            if n.endswith('_steering_joint'): s.now[n[:2]] = p
    def step(s):
        vx, vy, wz = s.cmd if s.sec()-s.t < 0.5 else (0., 0., 0.)     # 0.5초 명령이 없으면 정지
        speed = {}
        for k, (x, y) in POS.items():
            a, b = vx-wz*y, vy+wz*x; v = math.hypot(a, b)
            if v > 1e-3:
                t = math.atan2(b, a)
                if t > math.pi/2+1e-6: t -= math.pi; v = -v            # 조향은 ±90도 안에서, 바퀴를 거꾸로
                elif t < -math.pi/2-1e-6: t += math.pi; v = -v
                s.ang[k] = t
            speed[k] = v
        ready = max(abs(s.ang[k]-s.now[k]) for k in POS) < 0.15        # 조향이 끝나야 구동
        for k in POS:
            s.ps[k].publish(Float64(data=s.ang[k])); s.pw[k].publish(Float64(data=speed[k]/R if ready else 0.))
def main():
    rclpy.init(); n = FourWS()
    try: rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException): pass
if __name__ == '__main__': main()
