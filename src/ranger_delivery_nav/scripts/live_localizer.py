#!/usr/bin/env python3
"""사전 지도 없는 위치 인식. 시작 자세만 받고 그 뒤는 실시간 FAST-LIO2 를 그대로 쓴다.
GNSS 는 감시용: 최근 20초 평균이 4 m 넘게 어긋나면 천천히 끌어당긴다 (단독 GNSS 는 평소 SLAM 보다 부정확하므로).
출력: TF map -> odom, /localization"""
import math, collections, rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.time import Time
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster
class L(Node):
    def __init__(s):
        super().__init__('live_localizer'); g = lambda n: float(s.declare_parameter(n, 0.).value); s.S = [g('init_x'), g('init_y'), g('init_yaw')]; s.br = TransformBroadcaster(s); s.d = collections.deque(); s.p = None; s.pull = 0
        s.pub = s.create_publisher(Odometry, '/localization', 10); s.create_subscription(Odometry, '/odom', s.od, 20); s.create_subscription(Odometry, '/gnss_xy', s.gn, 5)
    def od(s, m):
        x, y, a = s.S; c, k = math.cos(a), math.sin(a); t = TransformStamped(); t.header.stamp = (Time.from_msg(m.header.stamp)+Duration(seconds=.2)).to_msg(); t.header.frame_id = 'map'; t.child_frame_id = 'odom'; t.transform.translation.x, t.transform.translation.y, t.transform.rotation.z, t.transform.rotation.w = x, y, math.sin(a/2), math.cos(a/2); s.br.sendTransform(t)
        p = m.pose.pose; px, py = p.position.x, p.position.y; b = 2*math.atan2(p.orientation.z, p.orientation.w)+a; e = Odometry(); e.header.stamp = m.header.stamp; e.header.frame_id = 'map'; e.child_frame_id = m.child_frame_id; e.twist = m.twist
        e.pose.pose.position.x, e.pose.pose.position.y, e.pose.pose.orientation.z, e.pose.pose.orientation.w = x+c*px-k*py, y+k*px+c*py, math.sin(b/2), math.cos(b/2); s.pub.publish(e); s.p = e.pose.pose.position
    def gn(s, m):
        if s.p is None: return
        t = Time.from_msg(m.header.stamp).nanoseconds*1e-9; q = m.pose.pose.position; s.d.append((t, q.x-s.p.x, q.y-s.p.y))
        while s.d and t-s.d[0][0] > 20: s.d.popleft()
        n = len(s.d); dx, dy = sum(v[1] for v in s.d)/n, sum(v[2] for v in s.d)/n
        if n > 60 and math.hypot(dx, dy) > 4.:
            s.S[0] += .02*dx; s.S[1] += .02*dy; s.pull += 1
            if s.pull % 25 == 1: s.get_logger().warn(f'GNSS와 {math.hypot(dx, dy):.1f} m 어긋남: 보정 중')
rclpy.init()
try: rclpy.spin(L())
except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException): pass
