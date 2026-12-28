#!/usr/bin/env python3
"""시작 위치 복구 시험: 정답에서 일부러 벗어난 위치를 /initialpose 로 주고 6초 뒤 오차를 잰다. test_init.py <출력.json>"""
import json, math, sys, numpy as np, rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
yaw = lambda q: math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)); g = lambda m: (m.pose.pose.position.x, m.pose.pose.position.y, yaw(m.pose.pose.orientation)); rng = np.random.default_rng(3)
CASE = [(d, a) for d in (.5, 1., 2., 3.) for a in (5, 15, 30)]*2
rclpy.init(); n = Node('test_init', parameter_overrides=[Parameter('use_sim_time', value=True)]); D = {}
n.create_subscription(Odometry, '/ground_truth', lambda m: D.__setitem__('g', g(m)), 5); n.create_subscription(Odometry, '/localization', lambda m: D.__setitem__('e', g(m)), 5); p = n.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1); now = lambda: n.get_clock().now().nanoseconds*1e-9
def wait(s):
    t = now()
    while now()-t < s or 'g' not in D or 'e' not in D: rclpy.spin_once(n, timeout_sec=.1)
wait(8); R = []
for d, a in CASE:
    b = rng.uniform(-math.pi, math.pi); x, y, w = D['g']; m = PoseWithCovarianceStamped(); m.header.frame_id = 'map'; m.pose.pose.position.x, m.pose.pose.position.y = x+d*math.cos(b), y+d*math.sin(b); w += math.radians(a)*rng.choice((-1, 1)); m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(w/2), math.cos(w/2)
    p.publish(m); wait(6); e = math.hypot(D['e'][0]-D['g'][0], D['e'][1]-D['g'][1]); R.append(dict(offset=d, yaw=a, error=round(e, 3), yaw_error=round(abs(math.degrees(math.remainder(D['e'][2]-D['g'][2], 2*math.pi))), 2))); print(R[-1], flush=True)
json.dump(R, open(sys.argv[1], 'w'), indent=1)
