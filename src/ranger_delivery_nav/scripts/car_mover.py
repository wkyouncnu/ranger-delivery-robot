#!/usr/bin/env python3
"""scene.json 의 차를 정해진 길과 시각대로 움직인다 (지형 높이 반영). 차는 로봇을 피하거나 기다려 주지 않는다."""
import json, math, os, sys, rclpy
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import make_scenario as ms
from rclpy.node import Node
from rclpy.parameter import Parameter
from gz.transport13 import Node as GzNode
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.boolean_pb2 import Boolean
S = json.load(open(sys.argv[1], encoding='utf-8')); W = sys.argv[2]; ms.load_ground(os.path.join(sys.argv[3], 'height.npz'))
class C(Node):
    def __init__(s): super().__init__('car_mover', parameter_overrides=[Parameter('use_sim_time', value=True)]); s.g = GzNode(); s.create_timer(.04, s.step)
    def step(s):
        t = s.get_clock().now().nanoseconds*1e-9; v = Pose_V()
        for i, c in enumerate(S.get('vehicles', [])):
            x, y, a = ms.car_pose(c, t); p = v.pose.add(); p.name = f'veh{i}'; z = ms.ground(x, y); f = math.atan2(ms.ground(x+1.3*math.cos(a), y+1.3*math.sin(a))-ms.ground(x-1.3*math.cos(a), y-1.3*math.sin(a)), 2.6); p.position.x, p.position.y, p.position.z = x, y, z+.03 if c[0][0] <= t <= c[-1][0] else -40.
            cy, sy, cp, sp = math.cos(a/2), math.sin(a/2), math.cos(-f/2), math.sin(-f/2); p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z = cy*cp, -sy*sp, cy*sp, sy*cp
        if len(v.pose): s.g.request(f'/world/{W}/set_pose_vector', v, Pose_V, Boolean, 200)
if S.get('vehicles'):
    rclpy.init()
    try: rclpy.spin(C())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException): pass
