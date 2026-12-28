#!/usr/bin/env python3
"""가상 보행 신호등: scene.json 의 signal 주기대로 /traffic_light 를 내고 Gazebo 등 색을 바꾼다."""
import json, subprocess, sys, rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import String
S = json.load(open(sys.argv[1])).get('signal')
def state(t): u = (t-S['offset']) % S['period']; return ('green', S['green']-u) if u < S['green'] else ('red', S['period']-u)
class L(Node):
    def __init__(s): super().__init__('traffic_light', parameter_overrides=[Parameter('use_sim_time', value=True)]); s.c = None; s.p = s.create_publisher(String, '/traffic_light', 5); s.create_timer(.2, s.step)
    def step(s):
        c, r = state(s.get_clock().now().nanoseconds*1e-9); s.p.publish(String(data=json.dumps(dict(id='cross1', state=c, remain=round(r, 1)))))
        if c != s.c:
            s.c = c
            for i in range(S['lamps']):
                for k in ('red', 'green'):        # 켜진 등은 앞으로, 꺼진 등은 땅속으로
                    x, y = S['pos'][i]; z = {'red': 2.95, 'green': 2.65}[k] if k == c else -5.
                    subprocess.Popen(['gz', 'service', '-s', '/world/campus/set_pose', '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean', '--timeout', '1500', '--req', f'name: "lamp_{k}{i}", position: {{x: {x}, y: {y}, z: {z}}}'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
if S:
    rclpy.init()
    try: rclpy.spin(L())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException): pass
