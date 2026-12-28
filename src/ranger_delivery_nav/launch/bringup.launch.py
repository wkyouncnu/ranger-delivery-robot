"""한 번에 실행.  mode:=map (지도 만들기) | nav (지도 위 위치 인식 + 자율주행)
world:=<sdf>  map:=<폴더, cloud.pcd 와 walkway.yaml>  gui:=true  rviz:=true  chase:=true(추적 카메라)  baselines:=true(비교용 측위)"""
import os, yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, TimerAction
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import Command
from ament_index_python.packages import get_package_share_directory as share
A = dict(mode='nav', world='', map='', gui='false', rviz='false', chase='false', baselines='false', depth='true', planner_params='', scene='', signal='false', predict='true', start='0,0,0', large='false', mapless='true', save='', rviz_display='')
def go(ctx):
    a = {k: ctx.launch_configurations[k] for k in A}; p, sim = share('ranger_delivery_nav'), share('ranger_mini_sim'); on = lambda k: a[k].lower() == 'true'
    world = a['world'] or f'{p}/worlds/campus.sdf'; ml = on('mapless'); cn = on('large'); mp = a['map'] or f"{p}/maps/{'route_cnu' if cn else 'route_campus'}"; rj = f'{p}/maps/cnu/route.json'; T = {'use_sim_time': True}; x0, y0, a0 = a['start'].split(','); prm = a['planner_params'] or f'{p}/config/nav2.yaml'
    if on('large'):      # 긴 경로: 전역 비용 지도를 로봇 둘레 110 m 로 제한
        y = yaml.safe_load(open(prm)); y['global_costmap']['global_costmap']['ros__parameters'].update(rolling_window=True, width=110, height=110); prm = f'/tmp/nav2_large_{os.getpid()}.yaml'; yaml.safe_dump(y, open(prm, 'w'))
    z0 = '0.04'      # SLAM은 로봇이 바닥에 자리 잡은 뒤 켠다 (떨어지는 동안 켜면 중력 방향을 잘못 배운다)
    if cn: import json; z0 = '%.3f' % (min(json.load(open(rj, encoding='utf-8'))['route'], key=lambda q: (q[0]-float(x0))**2+(q[1]-float(y0))**2)[2]+.04)      # 언덕 위 시작 높이
    urdf = ParameterValue(Command(['xacro ', f'{sim}/urdf/ranger_low.urdf.xacro']), value_type=str); G = 'std_msgs/msg/Float64]gz.msgs.Double'
    br = [f'/{k}_{t}_cmd@{G}' for k in ('fl', 'fr', 'rl', 'rr') for t in ('steer', 'wheel')]+['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock', '/ground_truth@nav_msgs/msg/Odometry[gz.msgs.Odometry',
          '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model', '/gnss@sensor_msgs/msg/NavSatFix[gz.msgs.NavSat', '/imu@sensor_msgs/msg/Imu[gz.msgs.IMU']
    if on('depth'): br.append('/d456/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked')
    if on('chase'): br += ['/chase@sensor_msgs/msg/Image[gz.msgs.Image', '/d456/image@sensor_msgs/msg/Image[gz.msgs.Image']
    N = lambda pkg, ex, params=(), **k: Node(package=pkg, executable=ex, parameters=[*params, T], output='log', **k)
    r = [ExecuteProcess(cmd=['gz', 'sim', '-r', '-s', world], output='log'), N('robot_state_publisher', 'robot_state_publisher', [{'robot_description': urdf}]),
         Node(package='ros_gz_sim', executable='create', arguments=['-topic', 'robot_description', '-name', 'ranger', '-x', x0, '-y', y0, '-z', z0, '-Y', a0], output='log'),
         Node(package='ros_gz_bridge', executable='parameter_bridge', arguments=br, output='log'), N('ranger_mini_sim', 'four_ws.py'),
         TimerAction(period=11., actions=[N('fast_lio', 'fastlio_mapping', [f'{p}/config/fastlio_mid360.yaml'])]), N('ranger_delivery_nav', 'odom_bridge', [{'imu_frame': 'livox_imu_link'}]), N('ranger_delivery_nav', 'scan_fuser')]
    if on('gui'): r.append(ExecuteProcess(cmd=['gz', 'sim', '-g'], output='log'))
    if on('baselines') or ml: r.append(N('ranger_delivery_nav', 'baselines.py', [{'init_yaw': float(a0), **({'lat0': 36.36529, 'lon0': 127.3464} if cn else {})}]))
    if on('baselines'): r += [ N('robot_localization', 'ekf_node', [f'{p}/config/ekf_gnss.yaml'], name='ekf_gnss', remappings=[('odometry/filtered', '/ekf_gnss')])]
    if a['mode'] == 'nav':
        names = ['map_server', 'controller_server', 'planner_server', 'behavior_server', 'bt_navigator', 'velocity_smoother', 'collision_monitor']; bt = {'default_nav_to_pose_bt_xml': f'{p}/config/navigate.xml'}
        S0 = {'init_x': float(x0), 'init_y': float(y0), 'init_yaw': float(a0)}
        r += [N('ranger_delivery_nav', 'live_localizer.py', [S0]), N('ranger_delivery_nav', 'live_map.py', [{'save': a['save']}])] if ml else [N('ranger_delivery_nav', 'map_localizer', [{'map': f'{mp}/cloud.pcd', **S0}])]
        if cn: r += [N('ranger_delivery_nav', 'vehicle_detector.py', [{'roads': rj}]), Node(package='ranger_delivery_nav', executable='car_mover.py', arguments=[a['scene'], 'cnu', f'{p}/maps/cnu'], output='log')]
        r += [ N('nav2_map_server', 'map_server', [prm, {'yaml_filename': f'{mp}/walkway.yaml'}]),
              N('nav2_controller', 'controller_server', [prm], remappings=[('cmd_vel', 'cmd_vel_nav')]), N('nav2_planner', 'planner_server', [prm], name='planner_server'), N('nav2_behaviors', 'behavior_server', [prm], remappings=[('cmd_vel', 'cmd_vel_nav')]),
              N('nav2_bt_navigator', 'bt_navigator', [prm, bt]), N('nav2_velocity_smoother', 'velocity_smoother', [prm], remappings=[('cmd_vel', 'cmd_vel_nav')]), N('nav2_collision_monitor', 'collision_monitor', [prm]),
              N('ranger_delivery_nav', 'motion_predictor.py', [{'map_dir': '' if ml else mp, 'enabled': on('predict')}]), N('ranger_delivery_nav', 'crosswalk_guard.py', [{'enabled': on('signal'), 'route': rj if cn else ''}]),
              N('nav2_lifecycle_manager', 'lifecycle_manager', [{'autostart': True, 'node_names': names, 'bond_timeout': 10.0}], name='lifecycle_manager_nav')]
    if on('signal') and a['scene']: r.append(Node(package='ranger_delivery_nav', executable='traffic_light.py', arguments=[a['scene']], output='log'))
    if on('rviz'): r.append(N('rviz2', 'rviz2', arguments=['-d', f'{p}/rviz/delivery.rviz'], additional_env={'DISPLAY': a['rviz_display'], 'WAYLAND_DISPLAY': '', 'QT_QPA_PLATFORM': 'xcb'} if a['rviz_display'] else {}))
    return r
def generate_launch_description(): return LaunchDescription([*(DeclareLaunchArgument(k, default_value=v) for k, v in A.items()), OpaqueFunction(function=go)])
