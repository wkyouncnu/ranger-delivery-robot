#!/usr/bin/env python3
"""rviz/delivery.rviz 생성"""
import os, sys, yaml
T = lambda t, d='Volatile', r='Reliable': {'Value': t, 'Depth': 5, 'Durability Policy': d, 'History Policy': 'Keep Last', 'Reliability Policy': r}
def pc(n, t, style, size, color, on=True, dur='Volatile', decay=0, alpha=1., **k): return {'Class': 'rviz_default_plugins/PointCloud2', 'Name': n, 'Enabled': on, 'Value': on, 'Topic': T(t, dur), 'Style': style, 'Size (m)': size, 'Size (Pixels)': 3, 'Alpha': alpha, 'Decay Time': decay, 'Selectable': False, 'Queue Size': 10, 'Position Transformer': 'XYZ', **color, **k}
flat = lambda c: {'Color Transformer': 'FlatColor', 'Color': c}
axis = lambda a, b: {'Color Transformer': 'AxisColor', 'Axis': 'Z', 'Autocompute Value Bounds': {'Value': False, 'Min Value': a, 'Max Value': b}, 'Use Fixed Frame': True, 'Invert Rainbow': False}
D = [{'Class': 'rviz_default_plugins/Map', 'Name': 'Walkway map', 'Enabled': True, 'Topic': T('/map', 'Transient Local'), 'Update Topic': T('/map_updates'), 'Color Scheme': 'map', 'Alpha': .35, 'Draw Behind': True},
     {'Class': 'rviz_default_plugins/Map', 'Name': 'Local costmap', 'Enabled': False, 'Topic': T('/local_costmap/costmap', 'Transient Local'), 'Update Topic': T('/local_costmap/costmap_updates'), 'Color Scheme': 'costmap', 'Alpha': .45, 'Draw Behind': False},
     pc('3D map (FAST-LIO2)', '/map_points', 'Points', .09, axis(-2., 16.), dur='Transient Local', alpha=.8), pc('Lidar now', '/lidar_now', 'Points', .04, flat('120; 200; 255'), decay=.25, alpha=.5), pc('Obstacles', '/obstacle_points', 'Flat Squares', .10, flat('255; 60; 60')),
     {'Class': 'rviz_default_plugins/Path', 'Name': 'Global plan', 'Enabled': True, 'Topic': T('/plan'), 'Line Style': 'Billboards', 'Line Width': .12, 'Color': '30; 220; 120', 'Alpha': 1, 'Offset': {'X': 0, 'Y': 0, 'Z': .08}},
     {'Class': 'rviz_default_plugins/MarkerArray', 'Name': 'MPPI samples', 'Enabled': True, 'Topic': T('/trajectories'), 'Namespaces': {}},
     {'Class': 'rviz_default_plugins/MarkerArray', 'Name': 'Moving people', 'Enabled': True, 'Topic': T('/tracks'), 'Namespaces': {}},
     {'Class': 'rviz_default_plugins/MarkerArray', 'Name': 'Moving cars', 'Enabled': True, 'Topic': T('/vehicle_markers'), 'Namespaces': {}},
     {'Class': 'rviz_default_plugins/Polygon', 'Name': 'Stop zone', 'Enabled': True, 'Topic': T('/polygon_stop'), 'Color': '255; 40; 40', 'Alpha': 1}, {'Class': 'rviz_default_plugins/Polygon', 'Name': 'Slow zone', 'Enabled': True, 'Topic': T('/polygon_slow'), 'Color': '255; 190; 0', 'Alpha': 1},
     {'Class': 'rviz_default_plugins/RobotModel', 'Name': 'Robot', 'Enabled': True, 'Description Topic': T('/robot_description', 'Transient Local'), 'Description Source': 'Topic', 'Visual Enabled': True, 'Collision Enabled': False, 'Alpha': 1}]
V = {'Class': 'Visualization Manager', 'Displays': D, 'Enabled': True, 'Global Options': {'Fixed Frame': 'map', 'Background Color': '18; 22; 32', 'Frame Rate': 20}, 'Tools': [{'Class': 'rviz_default_plugins/MoveCamera'}, {'Class': 'rviz_default_plugins/SetInitialPose', 'Topic': T('/initialpose')}, {'Class': 'rviz_default_plugins/SetGoal', 'Topic': T('/goal_pose')}],
     'Views': {'Current': {'Class': 'rviz_default_plugins/ThirdPersonFollower', 'Name': 'Follow', 'Target Frame': 'base_footprint', 'Distance': 25., 'Focal Point': {'X': 6., 'Y': 0, 'Z': 0}, 'Pitch': .60, 'Yaw': 3.3, 'Near Clip Distance': .01, 'Field of View': .785}, 'Saved': None}, 'Value': True}
W = dict(zip(('Width', 'Height', 'X', 'Y'), (992, 992, 20, 20)))
yaml.safe_dump({'Panels': [], 'Visualization Manager': V, 'Window Geometry': {**W, 'Hide Left Dock': True, 'Hide Right Dock': True}}, open(os.path.join(sys.argv[1] if len(sys.argv) > 1 else '.', 'rviz/delivery.rviz'), 'w'), sort_keys=False)
