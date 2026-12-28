import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory as share
def generate_launch_description():
    p = share('ranger_mini_sim'); gui = LaunchConfiguration('gui'); w = os.path.join(p, 'worlds', 'course.sdf')
    urdf = ParameterValue(Command(['xacro ', os.path.join(p, 'urdf', 'ranger_low.urdf.xacro')]), value_type=str)
    G = 'std_msgs/msg/Float64]gz.msgs.Double'
    br = [f'/{k}_{t}_cmd@{G}' for k in ('fl', 'fr', 'rl', 'rr') for t in ('steer', 'wheel')] + [
        '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock', '/ground_truth@nav_msgs/msg/Odometry[gz.msgs.Odometry', '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
        '/gnss@sensor_msgs/msg/NavSatFix[gz.msgs.NavSat', '/imu@sensor_msgs/msg/Imu[gz.msgs.IMU', '/chase@sensor_msgs/msg/Image[gz.msgs.Image',
        '/d456/image@sensor_msgs/msg/Image[gz.msgs.Image', '/d456/depth_image@sensor_msgs/msg/Image[gz.msgs.Image', '/d456/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked']
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        ExecuteProcess(cmd=['gz', 'sim', '-r', '-s', w], output='screen'),
        ExecuteProcess(cmd=['gz', 'sim', '-g'], condition=IfCondition(gui)),
        Node(package='robot_state_publisher', executable='robot_state_publisher', parameters=[{'robot_description': urdf, 'use_sim_time': True}]),
        Node(package='ros_gz_sim', executable='create', arguments=['-topic', 'robot_description', '-name', 'ranger', '-z', '0.03'], output='screen'),
        Node(package='ros_gz_bridge', executable='parameter_bridge', arguments=br, output='log'),
        Node(package='ranger_mini_sim', executable='four_ws.py', parameters=[{'use_sim_time': True}], output='screen')])
