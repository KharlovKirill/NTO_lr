import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

D = os.path.dirname(os.path.abspath(__file__))


def generate_launch_description():
    gz = get_package_share_directory('clover2_gz_sim')
    sim = get_package_share_directory('clover2_sim')
    gz_args = D + '/worlds/lep.sdf -v 2 -r'
    if os.environ.get('CLOVER2_GZ_SIM_RENDER_ENGINE'):
        gz_args += ' --render-engine ' + os.environ['CLOVER2_GZ_SIM_RENDER_ENGINE']
    return LaunchDescription([
        SetEnvironmentVariable('GZ_IP', '127.0.0.1'),
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', D + '/models:' + gz + '/models:' + os.environ.get('GZ_SIM_RESOURCE_PATH', '')),
        SetEnvironmentVariable('GZ_SIM_SYSTEM_PLUGIN_PATH', gz + '/lib:' + os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH', '')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(get_package_share_directory('ros_gz_sim') + '/launch/gz_sim.launch.py'),
            launch_arguments={'gz_args': gz_args}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(gz + '/launch/bridge.launch.py')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(sim + '/launch/spawn.launch.py'),
            launch_arguments={'world': 'clover2_aruco', 'enable_front_camera': 'true'}.items()),
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--frame-id', 'map', '--child-frame-id', 'aruco_map'],
             parameters=[{'use_sim_time': True}]),
    ])
