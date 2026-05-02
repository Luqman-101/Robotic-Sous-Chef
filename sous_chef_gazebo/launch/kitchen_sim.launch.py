import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction, ExecuteProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    pkg_sous = get_package_share_directory('sous_chef_gazebo')
    pkg_mv   = get_package_share_directory('interbotix_xsarm_moveit')
    world    = os.path.join(pkg_sous, 'worlds', 'kitchen.world')

    # 1 – Gazebo with kitchen world
    gazebo = ExecuteProcess(
        cmd=['gazebo', '--verbose', world,
             '-s', 'libgazebo_ros_init.so',
             '-s', 'libgazebo_ros_factory.so'],
        output='screen')

    # 2 – MoveIt 2 with Gazebo Classic hardware
    moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            pkg_mv, '/launch/xsarm_moveit.launch.py']),
        launch_arguments={
            'robot_model':   'wx250',
            'hardware_type': 'gz_classic',
            'world_filepath': world,
        }.items())

    # 3 – Spawn arm into Gazebo (wait for Gazebo to be ready)
    spawn = TimerAction(period=12.0, actions=[
        Node(package='gazebo_ros',
             executable='spawn_entity.py',
             arguments=['-topic', '/robot_description',
                        '-entity', 'wx250',
                        '-x', '0.0', '-y', '0.0', '-z', '0.0'],
             output='screen')])

    # 4 – Static TF for camera frame
    camera_tf = TimerAction(period=5.0, actions=[
        Node(package='tf2_ros',
             executable='static_transform_publisher',
             arguments=[
                 '0.30', '0.0', '0.90',
                 '0.707', '-0.707', '0.0', '0.0',
                 'world',
                 'astra_depth_optical_frame'
             ],
             output='screen')])

    return LaunchDescription([gazebo, moveit, spawn, camera_tf])
