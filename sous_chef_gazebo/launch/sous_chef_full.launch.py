import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    pkg_sous = get_package_share_directory('sous_chef_gazebo')

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            pkg_sous, '/launch/kitchen_sim.launch.py']))

    # Camera static TF (also in kitchen_sim but repeated here for reliability)
    camera_static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=[
            '0.30', '0.0', '0.90',
            '0.707', '-0.707', '0.0', '0.0',
            'world',
            'astra_depth_optical_frame'
        ],
        output='screen'
    )

    # Application nodes start after simulation is fully ready
    perception = TimerAction(period=14.0, actions=[
        Node(package='sous_chef_brain',
             executable='perception_node',
             output='screen')])

    safety = TimerAction(period=14.0, actions=[
        Node(package='sous_chef_brain',
             executable='safety_controller_node',
             output='screen')])

    sous_chef = TimerAction(period=18.0, actions=[
        Node(package='sous_chef_brain',
             executable='sous_chef_node',
             output='screen')])

    return LaunchDescription([sim, perception, safety, sous_chef, camera_static_tf])
