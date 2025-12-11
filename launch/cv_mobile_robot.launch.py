import os
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='mobile_robot_cv',
            executable='point_cloud_generation',
            name='point_cloud_generator',
            output='screen'
        ),
        
        Node(
            package='mobile_robot_cv',
            executable='iterative_closest_point',
            name='icp_odometry',
            output='screen'
        ),

        Node(
            package='mobile_robot_cv',
            executable='orb_feature_extraction',
            name='orb_features',
            output='screen'
        )
    ])
