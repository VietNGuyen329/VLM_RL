"""People tracking for RL: YOLO and depth only, no VLM, no Nav2.

Uses social_perception/config/social_vlm_perception.yaml for simulation and
publishes people in odom by default, so training does not require AMCL.
VLM semantics run separately in social_vlm_interaction.py.

Actors in lirs_test.world have no collision geometry, so the lidar sees straight
through them. /people is the only source of people in the observation; without
this launch the policy is blind to them and learns to avoid furniture instead.

"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    config_file = LaunchConfiguration('config_file').perform(context)
    if not config_file:
        config_file = os.path.join(
            get_package_share_directory('social_perception'),
            'config', 'social_vlm_perception.yaml')

    return [Node(
        package='social_perception',
        executable='social_vlm_perception.py',
        # Must stay social_vlm_perception: that is the node name the parameter
        # file is keyed on, and a renamed node silently gets none of it.
        name='social_vlm_perception',
        output='screen',
        emulate_tty=True,
        parameters=[config_file, {
            'target_frame': LaunchConfiguration('target_frame'),
        }])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'target_frame', default_value='odom',
            description='Frame /people is published in. odom needs no AMCL; '
                        'use map when Nav2 is running'),
        DeclareLaunchArgument(
            'config_file', default_value='',
            description='Base parameter file; empty uses the simulation profile'),
        OpaqueFunction(function=launch_setup),
    ])
