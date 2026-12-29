"""Launch the optional per-ByteTrack state VLM node independently of Block B."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    """Use the node's profile defaults, with an optional explicit YAML override."""
    parameters = [{'vlm_profile': LaunchConfiguration('vlm_profile')}]
    config_file = LaunchConfiguration('config_file').perform(context)
    if config_file:
        parameters.append(config_file)
    return [Node(
        package='social_perception',
        executable='social_vlm_interaction.py',
        name='social_vlm_interaction',
        output='screen',
        parameters=parameters,
    )]


def generate_launch_description():
    """Expose a standalone launch entry for VLM state testing without restarting B."""
    return LaunchDescription([
        DeclareLaunchArgument(
            'vlm_profile', default_value='vlmrl', choices=['vlmrl', 'vlmdwa'],
            description='Select local model and prompt defaults'),
        DeclareLaunchArgument(
            'config_file', default_value='',
            description='Optional YAML overriding the selected VLM profile'),
        OpaqueFunction(function=launch_setup),
    ])
