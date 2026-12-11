"""Publish the calibrated Z01 TF tree from live robot feedback."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def launch_live_feedback(context):
    urdf = Path(LaunchConfiguration('urdf').perform(context)).expanduser().resolve()
    description = ParameterValue(urdf.read_text(encoding='utf-8'), value_type=str)
    remappings = [('/tf', '/hand_tf/tf'), ('/tf_static', '/hand_tf/tf_static')]

    ankle_p2s = Node(
        package='hand_ankle_transform', executable='ankle_p2s_node', output='screen',
    )
    adapter = Node(
        package='hand_tf_bringup', executable='joint_state_adapter', output='screen',
        parameters=[{'urdf': str(urdf)}],
    )
    gate = Node(
        package='hand_tf_bringup', executable='wait_for_topic', output='screen',
        parameters=[{
            'timeout_sec': ParameterValue(LaunchConfiguration('driver_wait_timeout_sec'), value_type=float),
            'require_publisher': True,
        }],
    )
    state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher', output='screen',
        remappings=remappings,
        parameters=[{'robot_description': description}],
    )
    camera_alias = Node(
        package='tf2_ros', executable='static_transform_publisher',
        name='camera_real_link_to_head_link', output='screen', remappings=remappings,
        arguments=[
            '--x', '0', '--y', '0', '--z', '0', '--roll', '0', '--pitch', '0', '--yaw', '0',
            '--frame-id', 'camera_real_link', '--child-frame-id', 'head_link',
        ],
    )

    def start_publishers(event, _context):
        if event.returncode != 0:
            return [Shutdown(reason='robot driver feedback unavailable')]
        return [state_publisher, camera_alias]

    return [
        RegisterEventHandler(OnProcessExit(target_action=gate, on_exit=start_publishers)),
        RegisterEventHandler(OnProcessExit(
            target_action=adapter, on_exit=[Shutdown(reason='joint feedback adapter stopped')],
        )),
        ankle_p2s,
        adapter,
        gate,
    ]


def generate_launch_description():
    share = Path(get_package_share_directory('hand_tf_bringup'))
    urdf = share / 'description/Z01_edm_radar_head_v2/urdf/Z01_edm_radar_head.urdf'
    return LaunchDescription([
        DeclareLaunchArgument('urdf', default_value=str(urdf)),
        DeclareLaunchArgument('driver_wait_timeout_sec', default_value='0.0'),
        OpaqueFunction(function=launch_live_feedback),
    ])
