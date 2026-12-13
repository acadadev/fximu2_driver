"""FXIMU2 driver: lifecycle node, configured and activated at start.

  ros2 launch fximu2_driver fximu2.launch.py [params_file:=...]

No RViz here (the robots do not have it): on a desktop, rviz2 -d <share>/rviz/fximu2.rviz
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessStart
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition


def generate_launch_description():
    share = get_package_share_directory('fximu2_driver')
    name = 'fximu2_node'

    node = LifecycleNode(
        package='fximu2_driver',
        executable='fximu2_node',
        name=name,
        namespace='',
        parameters=[LaunchConfiguration('params_file')],
        output='screen',
        respawn=True,
        respawn_delay=5,
    )

    configure = RegisterEventHandler(OnProcessStart(
        target_action=node,
        on_start=[EmitEvent(event=ChangeState(
            lifecycle_node_matcher=matches_action(node),
            transition_id=Transition.TRANSITION_CONFIGURE))]))

    activate = RegisterEventHandler(OnStateTransition(
        target_lifecycle_node=node, start_state='configuring', goal_state='inactive',
        entities=[EmitEvent(event=ChangeState(
            lifecycle_node_matcher=matches_action(node),
            transition_id=Transition.TRANSITION_ACTIVATE))]))

    # no shutdown transition from launch: it fires while launch is tearing down ("cannot use
    # Destroyable"); on Ctrl-C the node closes the port in its destructor.

    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=os.path.join(share, 'params', 'fximu2.yaml')),
        node, configure, activate,
    ])
