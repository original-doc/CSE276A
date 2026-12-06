"""HW5 run: perception (12 tags outside the arena) + motor_control + hw5_cover.

ros2 launch robot_control hw5_launch.py [dry_run:=true] [max_lanes:=3]
    [floor:=study_wood2_hw2_ext] [tag_z_sign:=1] [settle_s:=0.5]
"""
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler, Shutdown,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

PASSED = {      # launch argument -> default, passed to hw5_cover as a parameter (as HW4)
    'dry_run': 'false',
    'max_lanes': '0',
    'floor': 'study_wood2_hw2_ext',
    'tag_z_sign': '1',
    'settle_s': '0.5',     # robot run 11-30: 1.0 s x 468 steps = 8 min of waiting
}


def generate_launch_description():
    args = [DeclareLaunchArgument(k, default_value=v) for k, v in PASSED.items()]
    share = FindPackageShare('robot_control')
    perception = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [share, 'launch', 'hw2_perception_launch.py'])),
        launch_arguments={'apriltag_config': PathJoinSubstitution(
            [share, 'config', 'hw5', 'apriltag.yaml'])}.items())
    motor_node = Node(
        package='robot_control', executable='motor_control', name='motor_controller_node',
        output='screen', emulate_tty=True)
    cover_node = Node(
        package='robot_control', executable='hw5_cover', name='hw5_cover',
        output='screen', emulate_tty=True,
        parameters=[{k: LaunchConfiguration(k) for k in PASSED}])
    # Bring everything down when the run ends or a node dies.
    shutdown_handlers = [
        RegisterEventHandler(OnProcessExit(
            target_action=node, on_exit=[Shutdown(reason=f'{name} exited')]))
        for node, name in ((cover_node, 'hw5_cover'), (motor_node, 'motor_control'))
    ]
    return LaunchDescription([*args, perception, motor_node, cover_node, *shutdown_handlers])
