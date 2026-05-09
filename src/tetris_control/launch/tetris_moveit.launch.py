from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_move_group_launch


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder(
        robot_name="fairino5_v6_robot",
        package_name="fairino5_v6_moveit2_config"
    ).to_moveit_configs()

    move_group = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(moveit_config.package_path / 'launch/move_group.launch.py')
        ),
        launch_arguments={
            'moveit_manage_controllers': 'false',
        }.items(),
    )

    motion_control_node = Node(
        package="tetris_control",
        executable="motion_control_node",
        output="screen",
        parameters=[
            moveit_config.robot_description,
        ],
    )

    task_planner_node = Node(
        package="tetris_control",
        executable="task_planner_node",
        output="screen",
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.joint_limits,
        ],
    )

    return LaunchDescription([
        move_group,
        motion_control_node,
        task_planner_node,
    ])
