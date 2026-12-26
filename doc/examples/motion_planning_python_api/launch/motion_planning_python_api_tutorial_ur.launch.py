"""
A launch file for running the motion planning Python API tutorial with a UR robot.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder


def launch_setup(context, *args, **kwargs):
    ur_type = LaunchConfiguration("ur_type")
    robot_ip = LaunchConfiguration("robot_ip")
    use_mock_hardware = LaunchConfiguration("use_mock_hardware")
    safety_limits = LaunchConfiguration("safety_limits")
    safety_pos_margin = LaunchConfiguration("safety_pos_margin")
    safety_k_position = LaunchConfiguration("safety_k_position")
    use_sim_time = LaunchConfiguration("use_sim_time")
    launch_rviz = LaunchConfiguration("launch_rviz")

    ur_type_str = ur_type.perform(context)
    robot_ip_str = robot_ip.perform(context)
    use_mock_hardware_str = use_mock_hardware.perform(context)
    safety_limits_str = safety_limits.perform(context)
    safety_pos_margin_str = safety_pos_margin.perform(context)
    safety_k_position_str = safety_k_position.perform(context)

    moveit_config = (
        MoveItConfigsBuilder(robot_name="ur", package_name="ur_moveit_config")
        .robot_description(
            file_path=os.path.join(
                get_package_share_directory("ur_robot_driver"),
                "urdf",
                "ur.urdf.xacro",
            ),
            mappings={
                "name": "ur",
                "ur_type": ur_type_str,
                "robot_ip": robot_ip_str,
                "use_mock_hardware": use_mock_hardware_str,
                "safety_limits": safety_limits_str,
                "safety_pos_margin": safety_pos_margin_str,
                "safety_k_position": safety_k_position_str,
            },
        )
        .robot_description_semantic(
            file_path=os.path.join("srdf", "ur.srdf.xacro"),
            mappings={"name": "ur"},
        )
        .planning_pipelines(
            default_planning_pipeline="ompl",
            pipelines=["ompl", "chomp", "pilz_industrial_motion_planner"],
        )
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .moveit_cpp(
            file_path=os.path.join(
                get_package_share_directory("moveit2_tutorials"),
                "config",
                "motion_planning_python_api_tutorial.yaml",
            )
        )
        .to_moveit_configs()
    )

    moveit_dict = moveit_config.to_dict()
    moveit_dict["use_sim_time"] = use_sim_time
    # Ensure joint_trajectory_controller is the default controller across Jazzy,
    # Lyrical, and Rolling (on Jazzy scaled_joint_trajectory_controller is the
    # default; on Lyrical/Rolling joint_trajectory_controller has default: false).
    scm = moveit_dict.get("moveit_simple_controller_manager", {})
    if "scaled_joint_trajectory_controller" in scm:
        scm["scaled_joint_trajectory_controller"]["default"] = False
    if "joint_trajectory_controller" in scm:
        scm["joint_trajectory_controller"]["default"] = True

    ur_control_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("ur_robot_driver"), "launch", "ur_control.launch.py"]
            )
        ),
        launch_arguments={
            "ur_type": ur_type,
            "robot_ip": robot_ip,
            "use_mock_hardware": use_mock_hardware,
            "safety_limits": safety_limits,
            "safety_pos_margin": safety_pos_margin,
            "safety_k_position": safety_k_position,
            "initial_joint_controller": "joint_trajectory_controller",
            "launch_rviz": "false",
        }.items(),
    )

    moveit_py_node = Node(
        name="moveit_py",
        package="moveit2_tutorials",
        executable="motion_planning_python_api_tutorial_ur.py",
        output="both",
        parameters=[moveit_dict],
    )

    rviz_config_file = PathJoinSubstitution(
        [FindPackageShare("ur_moveit_config"), "config", "moveit.rviz"]
    )
    rviz_node = Node(
        package="rviz2",
        condition=IfCondition(launch_rviz),
        executable="rviz2",
        name="rviz2_moveit",
        output="log",
        arguments=["-d", rviz_config_file],
        remappings=[
            ("/monitored_planning_scene", "/moveit_cpp/monitored_planning_scene"),
        ],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.planning_pipelines,
            moveit_config.joint_limits,
            {"use_sim_time": use_sim_time},
        ],
    )

    return [ur_control_launch, moveit_py_node, rviz_node]


def generate_launch_description():
    declared_arguments = [
        DeclareLaunchArgument(
            "ur_type",
            default_value="ur5",
            description="Type/series of used UR robot.",
            choices=["ur3", "ur3e", "ur5", "ur5e", "ur10", "ur10e", "ur16e"],
        ),
        DeclareLaunchArgument(
            "robot_ip",
            default_value="xxx.yyy.zzz.www",
            description="IP address by which the robot can be reached (ignored when use_mock_hardware:=true).",
        ),
        DeclareLaunchArgument(
            "use_mock_hardware",
            default_value="true",
            description="Start robot with mock hardware mirroring command to its states.",
        ),
        DeclareLaunchArgument(
            "safety_limits",
            default_value="true",
            description="Enables the safety limits controller if true.",
        ),
        DeclareLaunchArgument(
            "safety_pos_margin",
            default_value="0.15",
            description="Margin to lower and upper limits in the safety controller.",
        ),
        DeclareLaunchArgument(
            "safety_k_position",
            default_value="20",
            description="k-position factor in the safety controller.",
        ),
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
            description="Make MoveIt use simulation time.",
        ),
        DeclareLaunchArgument(
            "launch_rviz",
            default_value="true",
            description="Launch RViz?",
        ),
    ]

    return LaunchDescription(
        declared_arguments + [OpaqueFunction(function=launch_setup)]
    )
