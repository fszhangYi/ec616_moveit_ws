"""EC616 MoveIt2 demo (ROS2 Foxy): RSP + JSP + move_group + optional RViz.

Planning-only first cut — fake execution disabled; use plan_r5_demo.py for OMPL.
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def load_file(package_name, file_path):
    package_path = get_package_share_directory(package_name)
    absolute_file_path = os.path.join(package_path, file_path)
    with open(absolute_file_path, "r", encoding="utf-8") as f:
        return f.read()


def load_yaml(package_name, file_path):
    package_path = get_package_share_directory(package_name)
    absolute_file_path = os.path.join(package_path, file_path)
    with open(absolute_file_path, "r", encoding="utf-8") as f:
        return yaml.safe_load(f)


def generate_launch_description():
    use_rviz_arg = DeclareLaunchArgument(
        "use_rviz", default_value="false", description="Start RViz2 (needs DISPLAY)"
    )
    use_rviz = LaunchConfiguration("use_rviz")

    pkg_desc = "ec616_description"
    pkg_cfg = "ec616_moveit_config"

    urdf_path = os.path.join(get_package_share_directory(pkg_desc), "urdf", "ec616.urdf")
    with open(urdf_path, "r", encoding="utf-8") as f:
        robot_description = {"robot_description": f.read()}

    robot_description_semantic = {
        "robot_description_semantic": load_file(pkg_cfg, "config/ec616.srdf")
    }

    kinematics_yaml = load_yaml(pkg_cfg, "config/kinematics.yaml")
    joint_limits_yaml = load_yaml(pkg_cfg, "config/joint_limits.yaml")
    ompl_yaml = load_yaml(pkg_cfg, "config/ompl_planning.yaml")

    # Skip AddTimeOptimalParameterization: R8 accepts geometric joint path only;
    # TOP often marks a valid OMPL path INVALID_MOTION_PLAN on dense collision re-check.
    ompl_planning_pipeline_config = {
        "move_group": {
            "planning_plugin": "ompl_interface/OMPLPlanner",
            "request_adapters": (
                "default_planner_request_adapters/ResolveConstraintFrames "
                "default_planner_request_adapters/FixWorkspaceBounds "
                "default_planner_request_adapters/FixStartStateBounds "
                "default_planner_request_adapters/FixStartStateCollision "
                "default_planner_request_adapters/FixStartStatePathConstraints"
            ),
            "start_state_max_bounds_error": 0.1,
        }
    }
    ompl_planning_pipeline_config["move_group"].update(ompl_yaml)

    # Planning-only: no trajectory execution / controllers required
    planning_scene_monitor_parameters = {
        "publish_planning_scene": True,
        "publish_geometry_updates": True,
        "publish_state_updates": True,
        "publish_transforms_updates": True,
    }

    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            robot_description,
            robot_description_semantic,
            kinematics_yaml,
            joint_limits_yaml,
            ompl_planning_pipeline_config,
            planning_scene_monitor_parameters,
            {
                "allow_trajectory_execution": False,
                "publish_robot_description_semantic": True,
            },
        ],
    )

    static_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="world_to_base",
        output="log",
        arguments=["0", "0", "0", "0", "0", "0", "world", "base_link"],
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="both",
        parameters=[robot_description],
    )

    # Seed joint states at arm-planner home / start_q (YAML file — Foxy launch
    # rejects empty lists / nested dicts inline).
    jsp_params = os.path.join(
        get_package_share_directory(pkg_cfg), "config", "jsp_params.yaml"
    )
    joint_state_publisher = Node(
        package="joint_state_publisher",
        executable="joint_state_publisher",
        name="joint_state_publisher",
        output="log",
        parameters=[robot_description, jsp_params],
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        parameters=[
            robot_description,
            robot_description_semantic,
            kinematics_yaml,
            ompl_planning_pipeline_config,
        ],
        condition=IfCondition(use_rviz),
    )

    return LaunchDescription(
        [
            use_rviz_arg,
            static_tf,
            robot_state_publisher,
            joint_state_publisher,
            move_group_node,
            rviz_node,
        ]
    )
