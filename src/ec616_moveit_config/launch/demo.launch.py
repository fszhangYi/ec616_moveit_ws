"""EC616 MoveIt2 demo (ROS2 Foxy): RSP + bridge + move_group + fake Execute + optional RViz.

Fake execution uses MoveIt SimpleControllerManager → /fake_arm_controller/follow_joint_trajectory
(served by ec616_fake_traj_controller.py). No URDF / ros2_control changes; frontend URDF untouched.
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

    # Prefer Y-mirrored URDF so RViz matches arm-planner viz.mirror_y (left-right).
    # Original CAD export remains at urdf/ec616.urdf for reference.
    share_desc = get_package_share_directory(pkg_desc)
    urdf_mirror = os.path.join(share_desc, "urdf", "ec616_mirror_y.urdf")
    urdf_orig = os.path.join(share_desc, "urdf", "ec616.urdf")
    urdf_path = urdf_mirror if os.path.isfile(urdf_mirror) else urdf_orig
    with open(urdf_path, "r", encoding="utf-8") as f:
        robot_description = {"robot_description": f.read()}
    print(f"[ec616_moveit_config] robot_description <= {urdf_path}")

    robot_description_semantic = {
        "robot_description_semantic": load_file(pkg_cfg, "config/ec616.srdf")
    }

    kinematics_yaml = load_yaml(pkg_cfg, "config/kinematics.yaml")
    joint_limits_yaml = load_yaml(pkg_cfg, "config/joint_limits.yaml")
    ompl_yaml = load_yaml(pkg_cfg, "config/ompl_planning.yaml")
    moveit_controllers_yaml = load_yaml(pkg_cfg, "config/moveit_controllers.yaml")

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

    trajectory_execution = {
        "moveit_manage_controllers": True,
        "trajectory_execution.allowed_execution_duration_scaling": 1.5,
        "trajectory_execution.allowed_goal_duration_margin": 1.0,
        "trajectory_execution.allowed_start_tolerance": 0.05,
    }
    moveit_controllers = {
        "moveit_simple_controller_manager": moveit_controllers_yaml,
        "moveit_controller_manager": "moveit_simple_controller_manager/MoveItSimpleControllerManager",
    }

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
            trajectory_execution,
            moveit_controllers,
            planning_scene_monitor_parameters,
            {
                "allow_trajectory_execution": True,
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

    # Controllable joint publisher: Arm Planner sync + fake Execute both push here.
    joint_state_publisher = Node(
        package="ec616_moveit_config",
        executable="ec616_joint_state_bridge.py",
        name="ec616_joint_state_bridge",
        output="log",
        parameters=[{"rate": 30.0}],
    )

    fake_traj_controller = Node(
        package="ec616_moveit_config",
        executable="ec616_fake_traj_controller.py",
        name="ec616_fake_traj_controller",
        output="log",
    )

    path_latch = Node(
        package="ec616_moveit_config",
        executable="ec616_path_latch.py",
        name="ec616_path_latch",
        output="log",
    )

    # Empty/default RViz shows nothing — always load MoveIt EC616 display config.
    rviz_config = os.path.join(
        get_package_share_directory(pkg_cfg), "launch", "moveit.rviz"
    )
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=["-d", rviz_config],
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
            fake_traj_controller,
            path_latch,
            move_group_node,
            rviz_node,
        ]
    )
