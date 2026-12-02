"""Launches manipulation_manager_node with this robot's MoveIt parameters.

The node's MoveGroupInterface reads robot_description, the semantic description and kinematics
off its own node's parameters, so it needs the same parameters move_group gets; they come from
mobile_manipulator_moveit_config's shared builder, as in motion_planner_moveit's
coverage_pass_demo.launch.py. Frame and planning-group names come from the profile.

    ros2 launch manipulation_manager manipulation_manager.launch.py
    ros2 launch manipulation_manager manipulation_manager.launch.py profile:=panda_telescopic
    ros2 launch manipulation_manager manipulation_manager.launch.py safety_chain:=true   # also start safety_chain_node

safety_chain:=true (default false) includes safety_monitor's safety_chain.launch.py with
safety_monitor/config/safety_chain.yaml. Observe it with `ros2 topic echo /safety_chain/state`; the manager
does not subscribe to it. Not a certified safety function (docs/safety_chain.md).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from mobile_manipulator_moveit_config import build_moveit_config, resolve_profile


def _node(context):
    arm = LaunchConfiguration("arm").perform(context) or None
    profile = LaunchConfiguration("profile").perform(context) or None
    hardware = LaunchConfiguration("hardware").perform(context)
    moveit_config = build_moveit_config(arm, hardware=hardware, profile=profile)
    params_file = LaunchConfiguration("params_file").perform(context)
    return [Node(
        package="manipulation_manager",
        executable="manipulation_manager_node",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            {"use_sim_time": LaunchConfiguration("use_sim_time").perform(context).lower() == "true"},
            {"planning_pipelines.pipeline_names": ["ompl"]},
            {"profile": resolve_profile(arm, profile).name},
            # seed-preferring IK in the backend: 0 = one plain solve (see coverage_pass_demo.launch.py)
            {"ik_extra_seeds": int(LaunchConfiguration("ik_seeds").perform(context))},
        ] + ([params_file] if params_file else []),  # last, so it can override anything above
    )]


def _safety_chain():
    share = FindPackageShare("safety_monitor")  # resolved only when the condition is true
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([share, "launch", "safety_chain.launch.py"])),
        launch_arguments={"params_file": PathJoinSubstitution([share, "config", "safety_chain.yaml"]),
                          "use_sim_time": LaunchConfiguration("use_sim_time")}.items(),
        condition=IfCondition(LaunchConfiguration("safety_chain")))


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("safety_chain", default_value="false",
                              description="also start safety_monitor's safety_chain_node (opt-in, not certified)"),
        DeclareLaunchArgument("arm", default_value="",
                              description="arm name; picks the matching profile when `profile` is empty"),
        DeclareLaunchArgument("profile", default_value="",
                              description="robot profile (default ur10e_telescopic)"),
        DeclareLaunchArgument("ik_seeds", default_value="0", description="extra perturbed-seed IK solves (0 = off)"),
        DeclareLaunchArgument("hardware", default_value="mock",
                              description="MoveIt hardware mode (mock; jtac_mock for the sims' JTAC controller)"),
        DeclareLaunchArgument("use_sim_time", default_value="true",
                              description="false for the MuJoCo sim, which does not publish /clock"),
        DeclareLaunchArgument("params_file", default_value="",
                              description="YAML of manager parameters (wall_direction, base_check, ...), applied last"),
        OpaqueFunction(function=_node),
        _safety_chain(),
    ])
