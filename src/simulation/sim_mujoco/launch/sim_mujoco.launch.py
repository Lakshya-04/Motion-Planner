"""Headless MuJoCo simulation of the mobile manipulator under ros2_control (hardware:=mujoco).

Steps: render the robot URDF from the profile, generate the MJCF (plus the wall world when `scene`
is given), render robot_description with hardware:=mujoco, then start controller_manager (with the
MuJoCo plugin), robot_state_publisher, joint_state_broadcaster and one trajectory controller named
`combined_arm_lift_controller` (the name MoveIt's controller config already uses).

    ros2 launch sim_mujoco sim_mujoco.launch.py profile:=ur10e_telescopic
    ros2 launch sim_mujoco sim_mujoco.launch.py scene:=/path/wall_scene.json scene_offset:="0.6 0 0 0"
    ros2 launch sim_mujoco sim_mujoco.launch.py controller:=jtac      # compliant controller
    ros2 launch sim_mujoco sim_mujoco.launch.py viewer:=true          # optional, needs a display
    ros2 launch sim_mujoco sim_mujoco.launch.py controller:=jtac conditioner:=true   # contact path

arm_controller:=cartesian_tracking  starts cartesian_tracking_controller (spawned under its own name) instead of
                 the trajectory controller, from its own yaml with joints, chain (base -> flange) and the
                 flange -> tcp offset taken from the profile; default off (arm_controller empty). Also starts
                 trajectory_reference_bridge (/trajectory_reference_bridge/follow_joint_trajectory, joint
                 trajectory -> reference_pose / reference_twist); no force regulation in this path.
controller:=jtc  joint_trajectory_controller (position command; default)
controller:=jtac compliant_trajectory_controller/JtacController from the repo's own
                 jtac_controller.yaml, with the joint names, kinematics chain, F/T sensor name and
                 frames overridden for this robot; it reads `ft_sensor` from this plugin. That is the
                 raw wrench at tool_mount_link, so the sensor frame is the mount and the tool weight
                 is compensated through JTAC's gravity_compensation (CoG from the URDF). The lever
                 arm to the TCP and the bias are not removed: engage force axes only. With
                 conditioner:=true it reads `ft_sensor_tcp` (the conditioned contact wrench at the
                 TCP) instead, with the sensor frame at the TCP and no gravity compensation, because
                 the conditioner already removed the tool weight.

depth_sensor:=true adds a simulated depth sensor (ray-cast, MuJoCo mj_multiRay against the scene, not the
                 robot) on the root link at depth_sensor_pose "x y z roll pitch yaw" (x forward): the plugin
                 publishes sensor_msgs/PointCloud2 on /depth_sensor/points in frame depth_sensor_link
                 and this launch file adds the static TF <root frame> -> depth_sensor_link. Off by
                 default: the MJCF is then unchanged.

platform:=<profile or base name> takes the lidar and depth mounts, the lidar range, FOV, rate and noise, the depth rate
                 and the sensor frame names from the platform's sensors: suite (docs/base_catalog.md); the lidar_* and
                 depth_sensor_* arguments still override it. It switches nothing on: lidar:=true / depth_sensor:=true do.

lidar:=true adds a simulated 2D lidar (ray-cast against the scene, not the robot) on the root link at lidar_pose
                 "x y z roll pitch yaw" (default: base front, 0.2 m up): the plugin publishes sensor_msgs/LaserScan on
                 /scan in frame lidar_link and this launch file adds the static TF <root frame> -> lidar_link.
                 Default 270 degrees, 0.5 degree steps, 0.05 to 10 m, 10 Hz (lidar_* arguments). Off by default.

imu:=true starts sim_imu_node (base_localisation): an IMU derived from the base odometry twist (gyro z = yaw rate,
                 accelerometer from the twist derivative plus gravity; no orientation) on /imu in frame imu_link, plus the
                 static TF <root frame> -> imu_link at imu_pose. Needs base_motion:=true. Noise and bias are off
                 (imu_gyro_noise, imu_gyro_bias, imu_accel_noise, imu_accel_bias). Off by default.

localisation:=true starts the robot_localization EKF of base_localisation on /odom, /imu (and /scan with
                 localisation_scan_match:=true) -> /odometry/filtered and TF odom -> base_footprint. Needs base_motion:=true
                 and odom_realism on (the EKF then owns the TF). Off by default.

base_motion:=true adds a planar base (three joints under base_footprint, stiff position hold): send
                 geometry_msgs/Twist on /cmd_vel (body frame; vy ignored for diff / skid profiles,
                 limited to the profile's max velocities, zero after 0.5 s without a command); the plugin
                 publishes nav_msgs/Odometry on /odom and TF odom -> base_footprint. Wheels stay visual.

conditioner:=true also starts the ft_conditioner node (raw /sim_mujoco/ft_raw -> contact wrench at
                 tcp_link on /ft_conditioner/wrench_conditioned, which the description's second
                 ros2_control block `ft_conditioned_bridge` exports as the sensor `ft_sensor_tcp`).
                 It starts uncalibrated (payload 0): call /ft_conditioner/capture_pose in several
                 poses and /ft_conditioner/identify, or pass payload_mass_kg / payload_cog.
"""
import math
import os
import tempfile

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from mobile_manipulator_description.sensor_suite import DEPTH_ARGS, LIDAR_ARGS, resolve_sensor_args
from sim_mujoco.sim_noise import parse_sim_noise
from sim_mujoco.generate import (cartesian_tracking_overrides, command_joints, generate, jtac_overrides, load_profile, render_urdf,
                                 tool_payload, trajectory_reference_bridge_overrides)

CONTROLLER_NAME = 'combined_arm_lift_controller'
CT_CONTROLLER_NAME = 'cartesian_tracking_controller'
FT_SENSOR = 'ft_sensor'
FT_SENSOR_CONDITIONED = 'ft_sensor_tcp'


def _jtc_params(joints, update_rate):
    return {
        'controller_manager': {'ros__parameters': {
            'update_rate': update_rate,
            CONTROLLER_NAME: {'type': 'joint_trajectory_controller/JointTrajectoryController'},
            'joint_state_broadcaster': {'type': 'joint_state_broadcaster/JointStateBroadcaster'},
        }},
        CONTROLLER_NAME: {'ros__parameters': {
            'joints': joints,
            'command_interfaces': ['position'],
            'state_interfaces': ['position', 'velocity'],
            'allow_nonzero_velocity_at_trajectory_end': True,
            'constraints': {'stopped_velocity_tolerance': 0.05, 'goal_time': 2.0},
        }},
    }


def _jtac_params(joints, update_rate, robot_description, profile, ft_sensor=FT_SENSOR,
                 conditioned=False):
    base = yaml.safe_load(open(os.path.join(
        get_package_share_directory('compliant_trajectory_controller'), 'config',
        'jtac_controller.yaml')))
    base['controller_manager']['ros__parameters']['update_rate'] = update_rate
    frames = profile.get('frames', {})
    mass, cog = tool_payload(robot_description, frames.get('tool_mount', 'tool_mount_link'))
    if conditioned:
        # The conditioner already moved the wrench to the TCP and removed the tool weight.
        frames = dict(frames, tool_mount=frames.get('tcp', 'tcp_link'))
        mass, cog = 0.0, (0.0, 0.0, 0.0)
    return jtac_overrides(base, joints, robot_description, frames, ft_sensor, mass, cog)


def _cartesian_tracking_params(joints, update_rate, profile):
    """cartesian_tracking_controller's own yaml with this robot's joints, chain and tool offset (opt-in)."""
    cfg = yaml.safe_load(open(os.path.join(
        get_package_share_directory('cartesian_tracking_controller'), 'config',
        'cartesian_tracking_controller.yaml')))
    cartesian_tracking_overrides(cfg, joints, profile.get('frames', {}), profile['robot'].get('xacro_args', {}))
    return {
        'controller_manager': {'ros__parameters': {
            'update_rate': update_rate,
            CT_CONTROLLER_NAME: {'type': 'cartesian_tracking_controller/CartesianTrackingController'},
            'joint_state_broadcaster': {'type': 'joint_state_broadcaster/JointStateBroadcaster'},
        }},
        **cfg,
    }


def _bridge_params(ct_params):
    """trajectory_reference_bridge's yaml with the controller's chain and tool offset (the manager's action server)."""
    cfg = yaml.safe_load(open(os.path.join(
        get_package_share_directory('trajectory_reference_bridge'), 'config', 'trajectory_reference_bridge.yaml')))
    trajectory_reference_bridge_overrides(cfg, ct_params[CT_CONTROLLER_NAME]['ros__parameters'])
    return cfg['trajectory_reference_bridge']['ros__parameters']


def _setup(context, *args, **kwargs):
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    profile = load_profile(arg('profile'))
    joints = command_joints(profile)
    out_dir = arg('out_dir') or tempfile.mkdtemp(prefix='sim_mujoco_')
    scene = arg('scene') or None
    offset = [float(v) for v in arg('scene_offset').split()]

    want_depth, want_lidar = arg('depth_sensor') == 'true', arg('lidar') == 'true'
    sv = resolve_sensor_args({k: arg(k) for k in LIDAR_ARGS + DEPTH_ARGS}, arg('platform'), want_lidar, want_depth)
    depth = None
    if want_depth:
        pose = [float(v) for v in sv['depth_sensor_pose'].split()]
        if len(pose) != 6:
            raise ValueError('depth_sensor_pose needs "x y z roll pitch yaw"')
        depth = dict(pos=pose[:3], rpy=pose[3:], noise_std=float(sv['depth_sensor_noise_m']),
                     rate_hz=float(sv['depth_sensor_rate_hz']))
        os.environ['SIM_MUJOCO_DEPTH_FRAME'] = sv['depth_sensor_frame']
    lidar = None
    if want_lidar:
        pose = [float(v) for v in sv['lidar_pose'].split()]
        if len(pose) != 6:
            raise ValueError('lidar_pose needs "x y z roll pitch yaw"')
        lidar = dict(pos=pose[:3], rpy=pose[3:], angle_min=math.radians(float(sv['lidar_angle_min_deg'])),
                     angle_max=math.radians(float(sv['lidar_angle_max_deg'])),
                     angle_increment=math.radians(float(sv['lidar_angle_increment_deg'])),
                     range_min=float(sv['lidar_range_min_m']), range_max=float(sv['lidar_range_max_m']),
                     rate_hz=float(sv['lidar_rate_hz']), noise_std=float(sv['lidar_noise_m']),
                     dropout=float(arg('lidar_dropout')), seed=int(arg('lidar_seed')))
        os.environ['SIM_MUJOCO_LIDAR_FRAME'] = sv['lidar_frame']
    gravity_comp = arg('gravity_comp')
    if gravity_comp not in ('mujoco', 'core', 'none'):
        raise ValueError("gravity_comp must be mujoco, core or none")
    # mujoco: free per-body gravcomp (default). core: gravity_core feed-forward. none: PD only.
    os.environ['SIM_MUJOCO_GRAVITY_FF'] = 'true' if gravity_comp == 'core' else 'false'
    imu = arg('imu') == 'true'
    localise = arg('localisation') == 'true'
    if imu and arg('base_motion') != 'true':
        raise ValueError('imu:=true needs base_motion:=true (the IMU is derived from the base odometry)')
    if localise and not (arg('base_motion') == 'true' and arg('odom_realism') != 'off'):
        raise ValueError('localisation:=true needs base_motion:=true and odom_realism:=good|typical|poor '
                         '(with truth odometry there is nothing to filter)')
    if localise and arg('localisation_scan_match') == 'true' and lidar is None:
        raise ValueError('localisation_scan_match:=true needs lidar:=true')
    mjcf, skipped = generate(profile, render_urdf(profile), out_dir, scene=scene,
                             scene_offset=tuple(offset),
                             base_motion=arg('base_motion') == 'true', depth_sensor=depth, lidar=lidar,
                             gravcomp=gravity_comp == 'mujoco')
    for s in skipped:
        print(f'[sim_mujoco] skipped scene object {s}')
    print(f'[sim_mujoco] MJCF: {mjcf}')

    os.environ['SIM_MUJOCO_MJCF'] = str(mjcf)
    for key, value in parse_sim_noise(arg('sim_noise')).items():
        os.environ[key] = value
    xacro_file = os.path.join(get_package_share_directory('mobile_manipulator_description'),
                              'urdf', 'mobile_manipulator.urdf.xacro')
    mappings = {k: str(v) for k, v in profile['robot'].get('xacro_args', {}).items()}
    mappings['hardware'] = 'mujoco'
    description = xacro.process_file(xacro_file, mappings=mappings).toxml()
    robot_description = {'robot_description': ParameterValue(description, value_type=str)}

    update_rate = int(arg('update_rate'))
    # arm_controller:=cartesian_tracking is the opt-in alternative; empty keeps `controller` (jtc | jtac) as before
    arm_controller = arg('arm_controller') or arg('controller')
    if arm_controller not in ('jtc', 'jtac', 'cartesian_tracking'):
        raise ValueError('arm_controller must be jtac or cartesian_tracking (or empty to use controller:=jtc|jtac)')
    cartesian = arm_controller == 'cartesian_tracking'
    ctl_name = CT_CONTROLLER_NAME if cartesian else CONTROLLER_NAME
    jtac = arm_controller == 'jtac'
    conditioner = arg('conditioner') == 'true'
    params = (_jtac_params(joints, update_rate, description, profile,
                           FT_SENSOR_CONDITIONED if conditioner else FT_SENSOR,
                           conditioned=conditioner) if jtac
              else _cartesian_tracking_params(joints, update_rate, profile) if cartesian
              else _jtc_params(joints, update_rate))
    fd, params_file = tempfile.mkstemp(prefix='sim_mujoco_controllers_', suffix='.yaml')
    with os.fdopen(fd, 'w') as f:
        yaml.safe_dump(params, f)
    # robot_description must also be a parameter of the JTAC node itself, see jtac_controller.yaml
    controller_args = ['--param-file', params_file] if (jtac or cartesian) else []

    depth_real = arg('depth_realism') != 'off' and depth is not None
    control_node = Node(package='controller_manager', executable='ros2_control_node',
                        parameters=[robot_description, params_file], output='screen',
                        remappings=[('/depth_sensor/points', '/depth_sensor/points_truth')] if depth_real else [])
    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               parameters=[robot_description], output='screen')
    jsb = Node(package='controller_manager', executable='spawner',
               arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
               output='screen')
    controller = Node(package='controller_manager', executable='spawner',
                      arguments=[ctl_name, '--controller-manager', '/controller_manager',
                                 *controller_args],
                      output='screen')
    viewer = Node(package='sim_mujoco', executable='viewer.py',
                  arguments=[str(mjcf), *joints], condition=IfCondition(LaunchConfiguration('viewer')),
                  output='screen')
    nodes = [control_node, rsp, jsb,
             RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[controller])), viewer]
    if cartesian:
        # serves the manager's follow_joint_trajectory action and feeds the controller's reference topics; accepts
        # and ignores the admittance parameter and target force (no force regulation in this path)
        nodes.append(Node(package='trajectory_reference_bridge', executable='trajectory_reference_bridge_node',
                          name='trajectory_reference_bridge', output='screen',
                          parameters=[_bridge_params(params), robot_description]))
    # the same RViz window as the Gazebo sim (mp_rviz view.launch.py); this sim runs on wall time, so use_sim_time false
    # on by default; skipped (not failed) when no display is available, rviz:=false opts out
    if arg('rviz').lower() in ('1', 'true', 'yes') and (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):
        try:
            rviz_launch = os.path.join(get_package_share_directory('mp_rviz'), 'launch', 'view.launch.py')
        except Exception as e:  # mp_rviz not built in this workspace: skip RViz, never fail the sim
            print(f'sim_mujoco: RViz skipped, mp_rviz not found ({e})')
            rviz_launch = None
        if rviz_launch:
            nodes.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(rviz_launch),
                launch_arguments={'profile': arg('rviz_profile'), 'use_sim_time': 'false',
                                  'markers': arg('rviz_markers'), 'scene': arg('rviz_scene'), 'fixed_frame': 'odom',
                                  'scene_frame': 'odom', 'plan_file': arg('rviz_plan_file'),
                                  'wall_scene_json': arg('rviz_wall_scene'),
                                  # the wall geom of the generated MJCF is the wall the sim has; an explicit rviz_wall_scene wins
                                  'wall_mjcf': '' if arg('rviz_wall_scene') or not arg('scene') else str(mjcf),
                                  'moveit_profile': arg('profile')}.items()))
    if arg('base_motion') == 'true':
        # the plugin publishes the base pose as geometry_msgs only; this turns it into /odom and TF
        odom_real = arg('odom_realism') != 'off'   # truth goes to /odom_truth without TF; sim_realism publishes /odom and TF
        nodes.append(Node(package='sim_mujoco', executable='base_odom.py', name='base_odom', output='screen',
                          parameters=[{'base_frame': (profile.get('frames', {}).get('world_base')
                                                      or 'base_footprint'),
                                       'odom_topic': 'odom_truth' if odom_real else 'odom',
                                       'publish_tf': not odom_real}]))
    if depth is not None:
        root_frame = profile.get('frames', {}).get('world_base') or 'base_footprint'
        p, r = depth['pos'], depth['rpy']
        nodes.append(Node(package='tf2_ros', executable='static_transform_publisher', name='depth_sensor_tf',
                          arguments=['--x', str(p[0]), '--y', str(p[1]), '--z', str(p[2]),
                                     '--roll', str(r[0]), '--pitch', str(r[1]), '--yaw', str(r[2]),
                                     '--frame-id', root_frame, '--child-frame-id', sv['depth_sensor_frame']]))
    if lidar is not None:
        root_frame = profile.get('frames', {}).get('world_base') or 'base_footprint'
        p, r = lidar['pos'], lidar['rpy']
        nodes.append(Node(package='tf2_ros', executable='static_transform_publisher', name='lidar_tf',
                          arguments=['--x', str(p[0]), '--y', str(p[1]), '--z', str(p[2]),
                                     '--roll', str(r[0]), '--pitch', str(r[1]), '--yaw', str(r[2]),
                                     '--frame-id', root_frame, '--child-frame-id', sv['lidar_frame']]))
    if imu:
        root_frame = profile.get('frames', {}).get('world_base') or 'base_footprint'
        pose = [float(v) for v in arg('imu_pose').split()]
        if len(pose) != 6:
            raise ValueError('imu_pose needs "x y z roll pitch yaw"')
        nodes.append(Node(package='tf2_ros', executable='static_transform_publisher', name='imu_tf',
                          arguments=['--x', str(pose[0]), '--y', str(pose[1]), '--z', str(pose[2]),
                                     '--roll', str(pose[3]), '--pitch', str(pose[4]), '--yaw', str(pose[5]),
                                     '--frame-id', root_frame, '--child-frame-id', 'imu_link']))
        nodes.append(Node(package='base_localisation', executable='sim_imu_node', name='sim_imu', output='screen',
                          parameters=[{'odom_topic': '/odom_truth' if arg('odom_realism') != 'off' else '/odom',
                                       'gyro_noise': float(arg('imu_gyro_noise')), 'gyro_bias': float(arg('imu_gyro_bias')),
                                       'accel_noise': float(arg('imu_accel_noise')),
                                       'accel_bias': float(arg('imu_accel_bias')),
                                       'seed': int(arg('realism_seed'))}]))
    if localise:
        nodes.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('base_localisation'), 'launch',
                                                       'localisation.launch.py')),
            launch_arguments={'platform': arg('localisation_platform'), 'imu': 'true' if imu else 'false',
                              'scan_match': arg('localisation_scan_match')}.items()))
    if arg('odom_realism') != 'off' or depth_real:
        nodes.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('sim_realism'), 'launch',
                                                       'realism.launch.py')),
            launch_arguments={'odom_realism': arg('odom_realism') if arg('base_motion') == 'true' else 'off',
                              'depth_realism': arg('depth_realism') if depth is not None else 'off',
                              'seed': arg('realism_seed'), 'overrides': arg('realism_overrides'),
                              # the EKF publishes odom -> base_footprint instead when localisation is on
                              'publish_tf': 'false' if localise else 'true'}.items()))
    if conditioner:
        # raw wrench is in tool_mount_link (the sensor frame) and includes the payload weight; sign
        # +1 (the plugin reports the load the tool puts on the sensor); the sensor-to-tcp offset and
        # the sensor's orientation come from TF (robot_state_publisher). base_link is z-up (welded).
        nodes.append(Node(
            package='ft_conditioner', executable='wrench_conditioner_node', name='ft_conditioner',
            output='screen', parameters=[{
                'input_topic': '/sim_mujoco/ft_raw',
                'output_topic': '/ft_conditioner/wrench_conditioned',
                'world_frame': 'base_link',
                'tool_frame': 'tcp_link',
                'sign': 1.0,
                'payload_mass_kg': float(arg('payload_mass_kg')),
                'payload_cog_xyz': [float(v) for v in arg('payload_cog').split()],
            }]))
    if arg('move_group') == 'true':
        # MoveIt for planning only (compute_cartesian_path): the same description the sim runs, execution
        # stays with the controller started above.
        from mobile_manipulator_moveit_config import build_moveit_config
        moveit_config = build_moveit_config(profile=arg('profile'), hardware='jtac_mock',
                                            live_octomap=arg('live_octomap') == 'true')
        nodes.append(Node(package='moveit_ros_move_group', executable='move_group', output='screen',
                          parameters=[moveit_config.to_dict()]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('profile', default_value='ur10e_telescopic',
                              description='profile name or YAML path (config/profiles)'),
        DeclareLaunchArgument('scene', default_value='',
                              description='wall_scene.json / scene_model scene to add as a world'),
        DeclareLaunchArgument('scene_offset', default_value='0 0 0 0',
                              description='scene pose in the robot base frame: "x y z yaw"'),
        DeclareLaunchArgument('controller', default_value='jtc', description='jtc or jtac'),
        DeclareLaunchArgument('arm_controller', default_value='',
                              description='empty = controller:= decides (unchanged). jtac = controller:=jtac. '
                                          'cartesian_tracking = cartesian_tracking_controller (velocity commands, '
                                          'reference_pose topic; starts trajectory_reference_bridge, which serves the '
                                          'follow_joint_trajectory action, no force regulation), opt-in'),
        DeclareLaunchArgument('conditioner', default_value='false',
                              description='start ft_conditioner; with controller:=jtac JTAC then reads '
                                          'the conditioned wrench (sensor ft_sensor_tcp)'),
        DeclareLaunchArgument('payload_mass_kg', default_value='0.0',
                              description='conditioner payload mass; 0 = uncalibrated, use the '
                                          'capture_pose / identify services'),
        DeclareLaunchArgument('payload_cog', default_value='0 0 0',
                              description='conditioner payload centre of gravity in the sensor frame'),
        DeclareLaunchArgument('gravity_comp', default_value='mujoco',
                              description='how the arm and lift are held against gravity: mujoco = free per-body '
                                          'gravcomp (default), core = gravity_core torque feed-forward in the '
                                          'plugin with gravcomp off, none = no compensation (PD sag, for tests)'),
        DeclareLaunchArgument('sim_noise', default_value='',
                              description='opt-in sensor non-idealities of the plugin, "key=value ..." with keys '
                                          'ft_noise_density (N/sqrt(Hz)), ft_bias_walk (N/sqrt(s)), ft_lowpass_hz, '
                                          'ft_delay_ms, ft_quantum, joint_pos_noise (rad), joint_vel_noise (rad/s), '
                                          'control_delay_ms, seed; empty = ideal (docs/sim_vs_real.md)'),
        DeclareLaunchArgument('move_group', default_value='false',
                              description='also start move_group (planning only) for scripted cartesian passes'),
        DeclareLaunchArgument('live_octomap', default_value='false',
                              description='with move_group:=true: MoveIt octomap from the live depth cloud '
                                          '(PointCloudOctomapUpdater on /depth_sensor/points, needs '
                                          'depth_sensor:=true and moveit_ros_perception)'),
        DeclareLaunchArgument('base_motion', default_value='false',
                              description='planar base (x, y, yaw) driven by geometry_msgs/Twist on /cmd_vel '
                                          '(omni or diff per the profile drive_type), odom on /odom and TF '
                                          'odom -> base_footprint; false keeps the base static'),
        DeclareLaunchArgument('platform', default_value='',
                              description='profile or base name whose sensors: suite sets the lidar_* and depth_sensor_* '
                                          'values and frames (explicit arguments still win); empty keeps the defaults. '
                                          'lidar:= and depth_sensor:= still switch the sensors on'),
        DeclareLaunchArgument('depth_sensor', default_value='false',
                              description='simulated ray-cast depth sensor: PointCloud2 on /depth_sensor/points, '
                                          'TF root -> depth_sensor_link; false leaves the MJCF unchanged'),
        DeclareLaunchArgument('depth_sensor_pose', default_value='',
                              description='default 0.1 0 1.15 0 0 0, or from platform: depth sensor mounting in the root link frame: "x y z roll pitch yaw" '
                                          '(x forward, z up)'),
        DeclareLaunchArgument('depth_sensor_noise_m', default_value='',
                              description='default 0.0, or from platform: Gaussian range noise of the depth sensor, m'),
        DeclareLaunchArgument('depth_sensor_rate_hz', default_value='', description='default 5.0, or from platform: depth sensor rate, Hz'),
        DeclareLaunchArgument('lidar', default_value='false',
                              description='simulated 2D ray-cast lidar: LaserScan on /scan, TF root -> lidar_link; '
                                          'false leaves the MJCF unchanged'),
        DeclareLaunchArgument('lidar_pose', default_value='',
                              description='default 0.45 0 0.2 0 0 0, or from platform: lidar mounting in the root link frame: "x y z roll pitch yaw" '
                                          '(x forward, z up; the default is the front edge of the stock footprint)'),
        DeclareLaunchArgument('lidar_angle_min_deg', default_value='', description='default -135.0, or from platform: first ray, degrees'),
        DeclareLaunchArgument('lidar_angle_max_deg', default_value='', description='default 135.0, or from platform: last ray, degrees'),
        DeclareLaunchArgument('lidar_angle_increment_deg', default_value='', description='default 0.5, or from platform: ray spacing, degrees'),
        DeclareLaunchArgument('lidar_range_min_m', default_value='', description='default 0.05, or from platform: lidar minimum range, m'),
        DeclareLaunchArgument('lidar_range_max_m', default_value='', description='default 10.0, or from platform: lidar maximum range, m'),
        DeclareLaunchArgument('lidar_rate_hz', default_value='', description='default 10.0, or from platform: lidar rate, Hz'),
        DeclareLaunchArgument('lidar_noise_m', default_value='', description='default 0.0, or from platform: Gaussian range noise of the lidar, m'),
        DeclareLaunchArgument('lidar_dropout', default_value='0.0',
                              description='probability that a lidar return is lost (NaN), 0..1'),
        DeclareLaunchArgument('lidar_seed', default_value='12345', description='seed of the lidar noise and dropout'),
        DeclareLaunchArgument('imu', default_value='false',
                              description='IMU derived from the base odometry twist on /imu in frame imu_link (needs '
                                          'base_motion:=true); false starts nothing'),
        DeclareLaunchArgument('imu_pose', default_value='0 0 0.1 0 0 0',
                              description='imu_link in the root link frame: "x y z roll pitch yaw"'),
        DeclareLaunchArgument('imu_gyro_noise', default_value='0.0', description='gyro white noise std per sample, rad/s'),
        DeclareLaunchArgument('imu_gyro_bias', default_value='0.0',
                              description='std of the constant gyro bias drawn per axis per run, rad/s'),
        DeclareLaunchArgument('imu_accel_noise', default_value='0.0',
                              description='accelerometer white noise std per sample, m/s^2'),
        DeclareLaunchArgument('imu_accel_bias', default_value='0.0',
                              description='std of the constant accelerometer bias drawn per axis per run, m/s^2'),
        DeclareLaunchArgument('localisation', default_value='false',
                              description='true: robot_localization EKF (base_localisation) -> /odometry/filtered and TF odom -> '
                                          'base_footprint; needs base_motion:=true and odom_realism on'),
        DeclareLaunchArgument('localisation_platform', default_value='omni', description='diff | omni | ackermann'),
        DeclareLaunchArgument('localisation_scan_match', default_value='false',
                              description='true: also fuse lidar scan matching (needs lidar:=true)'),
        DeclareLaunchArgument('odom_realism', default_value='off',
                              description='off|good|typical|poor: wheel-odometry noise from sim_realism (needs base_motion:=true); '
                                          'the sim then publishes /odom_truth and the node /odom + TF (docs/sim_realism.md)'),
        DeclareLaunchArgument('depth_realism', default_value='off',
                              description='off|good|typical|poor: depth noise from sim_realism (needs depth_sensor:=true); '
                                          '/depth_sensor/points is the noisy cloud, the clean one is /depth_sensor/points_truth'),
        DeclareLaunchArgument('realism_seed', default_value='-1', description='sim_realism seed, -1 = random'),
        DeclareLaunchArgument('realism_overrides', default_value='',
                              description='"odom.<field>=<v> depth.<field>=<v>" on top of the sim_realism presets'),
        DeclareLaunchArgument('update_rate', default_value='100', description='control rate, Hz'),
        DeclareLaunchArgument('out_dir', default_value='', description='where to write the MJCF'),
        DeclareLaunchArgument('viewer', default_value='false',
                              description='open the MuJoCo viewer (needs a display and python mujoco)'),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='open the same RViz window as the Gazebo sim (mp_rviz view.launch.py); on by default, skipped without a display, rviz:=false opts out'),
        DeclareLaunchArgument('rviz_profile', default_value='sim_overview', description='mp_rviz profiles/<name>.rviz'),
        DeclareLaunchArgument('rviz_plan_file', default_value='', description='coverage_output.json the manager executes (plan columns)'),
        DeclareLaunchArgument('rviz_wall_scene', default_value='', description='wall_scene.json for the wall display (default: scene)'),
        DeclareLaunchArgument('rviz_markers', default_value='true', description='also start mp_viz_markers.py'),
        DeclareLaunchArgument('rviz_scene', default_value='true', description='also start mp_viz_scene.py (wall, plan columns, stands)'),
        OpaqueFunction(function=_setup),
    ])
