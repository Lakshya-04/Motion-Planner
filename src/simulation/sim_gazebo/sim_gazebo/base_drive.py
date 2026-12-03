"""Pick the ros2_control drive controller for a profile's base, and build its parameters.

No ROS imports: the launch file and the host tests both use this.

Which standard controller serves which base (ros2_controllers, https://control.ros.org/jazzy/doc/ros2_controllers/doc/controllers_index.html):

  profile `base.drive_type` / `base.modes` entry   controller                                       status
  diff                                              diff_drive_controller/DiffDriveController        standard
  skid (4 wheels, two per side)                     diff_drive_controller/DiffDriveController        standard, slip uncalibrated
  omni (mecanum wheels)                             mecanum_drive_controller/MecanumDriveController  standard
  mode ackermann                                    ackermann_steering_controller/...                standard, front-steer only
  4ws (drive_type), mode crab, mode spin            none                                             no standard controller

diff_drive_controller: https://control.ros.org/jazzy/doc/ros2_controllers/diff_drive_controller/doc/userdoc.html
mecanum_drive_controller: https://control.ros.org/jazzy/doc/ros2_controllers/mecanum_drive_controller/doc/userdoc.html
ackermann_steering_controller: https://control.ros.org/jazzy/doc/ros2_controllers/ackermann_steering_controller/doc/userdoc.html

The description keeps FIXED wheel joints unless its xacro arg `actuated_wheels` is set (actuated_wheels_arg() gives the
value for a kind); the launch sets it when base_controller is used and refuses to spawn the controller if the URDF still
lacks the joints this module names (missing_actuated_joints), e.g. diff_drive on a four-wheel base.
"""
import copy
import os

import yaml

CONTROLLER_NAME = 'base_drive_controller'
CONFIG_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config', 'base_drive')


class BaseDriveError(ValueError):
    pass


# kind -> (config yaml, controller type, wheel joints, steering joints)
KINDS = {
    'diff_drive': ('diff_drive.yaml', 'diff_drive_controller/DiffDriveController', ['l', 'r'], []),
    'skid_steer': ('skid_steer.yaml', 'diff_drive_controller/DiffDriveController', ['fl', 'rl', 'fr', 'rr'], []),
    'mecanum': ('mecanum.yaml', 'mecanum_drive_controller/MecanumDriveController', ['fl', 'fr', 'rl', 'rr'], []),
    'ackermann': ('ackermann.yaml', 'ackermann_steering_controller/AckermannSteeringController',
                  ['rl', 'rr'], ['fl', 'fr']),
}

# profile base.drive_type (and base.modes names from the stand_navigator drive modes) -> kind, or None = no standard one
DRIVE_TYPE_TO_KIND = {'diff': 'diff_drive', 'skid': 'skid_steer', 'omni': 'mecanum', '4ws': None}
MODE_TO_KIND = {'omni': 'mecanum', 'diff_turn_in_place': 'diff_drive', 'skid': 'skid_steer',
                'ackermann': 'ackermann', 'crab': None, 'spin': None}
NO_CONTROLLER_REASON = {
    '4ws': 'four-wheel steering has no standard ros2_controllers controller (ackermann_steering_controller drives '
           'front steering only, no crab or spin); needs a custom controller or the vendor driver',
    'crab': 'crab (all wheels steered together) has no standard ros2_controllers controller',
    'spin': 'spin (in-place rotation with steered wheels) has no standard ros2_controllers controller',
}


def available_kinds():
    return sorted(KINDS)


def resolve_kind(base, mode=''):
    """The controller kind for this base, or None when no standard controller exists.

    mode '' uses base.drive_type; otherwise the mode must be a known mode name, and when the profile lists
    base.modes it must be one of them.
    """
    if mode:
        if mode not in MODE_TO_KIND:
            raise BaseDriveError(f'unknown base drive mode {mode!r} (known: {sorted(MODE_TO_KIND)})')
        listed = base.get('modes')
        if listed:
            names = [m.get('name', m.get('mode')) if isinstance(m, dict) else m for m in listed]
            if mode not in names:
                raise BaseDriveError(f'base mode {mode!r} is not in the profile base.modes {names}')
        return MODE_TO_KIND[mode]
    dt = base.get('drive_type')
    if dt not in DRIVE_TYPE_TO_KIND:
        raise BaseDriveError(f'base.drive_type {dt!r} is not one of {sorted(DRIVE_TYPE_TO_KIND)}')
    return DRIVE_TYPE_TO_KIND[dt]


def required_joints(kind, prefix=''):
    _, _, wheels, steers = KINDS[kind]
    return ([f'{prefix}{n}_wheel_joint' for n in wheels], [f'{prefix}{n}_steer_joint' for n in steers])


def actuated_wheels_arg(kind):
    """Value of the description xacro arg `actuated_wheels` that exposes the joints `kind` needs."""
    if kind not in KINDS:
        raise BaseDriveError(f'unknown controller kind {kind!r} (known: {available_kinds()})')
    return 'steering' if KINDS[kind][3] else 'true'


def load_defaults(kind):
    with open(os.path.join(CONFIG_DIR, KINDS[kind][0])) as f:
        return yaml.safe_load(f)


def _need(base, *keys):
    missing = [k for k in keys if base.get(k) is None]
    if missing:
        raise BaseDriveError(f'profile base {base.get("name")!r} has no {missing}; set them to drive it with ros2_control')
    return [float(base[k]) for k in keys]


def build_params(base, kind, prefix=''):
    """Controller parameters: the yaml defaults for `kind` plus joint names and geometry from the profile base block."""
    if kind not in KINDS:
        raise BaseDriveError(f'unknown controller kind {kind!r} (known: {available_kinds()})')
    params = copy.deepcopy(load_defaults(kind))
    p = params[CONTROLLER_NAME]['ros__parameters']
    wheels, steers = required_joints(kind, prefix)
    if kind in ('diff_drive', 'skid_steer'):
        radius, track = _need(base, 'wheel_radius_m', 'track_m')
        # wheel names: fl/rl (left) and fr/rr (right) for four wheels, l / r for two
        short = [w[len(prefix):].split('_')[0] for w in wheels]
        left = [w for w, n in zip(wheels, short) if n.endswith('l')]
        right = [w for w, n in zip(wheels, short) if n.endswith('r')]
        p.update(left_wheel_names=left, right_wheel_names=right, wheel_separation=track, wheel_radius=radius)
    elif kind == 'mecanum':
        radius, track, wheelbase = _need(base, 'wheel_radius_m', 'track_m', 'wheelbase_m')
        p.update(front_left_wheel_command_joint_name=wheels[0], front_right_wheel_command_joint_name=wheels[1],
                 rear_left_wheel_command_joint_name=wheels[2], rear_right_wheel_command_joint_name=wheels[3],
                 front_left_wheel_state_joint_name=wheels[0], front_right_wheel_state_joint_name=wheels[1],
                 rear_left_wheel_state_joint_name=wheels[2], rear_right_wheel_state_joint_name=wheels[3])
        p['kinematics'].update(wheels_radius=radius,
                               sum_of_robot_center_projection_on_X_Y_axis=(wheelbase + track) / 2.0)
    else:  # ackermann
        radius, track, wheelbase = _need(base, 'wheel_radius_m', 'track_m', 'wheelbase_m')
        p.update(rear_wheels_names=wheels, rear_wheels_state_names=wheels, front_wheels_names=steers,
                 front_wheels_state_names=steers, wheelbase=wheelbase, front_wheel_track=track,
                 rear_wheel_track=track, front_wheels_radius=radius, rear_wheels_radius=radius)
    return params


def select(base, mode='', prefix=''):
    """(kind, controller type, params) for a base, or raise BaseDriveError saying why there is none."""
    kind = resolve_kind(base, mode)
    if kind is None:
        key = mode or base.get('drive_type')
        raise BaseDriveError(f'base {base.get("name")!r}, {key!r}: {NO_CONTROLLER_REASON[key]}')
    return kind, KINDS[kind][1], build_params(base, kind, prefix)


def missing_actuated_joints(urdf_xml, kind, prefix=''):
    """Wheel/steer joints the controller needs that the URDF does not have as continuous/revolute joints."""
    import xml.etree.ElementTree as ET
    # direct children only: the <ros2_control> block has <joint name=...> entries without a type
    joints = {j.get('name'): j.get('type') for j in ET.fromstring(urdf_xml).findall('joint')}
    need = sum(required_joints(kind, prefix), [])
    return [n for n in need if joints.get(n) not in ('continuous', 'revolute')]
