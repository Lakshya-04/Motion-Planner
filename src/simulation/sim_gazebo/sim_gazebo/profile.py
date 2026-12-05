"""Profile access for the Gazebo backend, on top of the shared reader.

The profile YAML is read and validated by `mobile_manipulator_description.profile` (the same
reader every other node uses), so a profile means the same thing here: `lift: null` is a chain
without a lift joint and a missing home entry is an error, not 0. These helpers only add what is
specific to this package.
"""
from mobile_manipulator_description.profile import (  # noqa: F401  (re-exported)
    Profile, ProfileError, load_profile, parse_profile)


def xacro_mappings(profile, hardware='gazebo'):
    """The profile's xacro arguments as xacro mappings, with the hardware backend set."""
    args = profile.xacro_mappings()
    args['hardware'] = hardware
    return args


def controlled_joints(profile):
    """Actuated joints in the order every controller here uses (lift first when there is one)."""
    return list(profile.joints)


def frames(profile):
    f = profile.frames
    return {'base': f['base'], 'tcp': f['tcp'], 'tool_mount': f['tool_mount'],
            'world_base': f['world_base']}


def home_positions(profile):
    """Home pose in controlled_joints order."""
    return list(profile.home_positions)


def cartesian_tracking_overrides(base, joints, profile):
    """Apply the profile to cartesian_tracking_controller's own yaml (dict, edited in place and returned).

    The kinematics tip is the flange; the flange -> tcp offset is the profile's `tcp_xyz` / `tcp_rpy` xacro
    argument (the Gazebo tool sits on ft_sensor_link, zero offset from the flange), given as `tool.xyz` / `tool.rpy`.
    """
    p = base['cartesian_tracking_controller']['ros__parameters']
    args = profile.xacro_mappings()
    p['joints'] = list(joints)
    p['kinematics']['base'] = profile.frames['base']
    p['kinematics']['tip'] = profile.frames.get('flange', 'arm_flange_link')
    p['tool']['xyz'] = [float(v) for v in str(args.get('tcp_xyz', '0 0 0')).split()]
    p['tool']['rpy'] = [float(v) for v in str(args.get('tcp_rpy', '0 0 0')).split()]
    return base


def trajectory_reference_bridge_overrides(base, ct_params):
    """trajectory_reference_bridge's own yaml (dict, edited in place and returned) with the chain and tool offset of the
    cartesian_tracking_controller parameters `ct_params` (its `ros__parameters`): the bridge must use the very same
    joints, kinematics base / tip and flange -> tcp offset as the controller."""
    p = base['trajectory_reference_bridge']['ros__parameters']
    p['joints'] = list(ct_params['joints'])
    p['kinematics']['base'] = ct_params['kinematics']['base']
    p['kinematics']['tip'] = ct_params['kinematics']['tip']
    p['tool'] = {'xyz': list(ct_params['tool']['xyz']), 'rpy': list(ct_params['tool']['rpy'])}
    return base


def arm_joints(profile):
    """The arm joints only (no lift): what an effort-commanded arm controller owns."""
    return list(profile.arm_joints)


def joint_effort_limits(urdf_xml, joints):
    """Effort limit of each joint in `joints`, read from the URDF string. Raises ValueError for a joint with no
    `<limit effort=...>` (a torque limit must come from the description, never a guess)."""
    import xml.etree.ElementTree as ET
    root = ET.fromstring(urdf_xml)
    out = []
    for name in joints:
        j = root.find(f"joint[@name='{name}']")
        lim = j.find('limit') if j is not None else None
        if lim is None or lim.get('effort') is None:
            raise ValueError(f'joint {name} has no effort limit in the description')
        out.append(float(lim.get('effort')))
    return out


def joint_impedance_overrides(base, arm, effort_limits, profile):
    """joint_impedance_controller's own yaml (dict, edited in place and returned) for this robot's arm joints.

    `joints` and `effort_limits` come from the description. The example `kp` / `kd` are kept when they already have
    one value per arm joint; otherwise they are derived from the effort limits (kp = 3 x effort, kd = 0.3 x effort,
    the ratios of the example gains). The posture term stays off unless the yaml enables it; when it is on, the
    kinematics chain is the arm only (arm_base -> flange) so the Jacobian has one column per commanded joint.
    """
    p = base['joint_impedance_controller']['ros__parameters']
    n = len(arm)
    p['joints'] = list(arm)
    p['effort_limits'] = [float(e) for e in effort_limits]
    for key, ratio in (('kp', 3.0), ('kd', 0.3)):
        if len(p.get(key, [])) != n:
            p[key] = [ratio * float(e) for e in effort_limits]
    p['bias'] = {**p.get('bias', {}), 'source': 'none'}   # nothing publishes a bias in this sim yet
    kin = p.setdefault('kinematics', {})
    kin['base'] = profile.frames['arm_base']
    kin['tip'] = profile.frames['flange']
    post = p.get('posture', {})
    if post.get('enabled'):
        for key in ('kp', 'kd'):
            if len(post.get(key, [])) != n:
                post[key] = [0.1 * float(e) for e in effort_limits] if key == 'kp' else [0.0] * n
        if len(post.get('q', [])) != n:
            post['q'] = [float(profile.home[j]) for j in arm]
    return base
