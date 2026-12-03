"""Bias torque (gravity plus Coriolis) of a MuJoCo model, for a torque-mode controller.

`mujoco.mj_rne` with `flg_acc=0` is the inverse dynamics at zero joint acceleration, i.e. the generalised force
that holds the current (q, qd) with no extra acceleration: C(q, qd) + g(q). It is the `bias` term of the joint
impedance law in `joint_impedance_core`. Bodies marked `gravcomp` are not in it (MuJoCo applies their
compensation as a passive force), so use it with `effort_actuators=True` and `gravcomp=False`.
Needs the `mujoco` Python package (the sim image); the generator itself does not.
"""


def bias_torque(model, data, joint_names, qpos=None, qvel=None):
    """Bias torque for the named joints, in order (N m, N for slide joints). Does not change `data`'s
    qpos, qvel or ctrl. With `qpos` / `qvel` given, evaluates at that state (mimic and equality joints are
    NOT solved: pass a full consistent qpos)."""
    import mujoco  # imported here: the rest of the package runs without it
    import numpy as np

    saved = (data.qpos.copy(), data.qvel.copy(), data.qacc.copy())
    try:
        if qpos is not None:
            data.qpos[:] = qpos
        if qvel is not None:
            data.qvel[:] = qvel
        mujoco.mj_kinematics(model, data)
        mujoco.mj_comPos(model, data)
        mujoco.mj_crb(model, data)
        mujoco.mj_comVel(model, data)
        out = np.zeros(model.nv)
        data.qacc[:] = 0.0
        mujoco.mj_rne(model, data, 0, out)
    finally:
        data.qpos[:], data.qvel[:], data.qacc[:] = saved
    result = []
    for name in joint_names:
        jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        if jid < 0:
            raise KeyError(f'no joint {name!r} in the model')
        result.append(float(out[model.jnt_dofadr[jid]]))
    return result
