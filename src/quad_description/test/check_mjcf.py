#!/usr/bin/env python3
"""Check mjcf/quad_scene.xml, partly against urdf/quad_body.urdf loaded by MuJoCo's own URDF importer.

Run: ~/.venvs/quad_policy/bin/python src/quad_description/test/check_mjcf.py   (prints numbers, then OK)
"""
import pathlib
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

PKG = pathlib.Path(__file__).resolve().parents[1]
SCENE = PKG / "mjcf" / "quad_scene.xml"
URDF = PKG / "urdf" / "quad_body.urdf"

LEGS = ("FL", "FR", "RL", "RR")
KINDS = ("hip_roll", "hip_pitch", "knee_pitch")
EXPECTED_12_JOINT_NAMES = [f"{leg}_{kind}" for leg in LEGS for kind in KINDS]
READY_POSE = [-0.1, -1.24, 1.70, 0.1, 1.24, -1.70, 0.1, -1.24, 1.70, -0.1, 1.24, -1.70]
CTRL_LIMIT = {"hip_roll": 60.0, "hip_pitch": 120.0, "knee_pitch": 120.0}
# training_env.yaml actuators: armature, dynamic_friction, viscous_friction.
ARMATURE = {"hip_roll": 0.0043, "hip_pitch": 0.01, "knee_pitch": 0.01}
FRICTIONLOSS = {"hip_roll": 0.27, "hip_pitch": 0.53, "knee_pitch": 0.53}
DAMPING = {"hip_roll": 0.003, "hip_pitch": 0.005, "knee_pitch": 0.005}
URDF_TOTAL_MASS = 52.010966
IMU_POS = [0.01, -2.5e-05, 0.057]
MAX_PENETRATION = 0.003  # m
N_RANDOM = 20


def load_urdf_model():
    """quad_body.urdf through MuJoCo's URDF importer: package:// resolved, fixed links kept, free joint added."""
    root = ET.parse(URDF).getroot()
    for mesh in root.iter("mesh"):
        mesh.set("filename", mesh.get("filename").replace("package://quad_description/meshes", str(PKG / "meshes")))
    ext = ET.SubElement(root, "mujoco")
    ET.SubElement(ext, "compiler", fusestatic="false", discardvisual="false")
    spec = mujoco.MjSpec.from_string(ET.tostring(root, encoding="unicode"))
    spec.body("base_link").add_freejoint(name="floating_base_joint")
    return spec.compile()


def body_names(m):
    return [m.body(i).name for i in range(m.nbody)]


def full_mass_matrix(m, d, remove_armature):
    M = np.zeros((m.nv, m.nv))
    mujoco.mj_fullM(m, d, M)
    if remove_armature:
        M -= np.diag(m.dof_armature)
    return M


def main():
    m = mujoco.MjModel.from_xml_path(str(SCENE))

    # Brief asserts.
    assert m.nu == 12 and m.njnt == 13, (m.nu, m.njnt)
    assert [m.joint(i).name for i in range(1, 13)] == EXPECTED_12_JOINT_NAMES
    assert abs(round(0.002 / m.opt.timestep) * m.opt.timestep - 0.002) < 1e-12, m.opt.timestep
    key = m.key("ready")
    assert key is not None
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, key.id)
    mujoco.mj_forward(m, d)
    assert d.ncon >= 4, d.ncon

    # Base, physics options.
    free = m.joint(0)
    assert free.name == "floating_base_joint" and m.jnt_type[0] == mujoco.mjtJoint.mjJNT_FREE
    base = m.body("base_link").id
    assert m.jnt_bodyid[0] == base and m.body_parentid[base] == 0
    assert m.opt.timestep == 0.001 and m.opt.integrator == mujoco.mjtIntegrator.mjINT_IMPLICITFAST

    # Joint dynamics and actuators.
    for i, name in enumerate(EXPECTED_12_JOINT_NAMES):
        kind = name[3:]
        j = m.joint(name)
        dof = m.jnt_dofadr[j.id]
        assert m.jnt_type[j.id] == mujoco.mjtJoint.mjJNT_HINGE
        assert np.isclose(m.dof_armature[dof], ARMATURE[kind]), (name, m.dof_armature[dof])
        assert np.isclose(m.dof_frictionloss[dof], FRICTIONLOSS[kind]), (name, m.dof_frictionloss[dof])
        assert np.isclose(m.dof_damping[dof], DAMPING[kind]), (name, m.dof_damping[dof])
        a = m.actuator(i)
        assert m.actuator_trntype[i] == mujoco.mjtTrn.mjTRN_JOINT and m.actuator_trnid[i, 0] == j.id, name
        assert m.actuator_dyntype[i] == mujoco.mjtDyn.mjDYN_NONE
        assert m.actuator_gaintype[i] == mujoco.mjtGain.mjGAIN_FIXED and m.actuator_gainprm[i, 0] == 1.0
        assert m.actuator_biastype[i] == mujoco.mjtBias.mjBIAS_NONE
        assert m.actuator_gear[i, 0] == 1.0
        assert m.actuator_ctrllimited[i] and list(a.ctrlrange) == [-CTRL_LIMIT[kind], CTRL_LIMIT[kind]], name

    # IMU site and sensors.
    site = m.site("imu")
    assert m.body_weldid[m.site_bodyid[site.id]] == base
    d0 = mujoco.MjData(m)
    mujoco.mj_forward(m, d0)  # qpos0: base at origin, identity
    rel = d0.site_xpos[site.id] - d0.xpos[base]
    assert np.allclose(rel, IMU_POS, atol=1e-9), rel
    assert np.allclose(d0.site_xmat[site.id], d0.xmat[base], atol=1e-9)
    sensors = {m.sensor(i).name: i for i in range(m.nsensor)}
    for name, typ in (("imu_quat", mujoco.mjtSensor.mjSENS_FRAMEQUAT), ("imu_gyro", mujoco.mjtSensor.mjSENS_GYRO),
                      ("imu_accel", mujoco.mjtSensor.mjSENS_ACCELEROMETER)):
        s = sensors[name]
        assert m.sensor_type[s] == typ and m.sensor_objtype[s] == mujoco.mjtObj.mjOBJ_SITE
        assert m.sensor_objid[s] == site.id, name

    # Geoms: visual never collide, collision only with the floor; friction 1.0.
    floor = m.geom("floor").id
    assert m.geom_bodyid[floor] == 0 and m.geom_type[floor] == mujoco.mjtGeom.mjGEOM_PLANE
    robot = [g for g in range(m.ngeom) if m.geom_bodyid[g] != 0]
    col = [g for g in robot if m.geom_contype[g] or m.geom_conaffinity[g]]
    vis = [g for g in robot if g not in col]
    assert len(col) == 116 and len(vis) == 21, (len(col), len(vis))

    def can_touch(a, b):
        return bool(m.geom_contype[a] & m.geom_conaffinity[b] or m.geom_contype[b] & m.geom_conaffinity[a])

    assert all(can_touch(g, floor) for g in col)
    assert not any(can_touch(a, b) for a in col for b in col)
    assert m.geom_friction[floor, 0] == 1.0 and all(m.geom_friction[g, 0] == 1.0 for g in col)

    # Independent reference: the URDF through MuJoCo's importer.
    u = load_urdf_model()
    ud = mujoco.MjData(u)
    total, utotal = m.body_mass.sum(), u.body_mass.sum()
    assert abs(total - URDF_TOTAL_MASS) < 1e-6 and abs(utotal - URDF_TOTAL_MASS) < 1e-6, (total, utotal)
    names = set(body_names(m))
    shared = [n for n in body_names(u) if n in names and n not in ("world", "base_link")]
    # base is merged into base_link (identity fixed joint).
    assert "base" not in names
    assert np.isclose(m.body("base_link").mass[0], u.body("base_link").mass[0] + u.body("base").mass[0])
    for n in shared:
        assert np.isclose(m.body(n).mass[0], u.body(n).mass[0], rtol=1e-12), n
        assert np.allclose(m.body(n).inertia, u.body(n).inertia, rtol=1e-6, atol=1e-12), n
    urdf_joints = {j.get("name"): j for j in ET.parse(URDF).getroot().findall("joint")}
    for name in EXPECTED_12_JOINT_NAMES:
        lim = urdf_joints[name].find("limit")
        axis = [float(v) for v in urdf_joints[name].find("axis").get("xyz").split()]
        assert np.allclose(m.joint(name).range, [float(lim.get("lower")), float(lim.get("upper"))]), name
        assert np.allclose(m.jnt_axis[m.joint(name).id], axis), name
        assert float(lim.get("effort")) == CTRL_LIMIT[name.split("_", 1)[1]], name   # SIM-02: URDF = motor torque

    rng = np.random.default_rng(13)
    lo = np.array([m.joint(n).range[0] for n in EXPECTED_12_JOINT_NAMES])
    hi = np.array([m.joint(n).range[1] for n in EXPECTED_12_JOINT_NAMES])
    perm = [u.jnt_dofadr[u.joint(n).id] for n in ["floating_base_joint"] + EXPECTED_12_JOINT_NAMES]
    perm = list(range(perm[0], perm[0] + 6)) + perm[1:]
    def mesh_geoms(model):
        return {model.mesh(model.geom_dataid[g]).name: g for g in range(model.ngeom)
                if model.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH}

    geoms, ugeoms = mesh_geoms(m), mesh_geoms(u)
    assert len(geoms) == 137 and geoms.keys() == ugeoms.keys(), sorted(geoms.keys() ^ ugeoms.keys())
    worst = {"body pos": 0.0, "joint axis": 0.0, "mesh pose": 0.0, "mass matrix": 0.0}
    for _ in range(N_RANDOM):
        quat = rng.normal(size=4)
        q = np.concatenate([rng.uniform(-1, 1, 3), quat / np.linalg.norm(quat), rng.uniform(lo, hi)])
        d.qpos[:] = q
        ud.qpos[u.jnt_qposadr[u.joint("floating_base_joint").id]:][:7] = q[:7]
        for k, n in enumerate(EXPECTED_12_JOINT_NAMES):
            ud.qpos[u.jnt_qposadr[u.joint(n).id]] = q[7 + k]
        mujoco.mj_forward(m, d)
        mujoco.mj_forward(u, ud)
        for n in shared + ["base_link"]:
            worst["body pos"] = max(worst["body pos"], np.abs(d.body(n).xpos - ud.body(n).xpos).max())
        for n, g in geoms.items():
            pose_err = max(np.abs(d.geom_xpos[g] - ud.geom_xpos[ugeoms[n]]).max(),
                           np.abs(d.geom_xmat[g] - ud.geom_xmat[ugeoms[n]]).max())
            worst["mesh pose"] = max(worst["mesh pose"], pose_err)
        for n in EXPECTED_12_JOINT_NAMES:
            worst["joint axis"] = max(worst["joint axis"], np.abs(d.joint(n).xaxis - ud.joint(n).xaxis).max())
        M = full_mass_matrix(m, d, remove_armature=True)
        UM = full_mass_matrix(u, ud, remove_armature=False)[np.ix_(perm, perm)]
        worst["mass matrix"] = max(worst["mass matrix"], np.abs(M - UM).max() / np.abs(UM).max())
    assert all(v < 1e-6 for v in worst.values()), worst

    # ready keyframe: joints, level base, each foot (and nothing else) touching the floor.
    mujoco.mj_resetDataKeyframe(m, d, key.id)
    mujoco.mj_forward(m, d)
    assert np.allclose(d.qpos[7:], READY_POSE) and np.allclose(d.qpos[3:7], [1, 0, 0, 0])
    feet = {m.body(f"{leg}_foot").id: leg for leg in LEGS}
    touching, deepest = set(), 0.0
    for c in d.contact[: d.ncon]:
        other = c.geom2 if c.geom1 == floor else c.geom1
        assert floor in (c.geom1, c.geom2)
        body = m.geom_bodyid[other]
        assert body in feet, f"{m.body(body).name} touches the floor in ready"
        if c.dist < 0:
            touching.add(feet[body])
            deepest = max(deepest, -c.dist)
    assert touching == set(LEGS), touching
    assert deepest < MAX_PENETRATION, deepest

    print(f"total mass {total:.6f} kg, ready base height {d.qpos[2]:.5f} m, deepest foot penetration "
          f"{deepest * 1000:.2f} mm, contacts {d.ncon}")
    print("URDF comparison, worst over", N_RANDOM, "configurations:", {k: f"{v:.1e}" for k, v in worst.items()})
    print("OK")


if __name__ == "__main__":
    main()
