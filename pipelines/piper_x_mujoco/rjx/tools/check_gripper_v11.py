"""Measure the v1.1 pad gap and run a physical 50 mm right-arm lift."""
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
SCENES = ROOT / "mujoco/scenes"
OPEN = .0995


def verify_calibration(m, xml, plate_xy):
    body = m.body("base_link_R").id
    act = m.actuator("act_gripper_R").id
    grip = m.joint("gripper_R").id
    joint6 = m.joint("joint6_R").id
    plate = m.body("robot_plate_R").id
    exclude = ET.parse(xml).getroot().find(
        "./contact/exclude[@body1='base_link_R'][@body2='link1_R']") is not None
    vals = dict(base=m.body_pos[body].tolist(), plate=m.body_pos[plate].tolist(),
                kp=float(m.actuator_gainprm[act, 0]),
                ctrlrange=m.actuator_ctrlrange[act].tolist(),
                forcerange=m.actuator_forcerange[act].tolist(),
                gripper_range=m.jnt_range[grip].tolist(),
                joint6=m.jnt_range[joint6].tolist(), joint1_exclude=exclude)
    assert vals == dict(base=[1.253, .045, .391], plate=[*plate_xy, .380], kp=2000.,
                        ctrlrange=[0., OPEN], forcerange=[-10., 10.], gripper_range=[0., OPEN],
                        joint6=[-2.094395, 2.094395], joint1_exclude=True), vals
    return vals


def main():
    xml = SCENES / "single_arm_box_photo.xml"
    m = mj.MjModel.from_xml_path(str(xml))
    calibration = verify_calibration(m, xml, (1.253, .045))
    xml_plain = SCENES / "single_arm_box.xml"
    plain = mj.MjModel.from_xml_path(str(xml_plain))
    verify_calibration(plain, xml_plain, (1.2415, 0.))
    d, kd = mj.MjData(m), mj.MjData(m)
    right = [m.joint(f"joint{i}_R").id for i in range(1, 7)]
    armadr = m.jnt_qposadr[right]
    act = [m.actuator(f"act_joint{i}_R").id for i in range(1, 7)]
    gripper = m.actuator("act_gripper_R").id
    gripadr = [m.jnt_qposadr[m.joint(n).id]
               for n in ("gripper_R", "gripper_joint1_R", "gripper_joint2_R")]
    body = [m.body(f"gripper_link{i}_R").id for i in (1, 2)]
    pads = [np.flatnonzero((m.geom_bodyid == b) & (m.geom_contype != 0)) for b in body]
    assert [len(p) for p in pads] == [2, 2]
    target = m.geom("target_geom").id
    xyzadr = m.jnt_qposadr[m.joint("target_free").id]
    lo, hi = m.jnt_range[right].T

    def state(data, angles, opening):
        data.qpos[armadr] = angles
        data.qpos[gripadr] = opening * np.array([1., .5, -.5])
        mj.mj_forward(m, data)

    def frames(data):
        faces = []
        for b, p in zip(body, pads):
            z = data.xmat[b].reshape(3, 3)[:, 2]
            faces.append(data.geom_xpos[p].mean(axis=0) - z * m.geom_size[p[0], 2])
        return np.array(faces), data.xmat[body[0]].reshape(3, 3)

    def gap(data):
        f, rot = frames(data)
        return float(abs((f[0] - f[1]) @ rot[:, 2]))

    endpoint_gaps = {}
    for opening in (0., OPEN):
        state(d, np.zeros(6), opening)
        endpoint_gaps[str(opening)] = gap(d) * 1000
    # Also drive the open/close commands to equilibrium, with no box between pads.
    command_gaps = {}
    for opening in (OPEN, 0.):
        d.ctrl[gripper] = opening
        for _ in range(1500):
            mj.mj_step(m, d)
        mj.mj_forward(m, d)
        command_gaps[str(opening)] = gap(d) * 1000

    goal = np.array([.970, .045, .4045])

    def solve(pos, rot, seed):
        def error(angles):
            state(kd, angles, OPEN)
            f, r = frames(kd)
            return np.r_[f.mean(axis=0) - pos,
                         .08 * Rotation.from_matrix(r @ rot.T).as_rotvec()]
        fit = least_squares(error, np.clip(seed, lo+1e-8, hi-1e-8), bounds=(lo, hi),
                            xtol=1e-11, ftol=1e-11, gtol=1e-11, max_nfev=100)
        return fit.x, np.linalg.norm(fit.fun)

    sols = []
    for sign in (-1., 1.):
        y, z = np.array([0., 0., -1.]), np.array([0., sign, 0.])
        rot = np.column_stack((np.cross(y, z), y, z))
        for seed in ([0, 1., -1.2, 0, 1, 0], [0., .3, -2., 0., -1., 0.],
                     [0, 1.6, -1.5, -.6, .6, 1], [0, .6, -1.6, .6, -.6, -1]):
            angles, err = solve(goal, rot, seed)
            sols.append((err, angles, rot))
    err, angles, rot = min(sols, key=lambda k: k[0])
    assert err < .0002, [s[0] for s in sols]
    mj.mj_resetData(m, d)
    d.qpos[xyzadr:xyzadr+7] = [*goal, 1., 0., 0., 0.]
    state(d, angles, OPEN)
    d.ctrl[act], d.ctrl[gripper] = angles, OPEN

    def contacts():
        touched = {int(c.geom2 if c.geom1 == target else c.geom1)
                   for c in d.contact if target in (c.geom1, c.geom2) and c.dist <= 0}
        return [bool(touched.intersection(p)) for p in pads]

    def sample():
        mj.mj_forward(m, d)
        f, r = frames(d)
        box = d.geom_xpos[target].copy()
        return box, f.mean(axis=0), r, contacts(), gap(d)

    def read(s):
        return dict(box_mm=(s[0]*1000).tolist(), pad_mid_mm=(s[1]*1000).tolist(),
                    touching=s[3], gap_mm=s[4]*1000)

    for _ in range(300):
        mj.mj_step(m, d)
    before = sample()
    for i in range(1000):
        if i < 300:
            d.ctrl[gripper] = OPEN * (1 - (i+1)/300)
        mj.mj_step(m, d)
    closed = sample()
    # Command actual position actuators along a vertical path with a fixed wrist attitude.
    goals = np.linspace(0., .050, 51)
    trajectory = [angles]
    for height in goals[1:]:
        next_q, fit_error = solve(goal + [0., 0., height], rot, trajectory[-1])
        assert fit_error < .0002, fit_error
        trajectory.append(next_q)
    trajectory = np.asarray(trajectory)
    # Add a bounded command offset to overcome static friction during this
    # diagnostic only; do not touch the scene's native actuator calibration.
    offset = np.zeros(6)

    def track(desired):
        offset[:] = np.clip(offset + .004 * (desired - d.qpos[armadr]), -.055, .055)
        d.ctrl[act] = desired + offset

    for i in range(3000):
        t = (i+1)/3000
        height = .050 * t*t * (3 - 2*t)
        track(np.array([np.interp(height, goals, trajectory[:, j]) for j in range(6)]))
        mj.mj_step(m, d)
    for _ in range(2400):
        track(trajectory[-1])
        mj.mj_step(m, d)
    lifted = sample()
    held = [lifted]
    for i in range(2000):
        mj.mj_step(m, d)
        if (i+1) % 10 == 0:
            held.append(sample())
    end = held[-1]

    def local(s):
        return s[2].T @ (s[0] - s[1])

    summary = dict(
        alignment=calibration, old_plain_plate=[1.2415, 0., .380],
        box_size_mm=(2*m.geom_size[target]*1000).tolist(),
        ideal_endpoint_gap_mm=endpoint_gaps, commanded_endpoint_gap_mm=command_gaps,
        before=read(before), closed=read(closed), lifted=read(lifted), end=read(end),
        hold_s=2., commanded_lift_mm=50.,
        actual_pad_lift_mm=float((lifted[1][2]-closed[1][2])*1000),
        actual_box_lift_mm=float((lifted[0][2]-closed[0][2])*1000),
        vertical_slip_during_hold_mm=float(max(0., lifted[0][2]-min(s[0][2] for s in held))*1000),
        relative_slip_during_hold_mm=float(max(np.linalg.norm(local(s)-local(lifted)) for s in held)*1000),
        relative_shift_since_closing_mm=float(np.linalg.norm(local(end)-local(closed))*1000),
        two_fingers_through_hold=all(all(s[3]) for s in held),
        fell=bool(min(s[0][2] for s in held) <= before[0][2]+.005),
        warnings=[int(w.number) for w in d.warning],
    )
    print(json.dumps(summary, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
