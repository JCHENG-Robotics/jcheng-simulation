"""Exercise the tray classification used by both scoring entry points."""
import json
from contextlib import redirect_stdout
import os
import sys

import mujoco as mj
import numpy as np

from eval_pi05_kit import Episode
from replay_kit import ROOT, ReplayEnv, goal_geometry, joint_adr, replay_episode, set_arm_state


class PresetBoxEnv(ReplayEnv):
    """Set the requested pose each frame so geometry checks do not mix cases."""
    def step(self, action):
        adr = joint_adr(self.m, "target_free")
        self.d.qpos[adr:adr+7] = self.pose
        self.d.qvel[:] = 0
        mj.mj_forward(self.m, self.d)


def main():
    os.environ["SCENE"] = "single_arm_tray_photo.xml"
    with redirect_stdout(sys.stderr):
        env = PresetBoxEnv()
    try:
        m, d = env.m, env.d
        goal = goal_geometry(m, "tray")
        cx, cy = goal["actual_center_xy"]
        floor = goal["floor_z"]
        target = m.geom("target_geom").id
        size = m.geom_size[target]
        corner_angle = np.deg2rad(20.)
        c, s = np.cos(corner_angle), np.sin(corner_angle)
        # Lower right edge rests on one L corner; choose y so only one
        # of the four corners can touch the inclined box.
        corner_x = 1.055 - (c*size[0]-s*size[2])
        corner_z = .389 - .00015 + s*size[0] + c*size[2]
        cases = {
            "center_flat_released": ([cx, cy, floor+size[2]-.00004, 1., 0., 0., 0.], True, False),
            "outside": ([cx, cy+.20, .380+size[2]-.00004, 1., 0., 0., 0.], False, False),
            "on_corner": ([corner_x, cy+.016, corner_z, np.cos(corner_angle/2), 0.,
                           np.sin(corner_angle/2), 0.], False, True),
            "above_floor_beyond_tolerance": ([cx, cy, floor+size[2]+.006, 1., 0., 0., 0.], False, False),
        }
        actions = np.zeros((15, 14))
        states = np.zeros_like(actions)
        states[:, 6] = 100.  # supply an unambiguous valid recorded closing segment
        records = {}
        out = ROOT/"runs/sim_sync_09/tray_goal_eval_selftest"
        (out/"traj").mkdir(parents=True, exist_ok=True)
        for eid, (name, (pose, placed, tilted)) in enumerate(cases.items()):
            env.pose = pose
            old = replay_episode(env, eid, actions, states, np.arange(15), goal_mode="tray")
            ep = Episode(env, dict(episode=eid, home_state=states[0].tolist(), initial_xy=[cx,cy],
                                   initial_yaw_rad=0.), out, 20, goal_mode="tray")
            assert ep.advance(actions[:14]) is None
            assert not ep.rows[-1]["placed"]
            if placed:
                assert ep.rows[-1]["tray_placement_frames"] == 14
            ev = ep.advance(actions[14:])
            if ev is None:
                ev = ep.finish()
            assert old["placed"] == ev["placed"] == placed, name
            assert old["on_tray_tilted"] == ev["on_tray_tilted"] == tilted, name
            row = ep.rows[-1]
            gids = {int(c.geom2 if c.geom1 == target else c.geom1)
                    for c in d.contact if target in (c.geom1,c.geom2) and c.dist <= 0}
            tray_geoms = sorted(m.geom(g).name for g in gids if m.geom_bodyid[g] == m.body("tray").id)
            if tilted:
                assert tray_geoms == ["tray_corner_lo_hi_along_x"], tray_geoms
            if placed:
                assert old["first"]["placed"] == 14 and ev["first_placed_frame"] == 15
                assert row["tray_contact"] and not any(row["contact"])
            records[name] = dict(replay=old["placed"], evaluation=ev["placed"], on_tray_tilted=tilted,
                                 qualifying_frames=row["tray_placement_frames"], bottom_mm=row["bottom"]*1000,
                                 tilt=row["tilt"], touch=row["contact"], tray_geoms=tray_geoms)
        # An invalid frame must reset a nearly complete placement streak.
        ep = Episode(env, dict(episode=9,home_state=states[0].tolist(),initial_xy=[cx,cy],
                               initial_yaw_rad=0.), out, 40, goal_mode="tray")
        env.pose = cases["center_flat_released"][0]
        assert ep.advance(actions[:14]) is None and ep.stable_frames == 14
        env.pose = cases["outside"][0]
        assert ep.advance(actions[:1]) is None and ep.stable_frames == 0
        env.pose = cases["center_flat_released"][0]
        assert ep.advance(actions[:14]) is None and ep.stable_frames == 14
        ev = ep.advance(actions[:1])
        assert ev["placed"] and ev["first_placed_frame"] == 30
        records["interrupt_resets_counter"] = True
        print(json.dumps(records, indent=2))
    finally:
        env.close()


if __name__ == "__main__":
    main()
