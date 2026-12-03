"""Shared placement scoring for the fixed-tray scenes."""
from itertools import product

import numpy as np

TRAY_PLACEMENT_FRAMES = 15
TRAY_HEIGHT_TOLERANCE_M = .005
FLAT_TILT_DEG = 15.


def scene_for_goal(goal, photo=False):
    variant = {"frame": "box", "tray": "tray"}[goal]
    suffix = "_photo" if photo else ""
    return f"single_arm_{variant}{suffix}.xml"


def tray_geometry(m):
    import mujoco as mj

    d = mj.MjData(m)
    mj.mj_kinematics(m, d)
    sid = m.site("tray_placement_zone").id
    center = d.site_xpos[sid]
    corners = np.array(list(product((-1., 1.), repeat=3))) * m.site_size[sid]
    world = corners @ d.site_xmat[sid].reshape(3, 3).T + center
    xmin, ymin = world[:, :2].min(axis=0)
    xmax, ymax = world[:, :2].max(axis=0)
    return dict(inner_xy=[float(xmin), float(xmax), float(ymin), float(ymax)],
                actual_center_xy=center[:2].tolist(), reference_center_xy=center[:2].tolist(),
                floor_z=float(center[2]))


class TrayPlacement:
    """Sample once per action frame. Interruptions reset the 15-frame streak."""

    def __init__(self, m, goal):
        self.target = m.geom("target_geom").id
        self.tray = m.body("tray").id
        self.floor_z = goal["floor_z"]
        self.consecutive = 0

    def update(self, m, d, *, inside, bottom, tilt, touch):
        near_floor = abs(bottom - self.floor_z) <= TRAY_HEIGHT_TOLERANCE_M
        flat_on_tray = inside and near_floor and tilt < FLAT_TILT_DEG
        on_tray = any(
            self.target in (c.geom1, c.geom2) and c.dist <= 0
            and m.geom_bodyid[c.geom2 if c.geom1 == self.target else c.geom1] == self.tray
            for c in d.contact
        )
        self.consecutive = self.consecutive + 1 if flat_on_tray and not any(touch) else 0
        return dict(placed=self.consecutive >= TRAY_PLACEMENT_FRAMES,
                    on_tray_tilted=bool(on_tray and not flat_on_tray),
                    tray_contact=on_tray, tray_floor_height_ok=bool(near_floor),
                    tray_placement_frames=self.consecutive)
