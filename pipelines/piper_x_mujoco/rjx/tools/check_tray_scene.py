"""Verify the compiled tray position, calibration and physical floor support."""
import itertools
import json

import mujoco as mj
import numpy as np

from check_gripper_v11 import SCENES, verify_calibration


def corners(half_size):
    return np.array(list(itertools.product((-1., 1.), repeat=3))) * half_size


def settled_box(m):
    d = mj.MjData(m)
    box = m.geom("target_geom").id
    free = m.jnt_qposadr[m.joint("target_free").id]
    mj.mj_forward(m, d)
    center = d.site_xpos[m.site("tray_placement_zone").id]
    d.qpos[free:free+7] = [*center[:2], center[2]+m.geom_size[box, 2]+.020, 1, 0, 0, 0]
    for _ in range(1200):
        mj.mj_step(m, d)
    mj.mj_forward(m, d)
    bottom = (corners(m.geom_size[box]) @ d.geom_xmat[box].reshape(3, 3).T +
              d.geom_xpos[box])[:, 2].min()
    contacts = sorted({m.geom(int(c.geom2 if c.geom1 == box else c.geom1)).name
                       for c in d.contact if box in (c.geom1, c.geom2) and c.dist <= 0})
    return dict(bottom_mm=float(bottom*1000), center_xyz=d.geom_xpos[box].tolist(),
                tilt_deg=float(np.degrees(np.arccos(np.clip(d.geom_xmat[box, 8], -1., 1.)))),
                contact_geoms=contacts)


def main():
    results = {}
    expected = np.array([[.921, -.013, .380], [1.056, .080, .389]])
    for suffix in ("", "_photo"):
        xml = SCENES / f"single_arm_tray{suffix}.xml"
        oldxml = SCENES / f"single_arm_box{suffix}.xml"
        m = mj.MjModel.from_xml_path(str(xml))
        d = mj.MjData(m)
        mj.mj_forward(m, d)
        align = verify_calibration(m, xml, (1.253, .045))
        gid = m.geom("tray_visual").id
        mid = m.geom_dataid[gid]
        adr, num = m.mesh_vertadr[mid], m.mesh_vertnum[mid]
        verts = m.mesh_vert[adr:adr+num] @ d.geom_xmat[gid].reshape(3,3).T + d.geom_xpos[gid]
        aabb = np.array([verts.min(axis=0), verts.max(axis=0)])
        err = float(np.max(abs(aabb-expected)))
        assert err < .001 and np.argmax(aabb[1]-aabb[0]) == 0
        assert m.geom_contype[gid] == m.geom_conaffinity[gid] == 0
        tray = m.body("tray").id
        assert m.body_jntnum[tray] == 0 and m.body_weldid[tray] == 0
        obj = m.geom("target_geom").id
        old = mj.MjModel.from_xml_path(str(oldxml))
        old_pos = old.body("target").pos
        assert np.array_equal(old_pos, m.body("target").pos)
        assert d.geom_xpos[obj,1] + m.geom_size[obj,1] < aabb[0,1]
        zone = m.site("tray_placement_zone").id
        v = (corners(m.site_size[zone]) @ d.site_xmat[zone].reshape(3,3).T + d.site_xpos[zone])
        xmin,ymin,_ = v.min(axis=0)
        xmax,ymax,_ = v.max(axis=0)
        floor = d.site_xpos[zone,2]*1000
        physical = settled_box(m)
        assert abs(physical["bottom_mm"]-floor) < .5 and physical["tilt_deg"] < 1.
        assert physical["contact_geoms"] and all(n.startswith("tray_floor_") for n in physical["contact_geoms"])
        e = dict(aabb_xyz_mm=(aabb*1000).tolist(), max_aabb_error_mm=err*1000,
                 joint_count=int(m.body_jntnum[tray]), floor_top_mm=floor,
                 placement_xy_mm=(np.array([xmin,ymin,xmax,ymax])*1000).tolist(),
                 box_default_xyz=old_pos.tolist(), box_drop=physical, alignment=align)
        results[xml.stem] = e
        if not suffix:
            # Same mesh and box, but deliberately model the entire tray as a
            # single physical mesh to test the convex-hull counterfactual.
            spec = mj.MjSpec.from_file(str(xml))
            for g in spec.body("tray").geoms:
                g.contype = g.conaffinity = int(g.name == "tray_visual")
            g = spec.geom("tray_visual")
            g.friction = [1., .02, .001]
            convex = settled_box(spec.compile())
            convex["gap_above_floor_mm"] = convex["bottom_mm"]-floor
            assert 4. < convex["gap_above_floor_mm"] < 6.
            assert convex["contact_geoms"] == ["tray_visual"]
            e["convex_mesh_counterfactual"] = convex
    print(json.dumps(results, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
