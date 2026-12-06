# Collision Geometry Manifest — Piper X (DTC-20261206-G1)

Engine: `gz-physics-bullet-featherstone-plugin` (Gazebo Sim 8.15.0).
Result: **11/11 collision shapes built, 0 failures.**
No replacement geometry was introduced; every original STL collision is used
unchanged, so the approximation error is **0 by construction** and no collision
body was removed, disabled or shrunk.

| # | Link | Collision file | Geometry | Replacement | Status |
|---|---|---|---|---|---|
| 1 | base_link | piper_x/meshes/base_link.stl | STL mesh | none | loaded |
| 2 | link1 | piper_x/meshes/link1.stl | STL mesh | none | loaded |
| 3 | link2 | piper_x/meshes/link2.stl | STL mesh | none | loaded |
| 4 | link3 | piper_x/meshes/link3.stl | STL mesh | none | loaded |
| 5 | link4 | piper_x/meshes/link4.stl | STL mesh | none | loaded |
| 6 | link5 | piper_x/meshes/link5.stl | STL mesh | none | loaded |
| 7 | link6 | piper_x/meshes/link6.stl | STL mesh | none | loaded |
| 8 | flange_link | piper_x/meshes/flange.stl | STL mesh | none | loaded |
| 9 | gripper_base | agx_gripper/meshes/gripper_base.stl | STL mesh | none | loaded |
| 10 | gripper_link1 | agx_gripper/meshes/gripper_link1.stl | STL mesh | none | loaded |
| 11 | gripper_link2 | agx_gripper/meshes/gripper_link2.stl | STL mesh | none | loaded |

## Why the previous engine failed

Dartsim's SDF parser does not implement mesh collision construction
(`Mesh construction from an SDF has not been implemented yet for dartsim`).
That was an engine-capability gap, not a mesh, URI, scale or topology defect.

## Coverage and limitations

- Coverage: every collision body declared by the pinned upstream description.
- Visual meshes are unchanged.
- Contact stiffness/damping/friction are engine defaults, not calibrated
  (see `physical_parameters.yaml`).
- Concave STL geometry may be treated as a convex hull by the engine; this was
  not measured and is recorded as an open limitation.
- Validation evidence: `evidence/20261206_dtc/dtc_collision.json`
  (`mesh_collision_failures=0`, probe rest z = 0.025 m).
