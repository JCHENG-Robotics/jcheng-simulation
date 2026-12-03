"""Render the five A-phase plates without a desktop window."""
from argparse import ArgumentParser
import hashlib
import json
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw


def main():
    from eval_pi05_kit import configure_egl, require_idle_gpu
    from pi05_offline_check import ROOT, safe_runtime

    ap = ArgumentParser(description=__doc__)
    ap.add_argument("--legacy-root", required=True, type=Path,
                    help="An unpacked old-setup-1123 archive with access to the original agx_arm_urdf")
    ap.add_argument("--out", type=Path, default=ROOT/"runs/sim_sync_09")
    args = ap.parse_args()
    out = args.out.resolve()
    safe_runtime(out)
    require_idle_gpu()
    configure_egl()

    import mujoco as mj
    from OpenGL import GL
    from replay_kit import fingers, set_arm_state, joint_adr
    from envs.grasp_env import HOME_STATE

    folder = out/"images"
    folder.mkdir(exist_ok=True)
    latest = mj.MjModel.from_xml_path(str(ROOT/"mujoco/scenes/single_arm_tray_photo.xml"))
    legacy = mj.MjModel.from_xml_path(str(args.legacy_root/"mujoco/scenes/single_arm_box_photo.xml"))
    nd, od = mj.MjData(latest), mj.MjData(legacy)
    set_arm_state(latest, nd, HOME_STATE)
    set_arm_state(legacy, od, HOME_STATE)
    assert np.array_equal(nd.qpos, od.qpos)
    wrist = "wrist_cam_R"
    nr, or_ = latest.camera(wrist).id, legacy.camera(wrist).id
    camera_delta = nd.cam_xpos[nr].copy() - od.cam_xpos[or_].copy()
    look_new = -nd.cam_xmat[nr].reshape(3,3)[:,2]
    look_old = -od.cam_xmat[or_].reshape(3,3)[:,2]
    angle = float(np.degrees(np.arccos(np.clip(look_new @ look_old, -1., 1.))))

    def camera(look, direction, distance):
        # MuJoCo defines camera azimuth/elevation in the direction toward the look-at point.
        forward = -np.asarray(direction)/np.linalg.norm(direction)
        cam = mj.MjvCamera()
        cam.type = mj.mjtCamera.mjCAMERA_FREE
        cam.lookat[:] = look
        cam.distance = distance
        cam.azimuth = np.degrees(np.arctan2(forward[1], forward[0]))
        cam.elevation = np.degrees(np.arcsin(forward[2]))
        return cam

    manifest = {}
    def save(name, pixels):
        img = pixels if isinstance(pixels, Image.Image) else Image.fromarray(pixels)
        path = folder/name
        img.save(path)
        manifest[name] = dict(width=img.width, height=img.height,
                              sha256=hashlib.sha256(path.read_bytes()).hexdigest())

    with mj.Renderer(legacy, height=720, width=960) as r:
        r.update_scene(od, camera=wrist)
        old_wrist = r.render().copy()
    with mj.Renderer(latest, height=720, width=960) as r:
        gpu = GL.glGetString(GL.GL_RENDERER).decode()
        assert "RTX 5090" in gpu, gpu
        r.update_scene(nd, camera="main_cam")
        save("01_top_new.png", r.render().copy())
        r.update_scene(nd, camera=wrist)
        new_wrist = r.render().copy()
        save("02_right_wrist_default.png", new_wrist)

        for name, value in (("gripper_R",.095),("gripper_joint1_R",.0475),("gripper_joint2_R",-.0475)):
            nd.qpos[joint_adr(latest, name)] = value
        mj.mj_forward(latest, nd)
        pads = fingers(latest)
        mid = np.mean([nd.geom_xpos[ids].mean(axis=0) for ids in pads],axis=0)
        bx,by,bz = nd.xmat[latest.body("gripper_link1_R").id].reshape(3,3).T
        r.update_scene(nd, camera=camera(mid-.021*by, .45*bx+.9*by+.27*bz,.24))
        save("03_gripper_v11_closeup.png", r.render().copy())

        set_arm_state(latest, nd, HOME_STATE)
        sid = latest.site("tray_placement_zone").id
        center = nd.site_xpos[sid].copy()
        adr = joint_adr(latest, "target_free")
        nd.qpos[adr:adr+7] = [*center[:2], center[2]+.0225, 1., 0., 0., 0.]
        mj.mj_forward(latest, nd)
        r.update_scene(nd, camera=camera(center+[0.,0.,.018],[-.6,-.85,1.1],.27))
        save("04_tray_box_closeup.png", r.render().copy())

    pair = Image.new("RGB", (1920, 758), "#20242b")
    pair.paste(Image.fromarray(old_wrist), (0, 38))
    pair.paste(Image.fromarray(new_wrist), (960, 38))
    labels = ImageDraw.Draw(pair)
    labels.text((14, 10), "BEFORE  /  old-setup-1123  /  right wrist", fill="white", font_size=18)
    labels.text((974, 10), "AFTER  /  v1.1 grip + tray  /  same arm pose", fill="white", font_size=18)
    save("05_wrist_old_vs_new.png", pair)
    meta = dict(renderer=gpu, identical_default_qpos=True,
                wrist_camera_optical_axis_change_deg=angle,
                wrist_camera_displacement_mm=(camera_delta*1000).tolist(),
                wrist_camera_displacement_norm_mm=float(np.linalg.norm(camera_delta)*1000),
                pixel_absolute_rgb_mean_0to255=float(np.abs(new_wrist.astype(float)-old_wrist).mean()),
                images=manifest)
    (out/"A5_render.json").write_text(json.dumps(meta, indent=2)+"\n")
    print(json.dumps(meta, indent=2))


if __name__ == "__main__":
    main()
