"""Fit the top camera with auditable, user-reviewed landmarks."""
import argparse
import hashlib
import json
import re
import subprocess

from fit_main_cam import (
    DEFAULT_OUT as OUT, ROOT, SCENE, choose_software_egl, dump, first_frame_model,
    font, mj, np, projection,
)
from PIL import Image, ImageDraw
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

CAM = ROOT/'mujoco/parts/main_cam.xml'
OLD = ROOT.parent/'piper_x/mujoco/parts/main_cam.xml'
TRAJ = ROOT/'runs/replay_1123_v2/traj'
IDS = set(range(1,15)) | {16}


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def forward(params, world):
    rot = Rotation.from_rotvec(params[3:6])
    local = (world - params[:3]) @ rot.as_matrix()
    depth = -local[:,2]
    f = 240 / np.tan(np.deg2rad(params[6]/2))
    return [320,240] + local[:,:2]*[f,-f]/np.maximum(depth[:,None],.02), depth


def panels(path, rows):
    canvas = Image.new('RGB',(640*len(rows[0]),515*len(rows)), '#eff3f7')
    draw = ImageDraw.Draw(canvas)
    for i, row in enumerate(rows):
        for j, (title, rgb) in enumerate(row):
            draw.text((j*640+10,i*515+5),title,font=font(21),fill='#14283b')
            canvas.paste(Image.fromarray(rgb),(j*640,i*515+35))
    canvas.save(path,quality=95)


def fit():
    state = json.loads((OUT/'active_step2_resume.json').read_text())
    from pathlib import Path
    points_path = Path(state['supplemental_landmarks'])
    assert points_path.resolve().is_relative_to(OUT.resolve())
    evidence = json.loads(points_path.read_text())
    assert (sha(SCENE),sha(CAM)) == (evidence['scene_sha256'],evidence['camera_xml_sha256'])
    assert state['confirmed_point_ids'] == list(range(1,11))
    assert state['confirmed_supplemental_ids'] == [11,12,13,14,16]
    points = evidence['points']
    assert [p['id'] for p in points] == list(range(1,18))
    world = np.array([p['world_xyz'] for p in points])
    pixels = np.array([p['real_xy'] for p in points])
    real,m,d = first_frame_model()
    body = m.body('main_cam_body').id
    parent = int(m.body_parentid[body])
    cid=m.camera('main_cam').id
    p0 = d.cam_xpos[cid].copy()
    old_source=OLD.read_text()
    oq=np.fromstring(re.search(r'<body name="main_cam_body"[^>]*quat="([^"]+)"',old_source)[1],sep=' ')
    of=float(re.search(r'<camera name="main_cam"[^>]*fovy="([^"]+)"',old_source)[1])
    x0=np.r_[p0,Rotation.from_quat(oq[[1,2,3,0]]).as_rotvec(),of]
    before=projection(m,d,world)

    def solve(extra_weight):
        weights=np.array([1.0]*10+[extra_weight]*4+[0,extra_weight,0])
        keep=weights>0
        def residual(x):
            pred, _ = forward(x,world[keep])
            return ((pred-pixels[keep])*np.sqrt(weights[keep,None])).ravel()
        fit_result=least_squares(residual,x0,
            bounds=([-1,-2,.55,-2,-2,-2,25],[2.5,1.5,3,2,2,2,110]),
            ftol=1e-11,xtol=1e-11,gtol=1e-11)
        pred, depths=forward(fit_result.x,world)
        assert fit_result.success and depths.min()>0 and not np.any(fit_result.active_mask)
        errors=np.linalg.norm(pred-pixels,axis=1)
        sv=np.linalg.svd(fit_result.jac,compute_uv=False)
        return dict(parameters=fit_result.x.tolist(),predicted_xy=pred.tolist(),
                    reprojection_px=errors.tolist(),primary_mean_px=float(errors[:10].mean()),
                    extra_mean_px=float(errors[[10,11,12,13,15]].mean()),
                    included_mean_px=float(errors[[i for i,p in enumerate(points) if p['id'] in IDS]].mean()),
                    jacobian_singular_values=sv.tolist())

    # The photo texture was not surveyed. One texture point carries 15% of
    # the least-squares weight of one directly modelled landmark.
    fits={str(w):solve(w) for w in (0,.05,.15,.25,1)}
    chosen=fits['0.15']
    values=np.array(chosen['parameters'])
    q=Rotation.from_rotvec(values[3:6]).as_quat()[[3,0,1,2]]
    parent_r=d.xmat[parent].reshape(3,3)
    np.testing.assert_allclose(parent_r,np.eye(3),atol=1e-9)
    offset=values[:3]-d.xpos[parent]
    original=CAM.read_text()
    new,count=re.subn(r'(<body name="main_cam_body" pos=")[^"]+(" quat=")[^"]+(")',
        lambda a:a[1]+' '.join(f'{x:.10f}' for x in offset)+a[2]+' '.join(f'{x:.10f}' for x in q)+a[3],original)
    assert count==1
    new,count=re.subn(r'(<camera name="main_cam"[^>]*fovy=")[^"]+(")',
        lambda a:f'{a[1]}{values[6]:.9f}{a[2]}',new)
    assert count==1
    (OUT/'main_cam_before.xml').write_text(original)
    (OUT/'main_cam_fit_candidate.xml').write_text(new)
    choose_software_egl()
    with mj.Renderer(m,height=480,width=640) as renderer:
        renderer.update_scene(d,camera='main_cam')
        sim_before=renderer.render().copy()
        m.body_pos[body]=offset; m.body_quat[body]=q; m.cam_fovy[cid]=values[6]
        mj.mj_forward(m,d)
        np.testing.assert_allclose(projection(m,d,world),chosen['predicted_xy'],atol=1e-6)
        renderer.update_scene(d,camera='main_cam')
        sim_after=renderer.render().copy()
        panels(OUT/'cam_fit_before_after.jpg',[[('真机 ep03 第 0 帧',real),('仿真｜调整前',sim_before),('仿真｜调整后',sim_after)]])
        wrist=[]
        samples=json.loads((OUT/'offline_samples.json').read_text())
        with np.load(OUT/'offline_inputs.npz',allow_pickle=False) as data:
            images=data['images_right_wrist']
            for i in (0,2,4):
                sample=samples[i]
                eid,f=sample['episode'],sample['frame']
                with np.load(TRAJ/f'ep{eid:02d}.npz',allow_pickle=False) as track:
                    assert track['frame_index'][f]==f
                    d.qpos[:]=track['qpos'][f]
                mj.mj_forward(m,d)
                renderer.update_scene(d,camera='wrist_cam_R')
                wrist.append([(f"真机右腕｜{sample['phase']} f{f}",images[i]),
                              (f'仿真右腕（示范回放） f{f}',renderer.render().copy())])
        panels(OUT/'wrist_compare.jpg',wrist)
    errors=np.linalg.norm(before-pixels,axis=1)
    rows=[]
    for i,p in enumerate(points):
        rows.append(dict(id=p['id'],name=p['name'],included=p['id'] in IDS,
                         weight=1 if i<10 else .15 if p['id'] in IDS else 0,
                         real_xy=p['real_xy'],before_px=float(errors[i]),
                         after_px=chosen['reprojection_px'][i]))
    out=dict(status='dry_run',answer='确认',used_point_ids=sorted(IDS),
             skipped_obscured_ids=[15,17],before_mean_included_px=float(errors[[p['id'] in IDS for p in points]].mean()),
             selected_extra_weight=.15, chosen=chosen, sensitivity=fits, points=rows,
             original_sha256=sha(OUT/'main_cam_before.xml'),candidate_sha256=sha(OUT/'main_cam_fit_candidate.xml'),
             scene_sha256=sha(SCENE),fov_y_deg=float(values[6]),camera_world_pos_m=values[:3].tolist(),
             original_fov_y_deg=64., original_world_pos_m=p0.tolist(),
             candidate_body_pos_m=offset.tolist(),candidate_body_quat_wxyz=q.tolist())
    dump(OUT,'camera_fit.json',out)
    print(json.dumps({k:out[k] for k in ['before_mean_included_px','fov_y_deg','camera_world_pos_m','candidate_body_pos_m']}))
    print('final errors',[(p['id'],round(p['after_px'],2)) for p in rows])
    print('sensitivity',[(w,round(x['included_mean_px'],2),round(x['parameters'][2],3),round(x['parameters'][6],1)) for w,x in fits.items()])


def install():
    result=json.loads((OUT/'camera_fit.json').read_text())
    candidate=OUT/'main_cam_fit_candidate.xml'
    assert result['status']=='dry_run' and sha(CAM)==result['original_sha256']
    assert sha(candidate)==result['candidate_sha256'] and sha(SCENE)==result['scene_sha256']
    assert not subprocess.check_output(['git','-C',str(ROOT),'status','--porcelain','-uno'])
    before=CAM.read_bytes()
    preview=CAM.with_name('main_cam.xml.plan03.part')
    preview.write_bytes(candidate.read_bytes())
    preview.replace(CAM)
    try:
        m=mj.MjModel.from_xml_path(str(SCENE))
        d=mj.MjData(m)
        mj.mj_forward(m,d)
        cid=m.camera('main_cam').id
        np.testing.assert_allclose(d.cam_xpos[cid],result['camera_world_pos_m'],atol=1e-8)
        np.testing.assert_allclose(m.cam_fovy[cid],result['fov_y_deg'],atol=1e-8)
        assert sha(CAM)==result['candidate_sha256']
        subprocess.run(['git','-C',str(ROOT),'diff','--check'],check=True)
    except Exception:
        CAM.write_bytes(before)
        raise
    print('Camera XML installed and compiled',sha(CAM))


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--install',action='store_true')
    if p.parse_args().install:
        install()
    else:
        fit()
