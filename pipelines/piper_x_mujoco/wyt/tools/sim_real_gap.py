"""Plan 03: compare actions from paired real and simulated observations."""
import hashlib
import itertools
import json
import os
from pathlib import Path
import time

from pi05_offline_check import CAMERAS, CKPT, DEFAULT_OUT as OUT, ROOT, SEEDS, FrozenPolicy, dump, safe_runtime
import numpy as np

GAP = OUT/'gap'
REPLAY = ROOT/'runs/replay_1123_v2'
CAM = ROOT/'mujoco/parts/main_cam.xml'


def read_inputs():
    with np.load(OUT/'offline_inputs.npz',allow_pickle=False) as data:
        return {key:data[key] for key in ['states', *[f'images_{k}' for k in CAMERAS]]}


def render():
    import xml.etree.ElementTree as ET
    from fit_main_cam import choose_software_egl, first_frame_model, mj
    from replay_kit import set_arm_state, joint_adr
    _,m,d=first_frame_model()
    fit=json.loads((OUT/'camera_fit.json').read_text())
    candidate_hash=hashlib.sha256(CAM.read_bytes()).hexdigest()
    assert candidate_hash==fit['candidate_sha256']
    old_source=OUT/'main_cam_before.xml'
    assert hashlib.sha256(old_source.read_bytes()).hexdigest()==fit['original_sha256']
    old=ET.parse(old_source).find("./worldbody/body/body[@name='main_cam_body']")
    b=m.body('main_cam_body').id
    c=m.camera('main_cam').id
    cameras=dict(top='main_cam',left_wrist='wrist_cam',right_wrist='wrist_cam_R')
    before=(np.fromstring(old.get('pos'),sep=' '),np.fromstring(old.get('quat'),sep=' '),
            float(old.find('camera').get('fovy')))
    after=(m.body_pos[b].copy(),m.body_quat[b].copy(),float(m.cam_fovy[c]))
    with np.load(OUT/'offline_inputs.npz',allow_pickle=False) as inputs:
        states=inputs['states']
    samples=json.loads((OUT/'offline_samples.json').read_text())
    replay={r['episode']:r for r in json.loads((REPLAY/'results.json').read_text())['results']}
    box_adr=joint_adr(m,'target_free')
    frames={}
    info=[]
    choose_software_egl()
    with mj.Renderer(m,height=480,width=640) as renderer:
        from OpenGL import GL
        gl=GL.glGetString(GL.GL_RENDERER).decode()
        assert 'llvmpipe' in gl.lower() or 'softpipe' in gl.lower(),gl
        for i,(s,state) in enumerate(zip(samples,states,strict=True)):
            eid,frame=s['episode'],s['frame']
            r=replay[eid]
            with np.load(REPLAY/'traj'/f'ep{eid:02d}.npz',allow_pickle=False) as track:
                assert track['frame_index'][frame]==frame and track['qpos'].shape[1]==m.nq
                assert np.array_equal(track['joint_qposadr'],m.jnt_qposadr)
                replay_frame=track['qpos'][frame]
                contact=track['finger_contact'][frame]
                base=track['initial_qpos'][box_adr:box_adr+7].copy()
            in_hand=bool(s['t_g']<=frame<s['t_release'] or (frame>=s['t_c'] and np.asarray(contact).all()))
            mj.mj_resetData(m,d)
            set_arm_state(m,d,state)
            if in_hand:
                # Keep the real observation state for policy input, but copy the
                # replayed arm and box together for rendering a consistent grasp.
                d.qpos[:]=replay_frame
            else:
                yaw=r['initial_yaw_rad']
                base[:2]=r['initial_xy']
                base[3:]=[np.cos(yaw/2),0,0,np.sin(yaw/2)]
                d.qpos[box_adr:box_adr+7]=base
            for mode,(pos,quat,fovy) in [('before',before),('after',after)]:
                m.body_pos[b]=pos
                m.body_quat[b]=quat/np.linalg.norm(quat)
                m.cam_fovy[c]=fovy
                mj.mj_forward(m,d)
                for cam,model_name in cameras.items():
                    if (mode,cam) not in frames:
                        frames[mode,cam]=np.empty((len(samples),480,640,3),np.uint8)
                    renderer.update_scene(d,camera=model_name)
                    frames[mode,cam][i]=renderer.render()
            info.append(dict(episode=eid,frame=frame,phase=s['phase'],in_hand=in_hand,
                             simulated_pose_source='replay_qpos' if in_hand else 'real_state_and_initial_box',
                             replay_finger_contact=np.asarray(contact).tolist()))
            print('RENDER',eid,frame,in_hand,flush=True)
    np.savez_compressed(GAP/'sim_gap_images.npz', **{f'{mode}_{cam}':v for (mode,cam),v in frames.items()})
    dump(GAP,'gap_render.json',dict(samples=info,renderer=gl,camera_before=fit['original_sha256'],
                                  camera_after=candidate_hash,scene=fit['scene_sha256']))


def describe_diff(diff):
    diff=np.abs(diff)
    return dict(all14=float(diff.mean()),right_arm=float(diff[...,:6].mean()),
                right_gripper=float(diff[...,6].mean()),
                per_dimension=diff.mean(axis=tuple(range(diff.ndim-1))).tolist())


def predict():
    import torch
    assert os.environ.get('CUDA_VISIBLE_DEVICES') in ('0','1')
    data=read_inputs()
    samples=json.loads((OUT/'offline_samples.json').read_text())
    with np.load(GAP/'sim_gap_images.npz',allow_pickle=False) as z:
        images={key:z[key] for key in z.files}
    with np.load(OUT/'offline_predictions.npz',allow_pickle=False) as z:
        cached=z['predictions']
    # FrozenPolicy records loading/normalization evidence inside this step directory.
    shared=GAP/'offline_inputs.npz'
    if not shared.exists():
        shared.symlink_to(OUT/'offline_inputs.npz')
    assert shared.resolve()==(OUT/'offline_inputs.npz').resolve()
    policy=FrozenPolicy(CKPT,GAP)
    groups=('real','before','after')
    result=np.empty((3,3,30,50,14),dtype=np.float32)
    started=time.monotonic()
    for g,mode in enumerate(groups):
        for s,seed in enumerate(SEEDS):
            for first in range(0,len(samples),3):
                selection=samples[first:first+3]
                stack=np.stack([torch.randn((50,32),generator=torch.Generator().manual_seed(
                    seed+10000*r['episode']+r['frame'])).numpy() for r in selection])
                batch={cam:(data[f'images_{cam}'] if mode=='real' else images[f'{mode}_{cam}'])[first:first+3]
                       for cam in CAMERAS}
                result[g,s,first:first+3]=policy.predict(batch,data['states'][first:first+3],stack)
            print('PREDICT',mode,seed,round(time.monotonic()-started,2),flush=True)
    # Measure cache reproduction, then compare all fresh groups against the
    # fresh real outputs. The black reference uses the matching offline noise.
    real,before,after=result
    repeat=describe_diff(real-cached[0])
    metrics=dict(real_vs_sim_before=describe_diff(before-real),
                 real_vs_sim_after=describe_diff(after-real),
                 seed_noise=describe_diff(np.stack([real[a]-real[b] for a,b in itertools.combinations(range(3),2)])),
                 real_vs_black=describe_diff(cached[1]-cached[0]),
                 offline_real_reproduction=repeat,
                 swaps_vs_real=describe_diff(cached[2]-cached[0]))
    details=[dict(**sample, **{name:describe_diff(group[:,i]-real[:,i])
                               for name,group in [('before',before),('after',after)]})
             for i,sample in enumerate(samples)]
    np.savez_compressed(GAP/'gap_predictions.npz',predictions=result,groups=groups,seeds=SEEDS)
    dump(OUT,'sim_real_gap.json',dict(metrics=metrics,sample_count=len(samples),seeds=SEEDS,
         render=json.loads((GAP/'gap_render.json').read_text()),samples=details,elapsed_s=time.monotonic()-started,
         gpu_peak_reserved_mib=torch.cuda.max_memory_reserved()/2**20))
    print(json.dumps(metrics,ensure_ascii=False),flush=True)


if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser()
    parser.add_argument('mode',choices=['render','predict'])
    args=parser.parse_args()
    safe_runtime(GAP)
    if args.mode=='render':
        render()
    else:
        predict()
