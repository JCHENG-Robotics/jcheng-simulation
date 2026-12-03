"""Batch Pi0.5 inference and run independent MuJoCo environments via spawn."""
from __future__ import annotations

import argparse
import ctypes
import hashlib
import json
import multiprocessing as mp
import os
from pathlib import Path
import subprocess
import time
import traceback

from pi05_offline_check import CKPT, DATA, DEFAULT_OUT, ROOT, FrozenPolicy, safe_runtime
import numpy as np
from kit_goal import TRAY_PLACEMENT_FRAMES, TrayPlacement, scene_for_goal

SCENE='single_arm_box_photo.xml'
TRACES=ROOT/'runs/replay_1123_v2'
CAMERAS=('top','left_wrist','right_wrist')
FLAGS=('reached','picked','placed','tipped','dropped','drop_in_transit','release_over_5s','never_released')


def write_json(path, payload):
    temp=path.with_suffix(path.suffix+'.part')
    temp.write_text(json.dumps(payload,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    temp.replace(path)


def require_idle_gpu():
    card=os.environ.get('CUDA_VISIBLE_DEVICES')
    if card not in ('0','1'):
        raise RuntimeError('Select one physical RTX 5090 before launching')
    report=subprocess.check_output(['nvidia-smi'],text=True)
    print(report,flush=True)
    for line in report.splitlines():
        fields=line.strip(' |').split()
        if len(fields)>5 and fields[0]==card and fields[1:3]==['N/A','N/A']:
            if 'Xorg' not in line:
                raise RuntimeError(f'GPU {card} has another process: {line}')
    pci=subprocess.check_output(['nvidia-smi','-i',card,'--query-gpu=pci.bus_id',
                                 '--format=csv,noheader'],text=True).strip().lower()
    node=(Path('/dev/dri/by-path')/f'pci-{pci[-12:]}-card').resolve(strict=True)
    os.environ.update(MUJOCO_GL='egl',__EGL_VENDOR_LIBRARY_FILENAMES='/usr/share/glvnd/egl_vendor.d/10_nvidia.json',
                      CUDA_DEVICE_ORDER='PCI_BUS_ID', PLAN03_EGL_DRM_NODE=str(node))


def configure_egl():
    from mujoco.egl import egl_ext as egl
    query=ctypes.CFUNCTYPE(ctypes.c_char_p,ctypes.c_void_p,ctypes.c_int)(
        egl.eglGetProcAddress(b'eglQueryDeviceStringEXT'))
    target=os.environ['PLAN03_EGL_DRM_NODE']
    for i,device in enumerate(egl.eglQueryDevicesEXT()):
        drm=query(device,0x3233)
        if drm and Path(os.fsdecode(drm)).resolve()==Path(target):
            os.environ['MUJOCO_EGL_DEVICE_ID']=str(i)
            return
    raise RuntimeError(f'Selected GPU is not an EGL device: {target}')


def initial_conditions(mode, count, seed, single_real_start=False):
    import pandas as pd
    data=[]
    for p in sorted((DATA/'data').rglob('*.parquet')):
        tab=pd.read_parquet(p,columns=['episode_index','frame_index','observation.state'])
        data.extend((int(r['episode_index']),np.asarray(r['observation.state']).tolist())
                    for _,r in tab[tab.frame_index==0].iterrows())
    starts=dict(data)
    replay=json.loads((TRACES/'results.json').read_text())['results']
    rows=sorted((r for r in replay if r['status']=='ok'),key=lambda r:r['episode'])
    assert len(rows)==48 and len(starts)==50
    rng=np.random.default_rng(seed)
    lower,upper=np.quantile([r['initial_xy'] for r in rows],[.05,.95],axis=0)
    jobs=[]
    repetitions = 1 if single_real_start else 2
    if mode=='real' and count>repetitions*len(rows):
        raise ValueError('Real starts are the 48 v2 starts with two repetitions each')
    for eid in range(count):
        if mode=='real':
            row=rows[eid//repetitions]
            home_ep=row['episode']
            xy,yaw=row['initial_xy'],row['initial_yaw_rad']
            box_ep=home_ep
        else:
            home_ep=rows[int(rng.integers(len(rows)))]['episode']
            row=rows[int(rng.integers(len(rows)))]
            box_ep=row['episode']
            xy=rng.uniform(lower,upper).tolist()
            yaw=row['initial_yaw_rad']+np.deg2rad(rng.uniform(-5,5))
        jobs.append(dict(episode=eid,mode=mode,home_ep=home_ep,box_ep=box_ep,
                         initial_xy=xy,initial_yaw_rad=float(yaw),home_state=starts[home_ep],
                         noise_seed=int(rng.integers(0,2**62,dtype=np.int64))))
    return jobs,dict(real_pool=48,random_xy_p05=lower.tolist(),random_xy_p95=upper.tolist())


def geometry(env, groups, goal, tray_placement=None):
    from replay_kit import TABLE_Z, contact_flags, finger_centers
    m,d=env.m,env.d
    gid=m.geom('target_geom').id
    p=d.geom_xpos[gid]
    orient=d.geom_xmat[gid].reshape(3,3)
    bottom=float(p[2]-np.abs(orient[2])@m.geom_size[gid])
    tilt=float(np.rad2deg(np.arccos(np.clip(orient[2,2],-1,1))))
    center=finger_centers(d,groups).mean(axis=0)
    xmin,xmax,ymin,ymax=goal['inner_xy']
    inside=bool(xmin <= p[0] <= xmax and ymin <= p[1] <= ymax)
    touch=contact_flags(m,d,groups)
    row = dict(xyz=p.tolist(),distance=float(np.linalg.norm(p-center)),
                offset_xyz=(center-p).tolist(),bottom=bottom,tilt=tilt,
                inside=inside,contact=touch,held=all(touch),
                over_goal=bool(inside and all(touch) and bottom>TABLE_Z+.03),
                dropped=bool(p[2]<.30),
                placed=bool(inside and not any(touch) and tilt<15))
    if tray_placement is not None:
        row.update(tray_placement.update(m, d, inside=inside, bottom=bottom, tilt=tilt, touch=touch))
    return row


class Episode:
    def __init__(self, env, job, out, maximum, goal_mode='frame'):
        from replay_kit import fingers, goal_geometry
        self.env,self.job,self.out,self.maximum=env,job,out,maximum
        self.group,self.goal=fingers(env.m),goal_geometry(env.m,goal_mode)
        self.tray_placement=TrayPlacement(env.m,self.goal) if goal_mode=='tray' else None
        self.started=time.monotonic()
        self.initialize()
        self.initial_qpos=env.d.qpos.copy()
        self.rows=[]
        self.qpos=[]
        self.actions=[]
        self.events={}
        self.closest=1e6
        self.stable_frames=0
        self.hand_lost_frames=0

    def initialize(self):
        from replay_kit import initialize
        job=self.job
        initialize(self.env,np.asarray(job['home_state']),job['initial_xy'],job['initial_yaw_rad'])

    def update_record(self, record):
        """Allow a continuation to add diagnostics without changing legacy records."""

    def record_first(self,name,frame):
        self.events.setdefault(name,frame)

    def advance(self, actions):
        from replay_kit import TABLE_Z
        import mujoco as mj
        for action in actions:
            self.env.step(action)
            # Step's final integration updates qpos after derived geom positions.
            mj.mj_forward(self.env.m,self.env.d)
            row=geometry(self.env,self.group,self.goal,self.tray_placement)
            frame=len(self.rows)+1
            if row['distance']<self.closest:
                self.closest=row['distance']
                self.closest_offset=row['offset_xyz']
            if row['distance']<.05:
                self.record_first('reached',frame)
            if row['held'] and row['bottom']-TABLE_Z>.03:
                self.record_first('picked',frame)
            if row['over_goal']:
                self.record_first('above_goal',frame)
            if row['placed']:
                self.record_first('placed',frame)
            if row.get('on_tray_tilted'):
                self.record_first('on_tray_tilted',frame)
            if row['dropped']:
                self.record_first('dropped',frame)
            if 'picked' in self.events:
                self.hand_lost_frames=0 if row['held'] else self.hand_lost_frames+1
                if self.hand_lost_frames>=3:
                    lost_at=frame-2
                    self.record_first('lost_hold',lost_at)
                    if 'above_goal' not in self.events or lost_at<self.events['above_goal']:
                        self.record_first('drop_in_transit',lost_at)
                if 'above_goal' in self.events and not any(row['contact']):
                    self.record_first('released_after_goal',frame)
            if action[6]<20 and 'first_close_command' not in self.events:
                self.record_first('first_close_command',frame)
                self.first_close_offset=row['offset_xyz']
            self.qpos.append(self.env.d.qpos.copy())
            self.rows.append(row)
            self.actions.append(action.copy())
            if self.tray_placement is not None:
                self.stable_frames=self.tray_placement.consecutive
            else:
                settled=abs(row['bottom']-TABLE_Z)<.008
                self.stable_frames=self.stable_frames+1 if row['placed'] and settled else 0
            if self.stable_frames>=TRAY_PLACEMENT_FRAMES or frame>=self.maximum:
                return self.finish()
        return None

    def finish(self):
        event=self.events
        last=self.rows[-1]
        reached,picked='reached' in event,'picked' in event
        placed,tipped,dropped=last['placed'],last['tilt']>=15,'dropped' in event
        above,release=event.get('above_goal'),event.get('released_after_goal')
        delay=(release-above)/30 if release is not None else None
        never=above is not None and release is None
        wait_at_end=(len(self.rows)-above)/30 if never else None
        if placed:
            reason='盒子最终已松开，中心在红框内且平放。'
        elif dropped:
            reason='盒子掉到桌下。'
        elif not reached:
            reason=f'夹爪最近也离盒子 {self.closest*100:.1f} 厘米，没够到。'
        elif not picked:
            reason='夹爪靠近过盒子，但没有双指接触并抬离桌面 3 厘米。'
        elif never:
            reason='盒子到过红框上方，到本局结束仍未完全松开。'
        elif 'drop_in_transit' in event:
            reason='夹起后、到红框上方前失去夹持。'
        elif tipped:
            reason='盒子最终侧翻或倾斜至少 15 度。'
        elif not last['inside']:
            reason='盒子最后落在红框外。'
        elif any(last['contact']):
            reason='结束时夹爪仍碰着盒子。'
        else:
            reason='结束时未同时满足放好条件。'
        if self.tray_placement is not None:
            reason=reason.replace('红框','托盘放盒区')
            if placed:
                reason='盒子已松开，在托盘放盒区内平放满 15 帧。'
            elif last['on_tray_tilted']:
                reason='盒子碰到了托盘，但没有平放进放盒区。'
            elif last['tray_placement_frames']:
                reason='放置姿态合格，但未连续保持 15 帧。'
            elif last['inside'] and last['tilt']<15 and not any(last['contact']) and not last['tray_floor_height_ok']:
                reason='盒底没有到达托盘底板高度的 ±5 毫米范围。'
        center=self.goal['actual_center_xy']
        record=dict(**self.job,status='ok',frames=len(self.rows),reached=reached,picked=picked,
                    placed=placed,tipped=bool(tipped),dropped=dropped,drop_in_transit='drop_in_transit' in event,
                    release_over_5s=bool((delay is not None and delay>5) or (wait_at_end is not None and wait_at_end>5)),
                    never_released=bool(never),release_delay_s=delay,unreleased_duration_s=wait_at_end,
                    first_pick_frame=event.get('picked'),first_placed_frame=event.get('placed'),
                    t_g=event.get('picked',0),t_release=event.get('released_after_goal'),
                    events=event,closest_distance_cm=self.closest*100,closest_offset_xyz_m=self.closest_offset,
                    first_close_offset_xyz_m=getattr(self,'first_close_offset',None),
                    final_box_xyz=last['xyz'],final_tilt_deg=last['tilt'],
                    final_any_finger_contact=any(last['contact']),final_in_inner=last['inside'],
                    final_err_xy=float(np.linalg.norm(np.asarray(last['xyz'][:2])-center)),
                    reason=reason,elapsed_s=time.monotonic()-self.started)
        if self.tray_placement is not None:
            record.update({k:last[k] for k in ('on_tray_tilted','tray_contact',
                                                'tray_floor_height_ok','tray_placement_frames')})
        self.update_record(record)
        m=self.env.m
        dest=self.out/'traj'/f"ep{self.job['episode']:02d}.npz"
        part=dest.with_suffix('.npz.part')
        with part.open('wb') as f:
            np.savez_compressed(f,qpos=self.qpos,initial_qpos=self.initial_qpos,actions=self.actions,
                box_bottom_z=[r['bottom'] for r in self.rows],box_xyz=[r['xyz'] for r in self.rows],
                finger_contact=[r['contact'] for r in self.rows],
                gripper_distance=[r['distance'] for r in self.rows],
                fps=np.array(30),joint_names=[m.joint(j).name for j in range(m.njnt)],
                joint_qposadr=m.jnt_qposadr.copy(),result_json=np.array(json.dumps(record,ensure_ascii=False)))
        part.replace(dest)
        return record


def worker(pipe, out, maximum, variant, goal_mode='frame'):
    env=None
    try:
        configure_egl()
        os.environ['SCENE']=scene_for_goal(goal_mode, photo=True)
        from envs.grasp_env import GraspEnv
        class ChunkEnv(GraspEnv):
            # Reuse the environment's physics without drawing three images at
            # every 30 Hz action tick. Observe once per 50-action chunk.
            def observe(self):
                return None
        env=ChunkEnv()
        transform = None
        if variant is not None:
            from visual_variant import apply_variant, top_transform
            apply_variant(env.m, variant)
            transform = top_transform(env.m, variant, env.h, env.w)

        def observe():
            observation = GraspEnv.observe(env)
            if transform is not None:
                observation['images']['top'] = transform(observation['images']['top'])
            return observation
        from OpenGL import GL
        env.renderer
        renderer=GL.glGetString(GL.GL_RENDERER).decode()
        assert 'RTX 5090' in renderer,renderer
        pipe.send(('ready',renderer))
        active=None
        while True:
            cmd,payload=pipe.recv()
            if cmd=='close':
                break
            try:
                if cmd=='reset':
                    if 'control' in payload:
                        from handoff_pi05_kit import HandoffEpisode
                        active=HandoffEpisode(env,payload,out,maximum,goal_mode)
                        if active.bad_reasons:
                            pipe.send(('done',active.rejected()))
                            active=None
                            continue
                        if payload['control']!='model':
                            pipe.send(('done',active.run_control()))
                            active=None
                            continue
                    else:
                        active=Episode(env,payload,out,maximum,goal_mode)
                    pipe.send(('obs',observe()))
                elif cmd=='step':
                    result=active.advance(payload)
                    if result is None:
                        pipe.send(('obs',observe()))
                    else:
                        pipe.send(('done',result))
                        active=None
                else:
                    raise RuntimeError(f'Unknown command {cmd}')
            except Exception:
                pipe.send(('error',traceback.format_exc()))
                active=None
    except EOFError:
        pass
    except Exception:
        pipe.send(('error',traceback.format_exc()))
    finally:
        if env is not None:
            env.close()
        pipe.close()


def receive(pipe):
    if not pipe.poll(120):
        raise TimeoutError('MuJoCo worker did not reply within 120 seconds')
    return pipe.recv()


def run(args,out):
    import torch
    if (out/'results.json').exists():
        raise FileExistsError('Use a fresh output path to preserve the previous run')
    (out/'traj').mkdir()
    check=out/'offline_inputs.npz'
    check.symlink_to(DEFAULT_OUT/'offline_inputs.npz')
    flags=FLAGS+('on_tray_tilted',) if args.goal=='tray' else FLAGS
    if args.init=='handoff':
        from handoff_pi05_kit import handoff_jobs, FLAGS as HANDOFF_FLAGS
        jobs,pool=handoff_jobs(args.stage,args.handoff_control,args.episodes,args.seed,args.exec_steps,
                               settle_check=args.settle_check,settle_target=args.settle_target)
        flags+=HANDOFF_FLAGS
    else:
        jobs,pool=initial_conditions(args.init,args.episodes,args.seed, args.variant is not None)
    write_json(out/'initial_conditions.json',dict(episodes=jobs,**pool))
    context=mp.get_context('spawn')
    processes=[]
    pipes=[]
    results=[]
    gpu=[]
    begin=time.monotonic()
    try:
        for _ in range(min(args.n_envs,len(jobs))):
            parent,child=context.Pipe()
            p=context.Process(target=worker,args=(child,out,args.max_steps,args.variant,args.goal))
            p.start()
            child.close()
            processes.append(p)
            pipes.append(parent)
        for pipe in pipes:
            kind,message=receive(pipe)
            if kind!='ready':
                raise RuntimeError(message)
            gpu.append(message)
        print('EGL',os.environ['PLAN03_EGL_DRM_NODE'],gpu,flush=True)
        policy=FrozenPolicy(args.ckpt,out)
        torch.cuda.reset_peak_memory_stats()
        for offset in range(0,len(jobs),len(pipes)):
            batch=jobs[offset:offset+len(pipes)]
            batch_start=time.monotonic()
            generators=[torch.Generator().manual_seed(r['noise_seed']) if r['noise_seed'] is not None else None
                        for r in batch]
            for i,job in enumerate(batch):
                pipes[i].send(('reset',job))
            pending=list(range(len(batch)))
            while pending:
                observations={}
                for i in pending:
                    # EOF/timeout is a process-level failure. Surface it rather
                    # than manufacturing results for episodes that did not run.
                    kind,value=receive(pipes[i])
                    if kind=='obs':
                        observations[i]=value
                    elif kind=='done':
                        results.append(value)
                        print('EPISODE',value['mode'],value['episode'],value['frames'],value['reason'],flush=True)
                    elif kind=='error':
                        results.append(dict(**batch[i],status='error',reason=value))
                        print('EPISODE_ERROR',batch[i]['episode'],value,flush=True)
                    else:
                        raise RuntimeError(f'Unexpected response {kind}')
                pending=list(observations)
                if not pending:
                    break
                images={cam:np.stack([observations[i]['images'][cam] for i in pending]) for cam in CAMERAS}
                state=np.stack([observations[i]['state'] for i in pending])
                noise=np.stack([torch.randn((50,32),generator=generators[i]).numpy() for i in pending])
                actions=policy.predict(images,state,noise)
                for i,block in zip(pending,actions,strict=True):
                    pipes[i].send(('step',block[:args.exec_steps]))
            progress=dict(results=sorted(results,key=lambda r:r['episode']),expected=len(jobs))
            write_json(out/'progress.json',progress)
            print('BATCH',len(results),'of',len(jobs),'seconds',round(time.monotonic()-batch_start,2),flush=True)
        peak_allocated=torch.cuda.max_memory_allocated()/2**20
        peak_reserved=torch.cuda.max_memory_reserved()/2**20
    finally:
        for p,pipe in zip(processes,pipes,strict=True):
            if p.is_alive():
                try:
                    pipe.send(('close',None))
                except OSError:
                    pass
            pipe.close()
        for p in processes:
            p.join(timeout=4)
            if p.is_alive():
                p.terminate()
                p.join(timeout=4)
    assert len(results)==len(jobs) and len({r['episode'] for r in results})==len(jobs)
    results.sort(key=lambda r:r['episode'])
    wall=time.monotonic()-begin
    valid=[r for r in results if r['status']=='ok']
    loaded=json.loads((out/'offline_load.json').read_text())
    model_files=[args.ckpt/'config.json',args.ckpt/'policy_preprocessor.json',args.ckpt/'policy_postprocessor.json']
    scene_files=[ROOT/'mujoco/scenes'/scene_for_goal(args.goal, photo=True),ROOT/'mujoco/parts/main_cam.xml']
    if args.goal=='tray':
        scene_files.append(ROOT/'mujoco/parts/tray.xml')
    payload=dict(data=str(DATA),mode=args.init,checkpoint=str(args.ckpt),started_episodes=len(results),
                 completed_episodes=len(valid),error_count=sum(r['status']=='error' for r in results),results=results,
                 seed=args.seed,n_envs=args.n_envs,max_steps=args.max_steps,wall_seconds=wall,
                 seconds_per_episode=wall/len(results),torch_peak_allocated_mib=peak_allocated,
                 torch_peak_reserved_mib=peak_reserved,egl_node=os.environ['PLAN03_EGL_DRM_NODE'],
                 cuda_visible_devices=os.environ['CUDA_VISIBLE_DEVICES'],egl_renderers=gpu,
                 cuda_name=loaded['device'],source_config_sha256={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in model_files+scene_files},
                 counts={key:sum(bool(r[key]) for r in valid) for key in flags},**pool)
    if args.init=='handoff':
        payload['bad_start_count']=sum(r['status']=='bad_start' for r in results)
    elif args.exec_steps!=50:
        payload['exec_steps']=args.exec_steps
    if args.goal=='tray':
        payload['goal']='tray'
    if args.variant is not None:
        payload['variant'] = args.variant
    write_json(out/'results.json',payload)
    print('SUMMARY',{key:payload[key] for key in ('completed_episodes','error_count','seconds_per_episode','torch_peak_reserved_mib','counts')},flush=True)
    return payload


def run_cpu_handoff(args,out):
    from handoff_pi05_kit import HandoffEpisode, handoff_jobs
    from replay_kit import ReplayEnv, runtime_check

    runtime_check()
    jobs,pool=handoff_jobs(args.stage,args.handoff_control,args.episodes,args.seed,args.exec_steps,
                           settle_check=args.settle_check,settle_target=args.settle_target)
    if (out/'results.json').exists():
        raise FileExistsError('Use a fresh output path to preserve the previous run')
    if not args.settle_only:
        (out/'traj').mkdir()
    write_json(out/'initial_conditions.json',dict(episodes=jobs,**pool))
    env=ReplayEnv()
    results=[]
    try:
        for job in jobs:
            episode=HandoffEpisode(env,job,out,args.max_steps,args.goal)
            if episode.bad_reasons:
                result=episode.rejected()
            elif args.settle_only:
                result=dict(**job,status='start_ok',frames=0,settle=episode.settle)
            else:
                result=episode.run_control()
            results.append(result)
            print('EPISODE',job['mode'],job['source_episode'],result['status'],result['frames'],flush=True)
    finally:
        env.close()
    completed=[r for r in results if r['status']=='ok']
    bad_starts=sum(r['status']=='bad_start' for r in results)
    payload=dict(
        **pool,backend='cpu',settle_only=args.settle_only,settle_check=args.settle_check,
        settle_target=args.settle_target,max_steps=args.max_steps,seed=args.seed,
        started_episodes=len(jobs),passed_start_count=len(jobs)-bad_starts,bad_start_count=bad_starts,
        completed_episodes=len(completed),placed_count=sum(r['placed'] for r in completed),
        error_count=0,results=results,
    )
    if args.goal=='tray':
        payload.update(goal='tray', on_tray_tilted_count=sum(r['on_tray_tilted'] for r in completed))
    write_json(out/'results.json',payload)
    print('CPU SUMMARY', {key:payload[key] for key in
          ('started_episodes','passed_start_count','completed_episodes','placed_count')},flush=True)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--ckpt',type=Path,default=CKPT)
    p.add_argument('--episodes',type=int)
    p.add_argument('--n-envs',type=int,default=4)
    p.add_argument('--seed',type=int,default=0)
    p.add_argument('--max-steps',type=int)
    p.add_argument('--out',required=True,type=Path)
    p.add_argument('--videos',type=int,default=0)
    p.add_argument('--goal',choices=('frame','tray'),default='frame')
    p.add_argument('--variant-json',type=Path)
    p.add_argument('--init',choices=['real','random','handoff'],required=True)
    p.add_argument('--stage',choices=['S0','S1','S2','S3','S4'])
    p.add_argument('--handoff-control',choices=['all','model','human','hold'])
    p.add_argument('--exec-steps',type=int,default=50)
    p.add_argument('--settle-check',choices=['world','gripper'],default='world')
    p.add_argument('--settle-target',choices=['action','qpos'],default='action')
    p.add_argument('--handoff-cpu',action='store_true',
                   help='Run a human or hold handoff without a policy or renderer')
    p.add_argument('--settle-only',action='store_true',
                   help='Only inspect starting states in CPU handoff mode')
    args=p.parse_args()
    if args.init=='handoff':
        if args.stage is None or args.variant_json is not None:
            p.error('Handoff requires --stage and uses the installed scene without a variant')
        args.handoff_control=args.handoff_control or 'all'
    elif (args.episodes is None or args.stage is not None or args.handoff_control is not None
          or args.settle_check!='world' or args.settle_target!='action'):
        p.error('Real/random require --episodes and accept no handoff options')
    if args.handoff_cpu and (args.init!='handoff' or args.handoff_control not in ('human','hold')
                             or args.videos or args.n_envs!=1):
        p.error('CPU handoff requires --handoff-control human|hold, --n-envs 1 and no videos')
    if args.settle_only and not args.handoff_cpu:
        p.error('--settle-only requires --handoff-cpu')
    if args.max_steps is None:
        args.max_steps=600 if args.init=='handoff' else 1500
    if (min(args.n_envs,args.max_steps)<=0 or (args.episodes is not None and args.episodes<=0)
            or args.videos<0 or not 1<=args.exec_steps<=50 or args.seed<0):
        p.error('Positive episodes, n-envs and max-steps required, videos must be nonnegative')
    args.variant = None
    if args.variant_json is not None:
        from visual_variant import load_variant
        args.variant = load_variant(args.variant_json)
    if not args.handoff_cpu:
        args.ckpt=args.ckpt.expanduser().resolve()
    out=args.out.expanduser().resolve()
    safe_runtime(out)
    # Needed before workers import grasp_env, since it is not a package install.
    os.environ['PYTHONPATH']=str(ROOT/'mujoco')+os.pathsep+os.environ.get('PYTHONPATH','')
    import sys
    sys.path.insert(0,str(ROOT/'mujoco'))
    os.chdir(out)
    if args.handoff_cpu:
        os.environ.update(MUJOCO_GL='disable',CUDA_VISIBLE_DEVICES='',SCENE=scene_for_goal(args.goal, photo=True),
                          OMP_NUM_THREADS='1',MKL_NUM_THREADS='1')
        run_cpu_handoff(args,out)
        return
    require_idle_gpu()
    payload=run(args,out)
    if args.videos:
        from eval_kit_videos import render_videos
        render_videos(out,payload,args.videos)
    if args.init=='handoff' and payload['error_count']:
        raise SystemExit(1)


if __name__=='__main__':
    main()
