"""Full 1124 pass, using the kit controls and the shared 15-frame tray scoring."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import json
import math
import os
from pathlib import Path
import traceback

import mujoco as mj
import numpy as np

from .survey import ROOT, dump
from .data import DemoData
from kit_goal import TrayPlacement, scene_for_goal, tray_geometry
from replay_kit import ReplayEnv, set_arm_state, joint_adr, fingers, contact_flags

def default_scene(placement):
    import re
    x,y=placement["scene_default_xy"]
    phi=math.radians(placement["scene_default_yaw_deg"])/2
    for f in [ROOT/"mujoco/scenes"/scene_for_goal("tray",p) for p in (False,True)]:
        s=f.read_text()
        val=f'<body name="target" pos="{x:.10f} {y:.10f} 0.4045" quat="{math.cos(phi):.10f} 0 0 {math.sin(phi):.10f}">'
        t,n=re.subn(r'<body name="target" pos="[^"]+"(?: quat="[^"]+")?>',val,s)
        assert n==1
        f.write_text(t)

def spawn(env,state,xy,yaw_deg, support_z=.380):
    m,d=env.m,env.d
    mj.mj_resetData(m,d)
    set_arm_state(m,d,state)
    q=np.radians(yaw_deg)/2
    a=joint_adr(m,"target_free")
    d.qpos[a:a+7]=[*xy,support_z+.0245,np.cos(q),0,0,np.sin(q)]
    mj.mj_forward(m,d)
    mj.mj_step(m,d,nstep=200)
    mj.mj_forward(m,d)
    env.obj_z0=float(d.xpos[env.obj_body,2]); env.step_count=0

def assess(m,d,groups,goal,judge):
    p=d.xpos[m.body("target").id].copy()
    R=d.xmat[m.body("target").id].reshape(3,3)
    bottom=float(p[2]-np.abs(R[2])@m.geom_size[m.geom("target_geom").id])
    tilt=float(np.degrees(np.arccos(np.clip(R[2,2],-1,1))))
    xmin,xmax,ymin,ymax=goal["inner_xy"]
    touch=contact_flags(m,d,groups)
    out=judge.update(m,d,inside=xmin<=p[0]<=xmax and ymin<=p[1]<=ymax,bottom=bottom,tilt=tilt,touch=touch)
    out.update(picked=all(touch) and bottom>.410,dropped=p[2]<.30)
    return out,p,tilt

def episode(arg):
    eid,states,actions,r,out=arg
    try:
        env=ReplayEnv(); m,d=env.m,env.d
        gs=fingers(m); goal=tray_geometry(m); judge=TrayPlacement(m,goal)
        xy=r["xy"]; yaw=r["yaw_deg"]
        # Starts visibly over the tray center use a tray-height initial bottom.
        over=.921<=xy[0]<=1.056 and -.013<=xy[1]<=.080
        spawn(env,states[0],xy,yaw,goal["floor_z"] if over else .380)
        q0=d.qpos.copy()
        delta_mm=1000*np.linalg.norm(d.xpos[env.obj_body,:2]-xy)
        first={}; frames=np.empty((len(actions),m.nq),np.float32)
        for i,a in enumerate(actions):
            env.step(a); mj.mj_forward(m,d)
            if not np.isfinite(d.qpos).all(): raise RuntimeError(f"non-finite qpos at {i}")
            status,pos,tilt=assess(m,d,gs,goal,judge)
            for k in ("picked","placed","dropped","on_tray_tilted"):
                if status[k]: first.setdefault(k,i)
            frames[i]=d.qpos
        np.savez_compressed(out/"traj"/f"ep{eid:03d}.npz",qpos=frames,initial_qpos=q0,
                            fps=30,real_state=states,actions=actions)
        env.close()
        return dict(episode=eid,status="ok",frames=len(actions),start_xy=xy,start_yaw_deg=yaw,
            start_support="tray" if over else "table",settling_drift_mm=float(delta_mm),
            first=first,placed=bool(status["placed"]),picked="picked" in first,dropped="dropped" in first,
            on_tray_tilted=bool(status["on_tray_tilted"]),ever_tray_tilted="on_tray_tilted" in first,
            final_xyz=pos.tolist(),final_tilt_deg=tilt)
    except Exception:
        return dict(episode=eid,status="error",traceback=traceback.format_exc())

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--goal",choices=["tray"],required=True); p.add_argument("--data",type=Path,required=True)
    p.add_argument("--out",type=Path,required=True); p.add_argument("--jobs",type=int,default=4)
    p.add_argument("--scene-default",action="store_true")
    args=p.parse_args()
    out=args.out.resolve()
    assert out.is_relative_to(ROOT/"runs")
    placement=json.loads((out/"placement.json").read_text())
    if args.scene_default: default_scene(placement)
    os.environ["SCENE"]=scene_for_goal(args.goal)
    data=DemoData(args.data); (out/"traj").mkdir(exist_ok=True)
    args_list=[(r["episode"],*data.episodes[r["episode"]][:2],r,out) for r in placement["poses"]]
    rec=[]
    with ProcessPoolExecutor(max_workers=args.jobs) as pool:
        for r in pool.map(episode,args_list):
            rec.append(r); print(json.dumps(r,ensure_ascii=False),flush=True)
    summary={k:sum(bool(r.get(k)) for r in rec) for k in ("picked","placed","dropped","on_tray_tilted","ever_tray_tilted")}
    summary.update(total=len(rec),errors=sum(r["status"]=="error" for r in rec),
                   tray_starts=sum(r.get("start_support")=="tray" for r in rec),
                   unsettled_3cm=sum(r.get("settling_drift_mm",0)>30 for r in rec))
    dump(out/"replay_results.json",dict(data=str(args.data),goal=args.goal,summary=summary,episodes=rec))
    print(summary,flush=True)
    raise SystemExit(bool(summary["errors"]))
if __name__=="__main__":
    main()
