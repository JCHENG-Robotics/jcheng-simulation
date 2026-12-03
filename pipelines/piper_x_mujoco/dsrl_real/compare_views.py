"""Export like-for-like frame-zero views without touching the fitted cameras."""
import argparse
import json
import os
from pathlib import Path
import sys

from .data import DemoData

def main():
    p=argparse.ArgumentParser()
    p.add_argument("data",type=Path); p.add_argument("out",type=Path)
    a=p.parse_args(); root=Path(__file__).resolve().parents[1]
    sys.path.insert(0,str(root/"tools"))
    from eval_pi05_kit import require_idle_gpu,configure_egl
    require_idle_gpu(); configure_egl()
    import mujoco as mj
    import numpy as np
    from PIL import Image,ImageDraw
    from .survey import project,set_arm_state,dump
    from .replay_tray import joint_adr
    from kit_goal import scene_for_goal
    dset=DemoData(a.data)
    m=mj.MjModel.from_xml_path(str(root/"mujoco/scenes"/scene_for_goal("tray",True)))
    d=mj.MjData(m)
    a.out.mkdir(exist_ok=True)
    runs=a.out.parent
    pl=json.loads((runs/"placement.json").read_text())
    lookup={r["episode"]:r for r in pl["poses"]}
    results=[]
    cams=(("top","main_cam"),("right_wrist","wrist_cam_R"),("left_wrist","wrist_cam"))
    for ep in (0,18,36,60,89,95):
        r=lookup[ep]
        set_arm_state(m,d,dset.episodes[ep][0][0])
        q=np.radians(r["yaw_deg"])/2
        obj=joint_adr(m,"target_free")
        d.qpos[obj:obj+7]=[*r["xy"],.4025,np.cos(q),0,0,np.sin(q)]
        mj.mj_forward(m,d)
        panel=Image.new("RGB",(1280,3*510),"#222222")
        pen=ImageDraw.Draw(panel); loc={}
        with mj.Renderer(m,height=480,width=640) as rr:
            for j,(key,cam) in enumerate(cams):
                real=Image.fromarray(dset.frame(ep,0,key))
                rr.update_scene(d,camera=cam); sim=Image.fromarray(rr.render().copy())
                real.save(a.out/f"ep{ep:03d}_{key}_real.png")
                sim.save(a.out/f"ep{ep:03d}_{key}_sim.png")
                rr.enable_segmentation_rendering()
                rr.update_scene(d,camera=cam); s=rr.render().copy()
                rr.disable_segmentation_rendering()
                def box(ids):
                    y,x=np.nonzero(np.isin(s[:,:,0],ids)&(s[:,:,1]==int(mj.mjtObj.mjOBJ_GEOM)))
                    return None if len(x)==0 else [int(x.min()),int(y.min()),int(x.max()),int(y.max())]
                tray=m.body("tray").id
                loc[key]=dict(sim_box_bbox=box([m.geom("target_geom").id]),sim_tray_bbox=box(np.flatnonzero(m.geom_bodyid==tray)))
                panel.paste(real,(0,j*510+27)); panel.paste(sim,(640,j*510+27))
                pen.text((10,j*510+6),f"{ep:03d} {key} REAL",fill="white")
                pen.text((650,j*510+6),f"{ep:03d} {cam} SIM",fill="white")
        dst=a.out/f"ep{ep:03d}_side_by_side.png"
        panel.save(dst)
        results.append(dict(episode=ep,matches=loc))
    dump(a.out/"sim_boxes.json",results)
if __name__=="__main__": main()
