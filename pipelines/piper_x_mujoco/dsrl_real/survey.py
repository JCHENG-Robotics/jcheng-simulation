"""Extract frame-zero evidence and gripper kinematics for the 1124 tray demonstrations."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np
import mujoco as mj
from PIL import Image, ImageDraw

from .data import DemoData

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/"tools"))
from replay_kit import fingers,fk,set_arm_state,joint_adr
from kit_goal import scene_for_goal

def dump(path,obj):
    path.write_text(json.dumps(obj,ensure_ascii=False,allow_nan=False,indent=2)+"\n")

def runs(mask):
    cuts=np.flatnonzero(np.diff(np.r_[False,mask,False]))
    return list(zip(cuts[::2],cuts[1::2]))

def grip(m,d,states,actions,groups):
    # Opening alone can be a closing transient. Demand a plateau and subsequent lift.
    spans=runs((actions[:,6]<20)&(states[:,6]>20))
    candidates=[]
    for b,e in spans:
        if e-b<20: continue
        actual=states[b:e,6]
        windows=np.lib.stride_tricks.sliding_window_view(actual,9)
        stable=(np.ptp(windows,axis=1)<=6)
        if not stable.any(): continue
        base,_=fk(m,d,states[b],groups)
        for j in np.flatnonzero(stable):
            i0=int(b+j)
            mid,vec=fk(m,d,states[i0+4],groups)
            for t in range(i0+9,e,5):
                p,_=fk(m,d,states[t],groups)
                if p[2]-base[2]>.03:
                    hold=actual[4:].astype(float)
                    hold=hold[np.abs(hold-np.median(windows[j]))<=8]
                    if not len(hold): continue
                    yaw=float((np.degrees(np.arctan2(vec[1],vec[0]))+180)%180-90)
                    candidates.append((e-b,dict(closed_frame=int(b),grasp_frame=i0+4,lift_frame=t,
                        release_frame=int(e),opening_pct=float(np.median(hold)),hold_range_pct=[float(min(hold)),float(max(hold))],
                        fk_xy=mid[:2].tolist(),fk_z=float(mid[2]),fk_yaw_deg=yaw)))
                    break
            if candidates and candidates[-1][1]["closed_frame"]==b: break
    return max(candidates,default=(0,None),key=lambda x:x[0])[1]

def project(m,d,cam,pts,w=640,h=480):
    c=m.camera(cam).id
    q=(np.asarray(pts)-d.cam_xpos[c])@d.cam_xmat[c].reshape(3,3)
    f=h/2/np.tan(np.radians(m.cam_fovy[c]/2))
    return np.c_[w/2+f*q[:,0]/-q[:,2], h/2-f*q[:,1]/-q[:,2]]

def main():
    p=argparse.ArgumentParser(); p.add_argument("data",type=Path); p.add_argument("out",type=Path)
    a=p.parse_args(); data=DemoData(a.data)
    a.out.mkdir(exist_ok=True,parents=True)
    frames=a.out/"real"; frames.mkdir(exist_ok=True)
    m=mj.MjModel.from_xml_path(str(ROOT/"mujoco/scenes"/scene_for_goal("tray")))
    d=mj.MjData(m); gs=fingers(m)
    records=[]
    stats={}
    for key,j in (("dataset_left",0),("dataset_right",7)):
        sd=np.concatenate([np.abs(np.diff(t[0][:,j:j+6],axis=0)) for t in data.episodes.values()])
        stats[key]=dict(mean_abs_pct_point_delta=np.mean(sd,axis=0).tolist(),max_abs_pct_point_delta=np.max(sd,axis=0).tolist())
    sheet=Image.new("RGB",(1280,1080)); draw=ImageDraw.Draw(sheet)
    for eid,(states,actions,task) in data.episodes.items():
        g=grip(m,d,states,actions,gs)
        frame=Image.fromarray(data.frame(eid,0,"top"))
        frame.save(frames/f"top_{eid:03d}.png")
        if eid%9==0 and eid<108:
            x=(eid//9)%4*320; y=(eid//9)//4*360
            sheet.paste(frame.resize((320,240)),(x,y+30))
            draw.text((x+8,y+7),f"ep {eid:03d}  grip {g and round(g['opening_pct'],1)}",fill="white")
        set_arm_state(m,d,states[0])
        proj=None if not g else project(m,d,"main_cam",[[*g["fk_xy"],.425]])[0].tolist()
        records.append(dict(episode=eid, length=len(states), task=task, grip=g, project_fk=proj))
    sheet.save(a.out/"montage.png")
    dump(a.out/"survey.json",dict(episodes=len(records),frames=data.info["total_frames"],fps=data.fps,
         features=data.info["features"],tasks=data.tasks,arm_motion=stats,records=records))
if __name__=="__main__": main()
