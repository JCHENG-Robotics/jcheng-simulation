#!/usr/bin/env python3
"""Desktop viewer and EGL exports share exactly the same qpos playback path."""
from __future__ import annotations

import argparse
from collections import deque
import io
import json
import os
from pathlib import Path
import subprocess
import sys
import time

sys.dont_write_bytecode=True
os.environ.setdefault("__GL_SHADER_DISK_CACHE","0")
if "--offscreen" in sys.argv or "--videos" in sys.argv:
    os.environ.setdefault("MUJOCO_GL","egl")
from replay_kit import (ROOT, PROJECT, PYTHON, ReplayEnv, allowed_output, runtime_check,
                        initialize, load_episodes)
from kit_goal import scene_for_goal
import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw


def signature(m):
    return dict(nq=m.nq,nv=m.nv,joint_names=[m.joint(j).name for j in range(m.njnt)],
                qposadr=m.jnt_qposadr.tolist(),joint_types=m.jnt_type.tolist())


def checked_photo_model(goal="frame"):
    plain=mj.MjModel.from_xml_path(str(PROJECT/"scenes"/scene_for_goal(goal)))
    photo=mj.MjModel.from_xml_path(str(PROJECT/"scenes"/scene_for_goal(goal, photo=True)))
    if signature(plain)!=signature(photo):
        raise ValueError("Plain/photo nq or joint order differs; refusing playback")
    print("Plain/photo model layouts match:",signature(photo),flush=True)
    return photo


class Track:
    def __init__(self,run,eid,m):
        self.eid=eid
        with np.load(Path(run)/"traj"/f"ep{eid:02d}.npz",allow_pickle=False) as z:
            self.qpos=z["qpos"].copy()
            self.result=json.loads(str(z["result_json"]))
            self.bottom=z["box_bottom_z"].copy()
            if self.qpos.shape!=(self.result["frames"],m.nq): raise ValueError("Track shape mismatch")
            if z["joint_names"].tolist()!=signature(m)["joint_names"]: raise ValueError("Track joint names mismatch")
            if not np.array_equal(z["joint_qposadr"],m.jnt_qposadr): raise ValueError("Track addresses mismatch")
            if int(z["fps"])!=30: raise ValueError("Expected 30 fps")
        if not np.isfinite(self.qpos).all(): raise ValueError("Nonfinite trajectory")

    def apply(self,m,d,frame):
        """Only FK: no step(), no contact integration, identical for all exports/viewer."""
        d.qpos[:]=self.qpos[frame]
        d.qvel[:]=0
        d.time=(frame+1)/30
        mj.mj_forward(m,d)

    def auto_frames(self):
        r=self.result
        return [r["t_g"],int(np.argmax(self.bottom)),r["t_release"] if r["t_release"] is not None else len(self.qpos)-1]


def all_results(run):
    return json.loads((Path(run)/"results.json").read_text())


def available(run,failed=False):
    payload=all_results(run)
    return [r["episode"] for r in payload["results"] if r["status"]=="ok" and
            (not failed or not r["placed"]) and (Path(run)/"traj"/f"ep{r['episode']:02d}.npz").is_file()]


class Offscreen:
    def __init__(self,goal="frame"):
        self.m=checked_photo_model(goal); self.d=mj.MjData(self.m)
        # Exactly one Renderer for the process, also reused between episodes.
        self.renderer=mj.Renderer(self.m,height=480,width=640)

    def render(self,track,frame):
        track.apply(self.m,self.d,frame)
        images=[]
        for cam in ("main_cam","wrist_cam_R"):
            self.renderer.update_scene(self.d,camera=cam)
            images.append(self.renderer.render().copy())
        img=Image.fromarray(np.concatenate(images,axis=1))
        draw=ImageDraw.Draw(img)
        draw.rectangle((0,0,1279,22),fill=(0,0,0))
        draw.text((8,5),f"ep{track.eid:02d} frame {frame}/{len(track.qpos)-1}   TOP | RIGHT WRIST   picked={track.result['picked']} placed={track.result['placed']}",fill="white")
        return img

    def close(self): self.renderer.close()


def real_pair(data,eid,frame):
    import pandas as pd
    root=Path(data); meta=pd.concat([pd.read_parquet(p) for p in (root/"meta/episodes").rglob("*.parquet")])
    row=meta[meta.episode_index==eid].iloc[0]; info=json.loads((root/"meta/info.json").read_text())
    imgs=[]
    for camera in ("top","right_wrist"):
        key="observation.images."+camera; prefix="videos/"+key+"/"
        path=root/info["video_path"].format(video_key=key,chunk_index=int(row[prefix+"chunk_index"]),file_index=int(row[prefix+"file_index"]))
        timestamp=float(row[prefix+"from_timestamp"])+frame/30
        proc=subprocess.run(["ffmpeg","-v","error","-threads","1","-ss",str(timestamp),"-i",str(path),"-frames:v","1","-f","image2pipe","-vcodec","png","pipe:1"],check=True,stdout=subprocess.PIPE,stderr=subprocess.PIPE)
        imgs.append(Image.open(io.BytesIO(proc.stdout)).convert("RGB").resize((640,480)))
    img=Image.new("RGB",(1280,480)); img.paste(imgs[0],(0,0)); img.paste(imgs[1],(640,0))
    draw=ImageDraw.Draw(img); draw.rectangle((0,0,1279,22),fill="black")
    draw.text((8,5),f"REAL ep{eid:02d} frame {frame}   TOP | RIGHT WRIST (dataset video timestamps)",fill="white")
    return img


def export_frames(run,eid,frames,compare_real=False):
    out=allowed_output(Path(run)/"selftest"); exporter=Offscreen(all_results(run).get("goal","frame"))
    checks=[]
    try:
        track=Track(run,eid,exporter.m)
        chosen=track.auto_frames() if frames==["auto"] else [int(f) for f in frames]
        for frame in chosen:
            if frame<0 or frame>=len(track.qpos): raise ValueError("Frame out of range")
            img=exporter.render(track,frame); path=out/f"ep{eid:02d}_f{frame:04d}.png"; img.save(path)
            entry=dict(episode=eid,frame=frame,path=str(path),qpos_exact=bool(np.array_equal(exporter.d.qpos,track.qpos[frame])))
            if compare_real:
                pair=Image.new("RGB",(1280,960)); pair.paste(real_pair(all_results(run)["data"],eid,frame),(0,0)); pair.paste(img,(0,480))
                comp=out/f"ep{eid:02d}_f{frame:04d}_real_sim.png"; pair.save(comp); entry["comparison"]=str(comp)
            checks.append(entry)
        manifest=out/f"ep{eid:02d}_checks.json"
        previous=json.loads(manifest.read_text())["frames"] if manifest.exists() else []
        merged={entry["frame"]:entry for entry in previous+checks}
        manifest.write_text(json.dumps(dict(model_signature=signature(exporter.m),frames=list(merged.values())),indent=2))
    finally: exporter.close()
    print(json.dumps(checks),flush=True)


def video(exporter,run,eid):
    out=allowed_output(Path(run)/"videos"); track=Track(run,eid,exporter.m)
    path=out/f"ep{eid:02d}_{'success' if track.result['placed'] else 'failed'}.mp4"
    log=out/f"ep{eid:02d}_ffmpeg.log"
    with log.open("wb") as err:
        proc=subprocess.Popen(["ffmpeg","-y","-v","warning","-f","rawvideo","-pix_fmt","rgb24","-s","1280x480","-r","30","-i","pipe:0","-an","-c:v","libx264","-threads","2","-preset","fast","-crf","23","-pix_fmt","yuv420p","-movflags","+faststart",str(path)],stdin=subprocess.PIPE,stderr=err)
        try:
            for frame in range(len(track.qpos)):
                proc.stdin.write(np.asarray(exporter.render(track,frame)).tobytes())
                if frame%150==0: print(f"video ep{eid:02d} {frame}/{len(track.qpos)}",flush=True)
            proc.stdin.close()
            if proc.wait()!=0: raise RuntimeError(f"ffmpeg failed: {log}")
        except BaseException:
            if proc.poll() is None: proc.terminate(); proc.wait()
            raise
    print("Saved",path,flush=True)
    return dict(episode=eid,placed=track.result["placed"],path=str(path),frames=len(track.qpos),fps=30,width=1280,height=480)


def export_selected(run,count=2):
    os.environ["MUJOCO_GL"]="egl"
    payload=all_results(run)
    records=payload["results"]
    success=[r["episode"] for r in records if r["status"]=="ok" and r["placed"]]
    failed=[r["episode"] for r in records if r["status"]=="ok" and not r["placed"]]
    chosen=(success[:1]+failed[:1])[:count]
    if not success:
        print("No successful episode exists; exporting two failures as evidence, without relabeling.",flush=True)
        chosen=failed[:count]
    if len(chosen)<count: raise ValueError("Not enough replayable episodes for requested videos")
    exporter=Offscreen(payload.get("goal","frame"))
    try: manifest=[video(exporter,run,eid) for eid in chosen]
    finally: exporter.close()
    (allowed_output(Path(run)/"videos")/"manifest.json").write_text(json.dumps(manifest,indent=2))


def interactive(args):
    import mujoco.viewer
    run=args.run; eids=available(run,args.only_failed)
    if not eids: raise ValueError("No replayable episodes in this selection")
    if args.episode not in eids:
        if args.only_failed:
            print(f"ep{args.episode} filtered out; starting from failed ep{eids[0]:02d}",flush=True)
            args.episode=eids[0]
        else: raise ValueError(f"ep{args.episode} has no playable trajectory; choose from {eids}")
    live=None
    payload=all_results(run)
    goal=payload.get("goal","frame")
    if args.live:
        os.environ["SCENE"]=scene_for_goal(goal); live=ReplayEnv(); m=live.m; d=live.d
        episodes,_,_=load_episodes(payload["data"],eids)
    else: m=checked_photo_model(goal); d=mj.MjData(m)
    events=deque(); idx=eids.index(args.episode); frame=0; speed=1.0; paused=False
    track=None; last_print=-1
    def load_current():
        nonlocal track,frame,last_print
        track=Track(run,eids[idx],m); frame=0; last_print=-1
        if live:
            r=track.result; initialize(live,episodes[track.eid][1][0],r["initial_xy"],r["initial_yaw_rad"])
            live.step(episodes[track.eid][0][0]); mj.mj_forward(m,d)
        else: track.apply(m,d,frame)
        print(f"ep{track.eid:02d} picked={track.result['picked']} placed={track.result['placed']} {track.result['reason']}",flush=True)
    load_current()
    try:
        with mujoco.viewer.launch_passive(m,d,key_callback=events.append) as viewer:
            viewer.cam.lookat[:]=[0.82,-0.06,0.48]; viewer.cam.distance=1.4; viewer.cam.azimuth=110; viewer.cam.elevation=-55
            next_frame=time.monotonic()+1/30
            while viewer.is_running():
                while events:
                    key=events.popleft()
                    if key==32: paused=not paused
                    elif key in (262,263):
                        idx=(idx+(1 if key==262 else -1))%len(eids); load_current(); paused=False
                    elif key==ord("R"): load_current(); paused=False
                    elif key in (ord("="),ord("+"),334): speed=min(4.0,speed*2)
                    elif key in (ord("-"),333): speed=max(0.25,speed/2)
                    print(f"ep{track.eid:02d} controls frame={frame+1}/{len(track.qpos)} speed={speed:g}x paused={paused}",flush=True)
                    next_frame=time.monotonic()+1/(30*speed)
                now=time.monotonic()
                if not paused and now>=next_frame:
                    if frame+1<len(track.qpos):
                        frame+=1
                        if live: live.step(episodes[track.eid][0][frame]); mj.mj_forward(m,d)
                        else: track.apply(m,d,frame)
                    else: paused=True
                    next_frame+=1/(30*speed)
                    if now-next_frame>0.2: next_frame=now+1/(30*speed)
                if (frame//30!=last_print and last_print!=-2) or paused and frame==len(track.qpos)-1 and last_print!=-2:
                    print(f"ep{track.eid:02d} frame {frame+1}/{len(track.qpos)} speed={speed:g}x paused={paused}",flush=True)
                    last_print=-2 if paused and frame==len(track.qpos)-1 else frame//30
                viewer.sync(); time.sleep(0.002)
    finally:
        if live: live.close()


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--run",required=True,type=Path)
    ap.add_argument("--episode",type=int,default=0)
    ap.add_argument("--only-failed",action="store_true")
    ap.add_argument("--live",action="store_true")
    ap.add_argument("--offscreen",action="store_true")
    ap.add_argument("--frames",nargs="+",default=["auto"])
    ap.add_argument("--compare-real",action="store_true")
    ap.add_argument("--videos",type=int,choices=(1,2),default=0)
    args=ap.parse_args(); runtime_check(); args.run=allowed_output(args.run); os.chdir(args.run)
    if args.offscreen or args.videos:
        if args.live: ap.error("--live is for desktop viewing only")
        os.environ["MUJOCO_GL"]="egl"
        if args.videos: export_selected(args.run,args.videos)
        else: export_frames(args.run,args.episode,args.frames,args.compare_real)
    else: interactive(args)


if __name__=="__main__": main()
