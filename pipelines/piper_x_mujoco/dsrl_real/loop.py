"""Episode loop for offline robots and the Piper adapter."""
import argparse
from contextlib import nullcontext
import json
import os
from pathlib import Path
import sys
import time

import numpy as np

from .keys import KeyReader
from .labelers import KeyLabeler,SimLabeler,Label
from .piper_home import DEFAULT_HOME
from .robots import PiperEpisodeFault, PiperRobot, piper_arguments, piper_config

class FakeBackend:
    feature_dim=14
    def features(self,obs):
        return np.asarray(obs["state"],dtype=np.float32)/100
    def act(self,obs,z=None):
        return np.tile(obs["state"],(50,1)).astype(np.float32),self.features(obs)

def out_json(path,obj):
    temp=path.with_suffix(path.suffix+".part")
    temp.write_text(json.dumps(obj,ensure_ascii=False,allow_nan=False,indent=2)+"\n")
    temp.replace(path)

def spec(a,placement):
    out=dict(robot=a.robot,labeler=a.labeler,backend=a.backend,rtc=False,exec_steps=a.exec_steps,
        fps=30,limit_s=a.timeout,gripper_calibration=placement.raw["grasp_opening"],
        horizon_seconds=a.exec_steps/30,seed=a.seed,program_only=a.robot!="piper" or a.piper_mock)
    return out

def episode(a,robot,backend,labeler,position,i,out,grasp,agent):
    from .recorder import EpisodeRecorder
    grasp.reset()
    print(f"READY ep={i} cell={position.cell} B={position.B_cm:.1f} C={position.C_cm:.1f} yaw={position.yaw_deg:.1f}",flush=True)
    if not labeler.ready(): return None
    try:
        obs=robot.reset(position,i)
    except PiperEpisodeFault as exc:
        # No good starting image exists, so don't publish an invalid episode.
        out_json(out/"start_fault.json",dict(episode=i,reason=str(exc)))
        print(f"ABORT before recording ep={i}: {exc}",flush=True)
        return None
    print(f"RUNNING ep={i}",flush=True)
    recorder=EpisodeRecorder(out,i,position,obs)
    start=time.perf_counter(); infer=physics=media=update=0.
    label=None; reward=0.; n_grasp=0; n_drop=0; norms=[]; losses=[]
    term_reason=None
    try:
        while label is None:
            feat=None
            z=None
            if agent is not None:
                feat=backend.features(obs)
                z=agent.choose(feat,random=agent.replay.size<64)
                norms.append(float(np.linalg.norm(z)))
            t=time.perf_counter()
            action_chunk,returned_feat=backend.act(obs,z)
            infer+=time.perf_counter()-t
            if agent is not None and not np.array_equal(feat,returned_feat):
                raise RuntimeError("SAC pre-action features do not match inference features")
            t=time.perf_counter(); recorder.chunk(obs,z); media+=time.perf_counter()-t
            r=-.01
            if a.robot=="piper":
                def poll():
                    event=labeler.poll(robot)
                    if event is None and robot.clock()>=a.timeout:
                        event=Label("f","fail",0.,"timeout")
                    return event
                t=time.perf_counter()
                _,label=robot.send_chunk(action_chunk,a.exec_steps,poll=poll,on_step=recorder.step)
                physics+=time.perf_counter()-t
                if label is not None:
                    term_reason="operator" if label.source=="keys" else "timeout"
            else:
                for action in action_chunk[:a.exec_steps]:
                    t=time.perf_counter()
                    previous=robot.state().copy()
                    actual=robot.send_action(action)
                    measured=robot.state()
                    time_step=1/30
                    grasped,drop=grasp.update(float(actual[6]),float(measured[6]),robot.tip_z(measured),time_step)
                    physics+=time.perf_counter()-t
                    recorder.step(previous,actual)
                    if grasped: n_grasp+=1; r+=.2
                    if drop: n_drop+=1; print("疑似掉盒",flush=True)
                    label=labeler.poll(robot)
                    if label is not None:
                        term_reason="operator" if label.source=="keys" else "simulator"
                        break
                    if robot.clock()>=a.timeout:
                        label=Label("f","fail",0.,"timeout"); term_reason="timeout"; break
                    if a.robot=="fake" and a.labeler=="keys": time.sleep(1./30)
            t=time.perf_counter(); obs2=robot.observe(); media+=time.perf_counter()-t
            if label: r+=label.reward
            if agent is not None:
                agent.replay.add(feat,z,r,feat if label else backend.features(obs2),bool(label))
            obs=obs2; reward+=r
    except PiperEpisodeFault as exc:
        label=Label("x","abort",0.,"robot_fault",robot.hold_failed)
        term_reason=str(exc)
        obs=robot.last_observation() or obs
        print(f"HELD ep={i}: {exc}",flush=True)
    except KeyboardInterrupt:
        label=Label("q","quit",0.,"interrupt",True); term_reason="keyboard_interrupt"
        if a.robot=="piper":
            robot.hold()
            obs=robot.last_observation() or obs
        else:
            obs=robot.observe()
    finally:
        robot.hold_still()
    if a.robot=="piper" and robot.hold_failed:
        label=Label("x","abort",0.,"robot_fault",True)
        term_reason="Piper hold command failed"
    logical=robot.clock()
    t=time.perf_counter()
    if agent is not None and agent.replay.size>=64 and not label.stop and label.source!="robot_fault":
        for _ in range(a.update_steps): losses.append(agent.update())
    update=time.perf_counter()-t if agent is not None else 0.
    t=time.perf_counter()
    result=recorder.finish(obs,label=label.name,label_key=label.key,label_source=label.source,
        termination=term_reason,reward=reward,label_reward=label.reward,grasped=grasp.grasped,
        grasp_events=n_grasp,drop_warnings=n_drop,physics_picked=bool(getattr(robot,"picked",False)),
        tilted=bool(getattr(robot,"tipped",False)),duration_s=logical,
        time_inference_s=infer,time_physics_s=physics,time_update_s=update,time_media_s=media,
        wall_s=time.perf_counter()-start,z_norm_min=min(norms,default=None),z_norm_max=max(norms,default=None),
        losses=losses)
    print(f"DONE ep={i} label={label.name} source={label.source} steps={result['steps']} wall={result['wall_s']:.3f}",flush=True)
    return result,label.stop

def return_config(a):
    return dict(return_mode=a.return_mode, return_max_delta=a.return_max_delta, home_json=str(a.home_json))


def return_gate(robot, keys, out, episode, series_name):
    print(f"RETURN ep={episode}: R 回起点, Q 退出", flush=True)
    attempt = 0
    while keys.wait({"r", "q"}) == "r":
        attempt += 1
        row = robot.return_home(keys)
        with (out / "returns.jsonl").open("a", encoding="utf8") as stream:
            stream.write(json.dumps(dict(episode=episode, series=series_name, attempt=attempt, **row),
                                    ensure_ascii=False, allow_nan=False) + "\n")
        if row["result"] == "ok":
            already = " 已在起点" if row["route"] == "already_home" and not row["steps"] else ""
            print(f"HOME OK max_err={row['max_err']:.3f}{already}", flush=True)
            return True
        if row["result"] == "quit":
            return False
        print(f"HOME FAIL: {row['reason']}; R 重试, Q 退出", flush=True)
    return False


def series(a,robot,backend,labeler,placement,out,name,count,agent=None,*,return_keys=None):
    from .grasp import GraspDetector
    from .noise import RADIUS
    out.mkdir(exist_ok=False)
    calibration=placement.raw["grasp_opening"]
    grasp=GraspDetector(calibration["min_pct"]-a.grasp_margin,calibration["max_pct"]+a.grasp_margin)
    rows=[]
    home_ready=True
    for i in range(count):
        got=episode(a,robot,backend,labeler,next(placement),i,out,grasp,agent)
        if got is None: break
        row,stop=got; rows.append(row)
        if stop: break
        if return_keys is not None:
            home_ready=return_gate(robot,return_keys,out.parent,i,name)
            if not home_ready: break
    timing={k:float(np.median([r[k] for r in rows])) for k in
        ("time_inference_s","time_physics_s","time_update_s","time_media_s","wall_s")} if rows else {}
    losses=[d for r in rows for d in r["losses"]]
    zmin=min((r["z_norm_min"] for r in rows if r["z_norm_min"] is not None),default=None)
    zmax=max((r["z_norm_max"] for r in rows if r["z_norm_max"] is not None),default=None)
    stats=dict(mode=name,requested=count,episodes=len(rows),success=sum(r["label"]=="success" for r in rows),
        fail=sum(r["label"]=="fail" for r in rows),abort=sum(r["label"]=="abort" for r in rows),
        timeouts=sum(r["label_source"]=="timeout" for r in rows),physics_picked=sum(r["physics_picked"] for r in rows),
        observed_grasp=sum(r["grasped"] for r in rows),z_norm_min=zmin,z_norm_max=zmax,
        z_norm_ok=None if agent is None else zmin is not None and abs(zmin-RADIUS)<1e-4 and abs(zmax-RADIUS)<1e-4,
        updates=len(losses),nonfinite_loss_entries=sum(not np.isfinite(x) for d in losses for x in d.values()),
        loss_ranges={k:[min(d[k] for d in losses),max(d[k] for d in losses)] for k in losses[0]} if losses else {},
        timing_median_s=timing,records=sum(r["steps"] for r in rows),chunk_records=sum(r["chunks"] for r in rows),
        configured_grasp_range_pct=[grasp.minimum_pct,grasp.maximum_pct])
    if agent is not None: agent.save(out/"sac.pt")
    out_json(out/"summary.json",stats); print(json.dumps(stats),flush=True)
    return home_ready and len(rows)==count and not (rows and (
        rows[-1]["label"]=="quit" or (return_keys is not None and robot.hold_failed)))

def parser():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--check",action="store_true")
    p.add_argument("--robot",choices=["fake","sim","piper"],default="fake")
    p.add_argument("--labeler",choices=["keys","sim"],default="keys")
    p.add_argument("--backend",choices=["fake","lerobot","flashrt"],default="fake")
    p.add_argument("--mode",choices=["baseline","sac","both"],default="baseline")
    p.add_argument("--out",type=Path)
    p.add_argument("--data",type=Path)
    p.add_argument("--ckpt",type=Path)
    p.add_argument("--placement",type=Path)
    p.add_argument("--episodes",type=int,default=40)
    p.add_argument("--sac-episodes",type=int,default=150)
    p.add_argument("--exec-steps",type=int,default=50)
    p.add_argument("--timeout",type=float,default=25)
    p.add_argument("--update-steps",type=int,default=30)
    p.add_argument("--grasp-margin",type=float,default=2)
    p.add_argument("--seed",type=int,default=1236)
    p.add_argument("--fixed",action="store_true")
    piper_arguments(p)
    p.add_argument("--return-mode", choices=["key", "off"], default="key")
    p.add_argument("--return-max-delta", type=float, default=1.)
    p.add_argument("--home-json", type=Path, default=DEFAULT_HOME)
    return p

def piper_runtime(out):
    # A new, explicitly selected run directory contains cache, temp files and logs.
    # Unlike the offline simulator setup this also works with the Thor lr interpreter.
    out.mkdir(parents=True, exist_ok=False)
    cache=out/"cache"; tmp=out/"tmp"
    cache.mkdir(); tmp.mkdir()
    os.environ.update(HF_HUB_OFFLINE="1",TRANSFORMERS_OFFLINE="1",HF_HOME=str(cache/"hf"),
        XDG_CACHE_HOME=str(cache),TORCH_HOME=str(cache/"torch"),
        TORCHINDUCTOR_CACHE_DIR=str(cache/"inductor"),TRITON_CACHE_DIR=str(cache/"triton"),
        CUDA_CACHE_PATH=str(cache/"cuda"),TMPDIR=str(tmp),TOKENIZERS_PARALLELISM="false")

def main(argv=None, *, piper_device=None):
    sys.dont_write_bytecode=True
    from .placement import Placement
    p=parser(); a=p.parse_args(argv)
    a.piper_mock=piper_device is not None
    if a.dry_run or (a.check and a.robot=="piper"):
        if a.robot!="piper":
            p.error("--dry-run requires --robot piper")
        robot=PiperRobot(piper_config(a),_robot=piper_device)
        print(json.dumps({**robot.description(),**return_config(a),"dry_run":True},ensure_ascii=False,indent=2))
        return
    if a.placement is None:
        p.error("--placement is required")
    if not 1<=a.exec_steps<=50 or a.timeout<=0 or min(a.episodes,a.sac_episodes,a.update_steps)<1:
        p.error("Invalid episode/timing configuration")
    placement=Placement(a.placement,a.seed,a.fixed)
    if a.check:
        print(json.dumps({**spec(a,placement),"hardware_connected":False,
            "hardware_supported":False,"check":"configuration only"},ensure_ascii=False)); return
    if a.robot in ("fake","piper") and a.labeler!="keys":
        p.error("FakeRobot and PiperRobot require keyboard/pipe labels")
    if a.robot=="piper" and a.backend=="fake" and not a.piper_mock:
        p.error("Piper hardware requires a real policy backend")
    if a.robot=="sim" and a.labeler!="sim":
        p.error("Standalone SimRobot run uses the simulated tray labeler")
    if a.out is None or (a.robot!="piper" and a.data is None) or (a.backend!="fake" and a.ckpt is None):
        p.error("Need --out, --data for offline robots and --ckpt for real policy backends")
    root=Path(__file__).resolve().parents[1]
    a.out=a.out.resolve()
    if a.robot=="piper":
        robot=PiperRobot(piper_config(a),_robot=piper_device)
        if a.return_mode=="key":
            robot.configure_return(a.home_json,a.return_max_delta,placement.raw)
        piper_runtime(a.out)
    else:
        sys.path.insert(0,str(root/"tools"))
        from pi05_offline_check import safe_runtime
        safe_runtime(a.out)
    import torch
    torch.manual_seed(a.seed)
    if a.robot!="piper" and (a.robot=="sim" or a.backend=="lerobot"):
        from eval_pi05_kit import require_idle_gpu,configure_egl
        require_idle_gpu()
        if a.robot=="sim": configure_egl()
    if a.robot!="piper":
        from .data import DemoData
        from .robots import FakeRobot,SimRobot
        data=DemoData(a.data)
        robot=FakeRobot(data) if a.robot=="fake" else SimRobot(data.episodes[0][0][0])
    if a.backend=="lerobot":
        from .backends import LeRobotBackend
        backend=LeRobotBackend(a.ckpt)
        out_json(a.out/"policy_load.json",backend.load_info)
    elif a.backend=="flashrt":
        from .backends import FlashRTBackend
        backend=FlashRTBackend(a.ckpt)
    else:
        backend=FakeBackend()
    try:
        config=spec(a,placement)
        if a.robot=="piper":
            config["piper"]=robot.description()
            if a.return_mode=="key":
                config["piper"].update(return_config(a))
        out_json(a.out/"config.json",config)
        with (KeyReader() if a.labeler=="keys" else nullcontext()) as keys:
            labeler=KeyLabeler(keys) if keys else SimLabeler()
            return_keys=keys if a.robot=="piper" and a.return_mode=="key" else None
            # Delay opening the actual device until the operator first presses Space.
            if a.robot=="piper":
                print("PIPER PRECONNECT: Space connects; Q quits",flush=True)
                if not labeler.ready(): return
                robot.connect()
                config["piper"].update(robot.description())
                out_json(a.out/"config.json",config)
                if return_keys is not None and not return_gate(robot,return_keys,a.out,-1,"prestart"):
                    return
            if a.mode in ("baseline","both"):
                if not series(a,robot,backend,labeler,placement,a.out/"baseline","baseline",a.episodes,
                              return_keys=return_keys): return
            if a.mode in ("sac","both"):
                from .sac import SAC
                agent=SAC(backend.feature_dim,"cuda" if a.backend in ("lerobot","flashrt") else "cpu",seed=a.seed)
                series(a,robot,backend,labeler,placement,a.out/"sac","sac",a.sac_episodes if a.mode=="both" else a.episodes,agent,return_keys=return_keys)
    finally:
        robot.close()
if __name__=="__main__": main()
