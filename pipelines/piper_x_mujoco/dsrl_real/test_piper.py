"""Offline adapter checks and three real-LeRobot-policy episodes with a fake device."""
import argparse
from contextlib import redirect_stderr
import io
import json
import logging
import os
from pathlib import Path
import queue
import subprocess
import sys
import threading
import time

import numpy as np
from PIL import Image

from .keys import KeyReader
from .labelers import KeyLabeler
from .robots import PIPER_CAMERAS, PIPER_KEYS, PiperEpisodeFault, PiperRobot
from .test_loop import validate


class MockBiPiper:
    """Bimanual flat keys, native normalized positions, and RGB camera frames."""

    supports_position_hold = True

    def __init__(self, *, image_unit="float", alpha=.35, trace=False):
        self.is_connected = False
        self.disconnects = self.reads = self.read_failures = 0
        self.commands, self.timestamps = [], []
        self.alpha, self.trace = alpha, trace
        self.position = np.array([0, 0, 25, 5, 0, 0, 57, 0, -100, 100, 0, -10, 0, 20.], dtype=np.float64)
        self.last_target = self.position.copy()
        rgb = np.tile(np.array([19,128,225],np.uint8),(480,640,1))
        self.images = {c: np.roll(rgb,i,axis=2) for i,c in enumerate(PIPER_CAMERAS)}
        if image_unit=="float":
            self.images = {k:v.astype(np.float32)/255 for k,v in self.images.items()}
        self.observation_features = {**dict.fromkeys(PIPER_KEYS,float),
                                     **dict.fromkeys(PIPER_CAMERAS,(480,640,3))}
        self.action_features = dict.fromkeys(PIPER_KEYS,float)

    def connect(self, calibrate=True):
        assert not self.is_connected
        self.is_connected = True

    def disconnect(self):
        assert self.is_connected
        self.is_connected = False
        self.disconnects += 1
        if self.trace:
            print(f"MOCK CLOSED commands={len(self.commands)}", flush=True)

    def get_observation(self):
        assert self.is_connected
        self.reads += 1
        if self.read_failures:
            self.read_failures -= 1
            raise OSError("Synthetic observation interruption")
        return {**dict(zip(PIPER_KEYS,map(float,self.position))), **self.images}

    def send_action(self, action):
        assert self.is_connected and set(action)==set(PIPER_KEYS)
        self.timestamps.append(time.monotonic())
        self.commands.append(dict(action))
        self.last_target = np.asarray([action[k] for k in PIPER_KEYS])
        self.position += self.alpha*(self.last_target-self.position)
        if self.trace:
            print(f"MOCK SENT {len(self.commands)}", flush=True)
        return dict(action)


def robot_with_mock(*, image_unit="float"):
    mock=MockBiPiper(image_unit=image_unit)
    robot=PiperRobot(_robot=mock)
    robot.connect()
    obs=robot.reset(None,0)
    return robot,mock,obs


def unit_checks():
    robot,mock,obs=robot_with_mock()
    assert obs["state"].shape==(14,)
    assert np.array_equal(obs["images"]["top"][0,0],[19,128,225])
    assert all(img.dtype==np.uint8 and img.shape==(480,640,3) for img in obs["images"].values())
    rgb_robot,_,rgb_obs=robot_with_mock(image_unit="uint8")
    assert all(np.array_equal(rgb_obs["images"][k],obs["images"][k]) for k in PIPER_CAMERAS)
    rgb_robot.close()
    actions=np.tile(np.full(14,200,np.float32),(50,1))
    actions[::2,1]=-200  # deliberately jump across opposite bounds every second command
    log = io.StringIO()
    stream = logging.StreamHandler(log)
    logger = logging.getLogger("dsrl_real.robots")
    logger.addHandler(stream)
    try:
        t=time.monotonic()
        sent,event=robot.send_chunk(actions,50)
        elapsed=time.monotonic()-t
        assert len(sent)==50 and event is None
        assert abs(elapsed/(50/30)-1)<=.05,elapsed
        asked=np.array([[row[k] for k in PIPER_KEYS] for row in mock.commands])
        assert np.array_equal(asked,np.array(sent)) or np.allclose(asked,sent)
        changes=np.abs(np.diff(np.vstack([obs["state"],asked]),axis=0))
        assert changes.max()<=3.00001,changes.max()
        assert (asked[:,:6]>=robot._low-1e-5).all() and (asked[:,:6]<=robot._high+1e-5).all()
        assert np.allclose(asked[-1,0],robot._high[0])
        assert np.array_equal(asked[:,7:],np.tile(obs["state"][7:],(50,1)))
        assert not np.array_equal(mock.position[:7],asked[-1,:7])  # actuator lags target
        assert "Clipping Piper target" in log.getvalue()
        mock.position[7]+=3
        robot.get_observation()
        assert "locked arm >2" in log.getvalue()
    finally:
        logger.removeHandler(stream)
        robot.close()
    assert mock.disconnects==1

    robot,mock,obs=robot_with_mock()
    rd,wr=os.pipe()
    try:
        def at_step(previous,sent):
            if len(mock.commands)==7:
                os.write(wr,b"S")
        with KeyReader(rd) as reader:
            keys=KeyLabeler(reader)
            _,event=robot.send_chunk(np.tile(obs["state"],(50,1)),50,
                                     poll=lambda:keys.poll(robot),on_step=at_step)
        assert event.key=="s" and len(mock.commands)==7
        grip_before=mock.last_target[[6,13]].copy()
        robot.hold()
        assert len(mock.commands)==7 and np.array_equal(mock.last_target[[6,13]],grip_before)
        assert np.array_equal(grip_before,[57.,20.])
        robot.close()
        assert not mock.is_connected and mock.disconnects==1 and len(mock.commands)==7
    finally:
        os.close(rd)
        os.close(wr)

    robot,mock,obs=robot_with_mock()
    reads=mock.reads
    def fail_after_one(previous,sent):
        mock.read_failures=3
    try:
        robot.send_chunk(np.tile(obs["state"],(50,1)),50,on_step=fail_after_one)
        raise AssertionError("Read failure did not abort")
    except PiperEpisodeFault as exc:
        assert "Three consecutive" in str(exc)
        assert mock.reads-reads==3 and mock.read_failures==0 and len(mock.commands)==1
        assert robot._held and np.array_equal(mock.last_target[[6,13]],grip_before)
        try:
            robot.send_action(obs["state"])
            raise AssertionError("Motion was allowed after fault")
        except PiperEpisodeFault:
            assert len(mock.commands)==1
    finally:
        robot.close()

    return dict(max_delta=float(changes.max()), idle_arm_unchanged=True,idle_drift_warning=True,
                data_limit_clip=True,steps_timed=50,elapsed_s=elapsed,
                timing_error_pct=100*abs(elapsed/(50/30)-1),
                s_early_steps=7,hold_no_gripper_change=True,read_failures_before_hold=3,
                commands_before_fault_hold=len(mock.commands),image_formats=["float32","uint8"])


def full_loop(a, return_mode="off"):
    out=a.out/"policy_loop"
    cmd=[sys.executable,"-B","-c",
        "from dsrl_real.loop import main; from dsrl_real.test_piper import MockBiPiper; "
        "main(piper_device=MockBiPiper(trace=True))",
        "--robot","piper","--backend","lerobot","--placement",str(a.placement),"--ckpt",str(a.ckpt),
        "--episodes","3","--fixed","--timeout","20","--out",str(out),"--return-mode",return_mode]
    start=time.monotonic()
    lines=queue.Queue()
    with open(a.out/"policy_loop.log","w",encoding="utf8",buffering=1) as log:
        with subprocess.Popen(cmd,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,
                              text=True,bufsize=1) as p:
            def drain():
                for line in p.stdout:
                    log.write(line)
                    lines.put(line)
                lines.put(None)
            threading.Thread(target=drain,daemon=True).start()

            def send(key):
                p.stdin.write(key)
                p.stdin.flush()

            active=-1
            in_episode=False
            per_ep=0
            labelled=[]
            try:
                while (remaining:=a.wall_limit_s-(time.monotonic()-start))>0:
                    try:
                        line=lines.get(timeout=remaining)
                    except queue.Empty as exc:
                        raise TimeoutError(f"Policy loop exceeded {a.wall_limit_s:g} s; see {log.name}") from exc
                    if line is None:
                        break
                    if line.startswith("PIPER PRECONNECT:"):
                        send(" ")
                    elif line.startswith(("RETURN ep=", "RETURN GRIPPER:")):
                        send("R")
                    elif line.startswith("READY ep="):
                        active=int(line.split()[1].split("=")[1])
                        per_ep=0
                        in_episode=True
                        send(" ")
                    elif line.startswith("DONE ep="):
                        in_episode=False
                    elif in_episode and line.startswith("MOCK SENT "):
                        per_ep+=1
                        if per_ep==9:
                            send("SFX"[active])
                            labelled.append(active)
                if p.wait(timeout=2)!=0:
                    raise RuntimeError(f"Piper policy loop failed; see {log.name}")
                assert labelled==[0,1,2]
            except BaseException:
                if p.poll() is None:
                    p.terminate()   # only this test's subprocess
                    p.wait(timeout=5)
                raise

    episodes=validate(out/"baseline",[(c,"keys") for c in "sfx"])
    assert all(9<=e["steps"]<50 for e in episodes)
    assert all(e["termination"]=="operator" for e in episodes)
    assert all(e["chunks"]==1 and e["noise_chunks"]==0 for e in episodes)
    for e in episodes:
        path=out/"baseline"/f"ep_{e['episode']:04d}"
        for camera in PIPER_CAMERAS:
            with Image.open(path/"obs_images"/f"0000_{camera}.png") as frame:
                assert frame.size==(640,480) and frame.mode=="RGB"
    log_text=(a.out/"policy_loop.log").read_text()
    assert "Traceback" not in log_text
    return_file=out/"returns.jsonl"
    returns=[]
    if return_mode=="key":
        import re
        from .piper_home import DEFAULT_HOME
        cfg=json.loads(DEFAULT_HOME.read_text())
        home=np.asarray(cfg["home"])
        tol=np.asarray(cfg["tolerance"]["joints"])
        returns=[json.loads(line) for line in return_file.read_text().splitlines()]
        assert [r["episode"] for r in returns]==[-1,0,1,2] and len(returns)==4
        assert all(r["result"]=="ok" and r["max_step_delta"]<=1.00001 for r in returns)
        assert [r["series"] for r in returns]==["prestart"]+["baseline"]*3
        assert returns[0]["steps"]>0 and any(r["steps"]>0 for r in returns[1:])
        for e in episodes:
            path=out/"baseline"/f"ep_{e['episode']:04d}"
            start_pose=np.load(path/"states.npy")[0]
            assert np.all(np.abs(start_pose[:6]-home[:6])<=tol) and start_pose[6]<=5, start_pose
        for e, block in zip(episodes, re.findall(r"RUNNING ep=\d+(.*?)DONE ep=",log_text,re.S),strict=True):
            assert block.count("MOCK SENT ")==e["steps"]
            assert abs(e["reward"]-(e["label_reward"]-.01))<1e-7
    else:
        assert not return_file.exists() and "RETURN ep=" not in log_text
    commands=sum(e["steps"] for e in episodes)+sum(r["steps"] for r in returns)
    assert f"MOCK CLOSED commands={commands}\n" in log_text
    run_config=json.loads((out/"config.json").read_text())
    assert run_config["backend"]=="lerobot" and run_config["robot"]=="piper"
    assert not run_config["piper"]["hardware_connected"] and run_config["program_only"]
    model=json.loads((out/"policy_load.json").read_text())
    assert not model["missing"] and not model["unexpected"] and model["keys"]>0
    return dict(episodes=len(episodes),labels=[e["label_key"] for e in episodes],
                steps=[e["steps"] for e in episodes],model_keys=model["keys"],
                three_camera_records=True,wall_s=time.monotonic()-start,returns=returns)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out",type=Path,required=True)
    parser.add_argument("--placement",type=Path)
    parser.add_argument("--ckpt",type=Path)
    parser.add_argument("--unit-only",action="store_true")
    parser.add_argument("--wall-limit-s",type=float,default=180)
    parser.add_argument("--return-mode",choices=["key","off"],default="off")
    a=parser.parse_args()
    if not a.unit_only and (a.placement is None or a.ckpt is None or a.wall_limit_s<=0):
        parser.error("The real LeRobot backend check requires --placement and --ckpt")
    a.out.mkdir(parents=True,exist_ok=False)
    with (a.out/"adapter.log").open("w") as log, redirect_stderr(log):
        logging.basicConfig(stream=log,level=logging.WARNING)
        result=unit_checks()
    if not a.unit_only:
        result["full_loop"]=full_loop(a,a.return_mode)
    result["errors"]=0
    buf=json.dumps(result,indent=2,allow_nan=False)
    (a.out/"result.json").write_text(buf+"\n")
    print(buf)


if __name__=="__main__":
    main()
