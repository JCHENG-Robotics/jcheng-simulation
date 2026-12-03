#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""MuJoCo 网页查看器：MJPEG 实时画面 + HTTP 远程控制（无窗口、EGL 离屏渲染）。

用法（5090 上）:
    conda activate mujoco
    cd ~/rjx/piper_x/mujoco
    python tools/webview/server.py --port 8090

浏览器打开 http://<5090-IP>:8090/
"""
import argparse
import json
import math
import os
import sys
import threading
import time
import traceback
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

os.environ.setdefault("MUJOCO_GL", "egl")

import cv2  # noqa: E402
import mujoco  # noqa: E402
import numpy as np  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
PROJECT = HERE
while not os.path.isdir(os.path.join(PROJECT, "scenes")):
    PROJECT = os.path.dirname(PROJECT)
sys.path.insert(0, os.path.join(PROJECT, "config"))
sys.path.insert(0, PROJECT)

import sim_config  # noqa: E402

CAM_NAMES = {"main": "main_cam", "wrist_l": "wrist_cam", "wrist_r": "wrist_cam_R"}


class Sim:
    def __init__(self, xml, width, height, fps, quality, speed):
        xml = xml if os.path.isabs(xml) else os.path.join(PROJECT, xml)
        self.xml = xml
        self.m = mujoco.MjModel.from_xml_path(xml)
        self.d = mujoco.MjData(self.m)
        mujoco.mj_resetData(self.m, self.d)
        mujoco.mj_forward(self.m, self.d)

        self.lock = threading.RLock()
        self.cond = threading.Condition()
        self.target = np.zeros(self.m.nu)
        self.paused = False
        self.stop = False
        self.rebase = False
        self.speed = speed
        self.width, self.height = width, height
        self.fps_target = fps
        self.quality = quality
        self.seq = 0
        self.frame = b""
        self.fps_meas = 0.0
        self.logs = deque(maxlen=200)

        self.cam_mode = "main"
        c = sim_config.SIM["scene"]["camera"]
        self.free = {"lookat": list(c["lookat"]), "az": c["azimuth"],
                     "el": c["elevation"], "dist": c["distance"],
                     "az0": c["azimuth"], "el0": c["elevation"], "dist0": c["distance"]}

        self.cam_ids = {}
        for key, name in CAM_NAMES.items():
            cid = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_CAMERA, name)
            if cid >= 0:
                self.cam_ids[key] = cid

        # 执行器元数据
        self.acts = []
        for i in range(self.m.nu):
            name = self.m.actuator(i).name
            jid = int(self.m.actuator_trnid[i, 0])
            jname = self.m.joint(jid).name
            side = "R" if name.endswith("_R") else "L"
            is_grip = "gripper" in name
            lo, hi = (float(v) for v in self.m.actuator_ctrlrange[i])
            if not np.isfinite(lo) or not np.isfinite(hi) or lo == hi:
                lo, hi = (float(v) for v in self.m.jnt_range[jid])
            jlo, jhi = (float(v) for v in self.m.jnt_range[jid])
            if self.m.jnt_limited[jid] and np.isfinite(jlo) and np.isfinite(jhi):
                ilo, ihi = max(lo, jlo), min(hi, jhi)
                if ilo < ihi:
                    lo, hi = ilo, ihi
            self.acts.append(dict(idx=i, name=name, joint=jname, side=side,
                                  kind="gripper" if is_grip else "joint",
                                  lo=lo, hi=hi,
                                  qadr=int(self.m.jnt_qposadr[jid])))

        self.renderer = None  # EGL 上下文线程绑定, 在 run() 的线程里创建

        self.tcp_bodies = {}
        for side, suffix in (("L", ""), ("R", "_R")):
            bid = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_BODY, "link6" + suffix)
            if bid >= 0:
                self.tcp_bodies[side] = [bid]
            f1 = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_BODY, "gripper_link1" + suffix)
            f2 = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_BODY, "gripper_link2" + suffix)
            if f1 >= 0 and f2 >= 0:
                self.tcp_bodies[side] = [f1, f2]

        self.dataset_home = None
        try:
            from envs.grasp_env import HOME_STATE, state_to_ctrl
            self.dataset_home = np.asarray(state_to_ctrl(HOME_STATE), dtype=np.float64)
        except Exception as exc:  # noqa: BLE001
            self.log(f"数据集初始位不可用: {exc}")

        self.log(f"场景 {os.path.relpath(xml, PROJECT)}: nbody={self.m.nbody} nu={self.m.nu} "
                 f"ncam={self.m.ncam} 渲染 {width}x{height}@{fps}fps")

    # ---------------- target ----------------
    def _side_acts(self, side, kind):
        return [a for a in self.acts if a["side"] == side and a["kind"] == kind]

    def set_joints(self, side, deg):
        deg = list(deg)
        if len(deg) != 6:
            raise ValueError("需要 6 个关节角(度)")
        with self.lock:
            for a, v in zip(sorted(self._side_acts(side, "joint"), key=lambda a: a["joint"]), deg):
                self.target[a["idx"]] = float(np.clip(math.radians(v), a["lo"], a["hi"]))

    def set_gripper(self, side, mm):
        with self.lock:
            for a in self._side_acts(side, "gripper"):
                self.target[a["idx"]] = float(np.clip(mm / 1000.0, a["lo"], a["hi"]))

    def apply_preset(self, name):
        if name == "home":
            with self.lock:
                self.target[:] = 0.0
        elif name == "dataset_home":
            if self.dataset_home is None:
                raise RuntimeError("数据集初始位不可用")
            with self.lock:
                self.target[:] = np.clip(self.dataset_home, self.m.actuator_ctrlrange[:, 0],
                                         self.m.actuator_ctrlrange[:, 1])
        elif name in ("open", "close"):
            mm = 100.0 if name == "open" else 0.0
            for side in ("L", "R"):
                self.set_gripper(side, mm)
        else:
            raise ValueError("未知预设: " + name)
        self.log(f"预设: {name}")

    def reset(self):
        with self.lock:
            mujoco.mj_resetData(self.m, self.d)
            mujoco.mj_forward(self.m, self.d)
            self.target[:] = 0.0
            self.rebase = True
        self.log("已复位")

    # ---------------- state ----------------
    def _cur(self, a):
        v = float(self.d.qpos[a["qadr"]])
        return math.degrees(v) if a["kind"] == "joint" else v * 1000.0

    def _disp(self, a, v):
        return math.degrees(v) if a["kind"] == "joint" else v * 1000.0

    def _tcp(self, side):
        ids = self.tcp_bodies.get(side)
        if not ids:
            return None
        pts = [self.d.xpos[i] for i in ids]
        return [float(np.mean([p[k] for p in pts])) for k in range(3)]

    def state(self):
        with self.lock:
            acts = [dict(idx=a["idx"], name=a["name"], joint=a["joint"], side=a["side"],
                         kind=a["kind"], min=self._disp(a, a["lo"]), max=self._disp(a, a["hi"]),
                         cur=self._cur(a), target=self._disp(a, self.target[a["idx"]]))
                    for a in self.acts]
            tcp = {s: self._tcp(s) for s in ("L", "R")}
            sim_time = float(self.d.time)
        return dict(acts=acts, tcp=tcp, sim_time=sim_time, paused=self.paused,
                    fps=self.fps_meas, cam=self.cam_mode,
                    free=dict(az=self.free["az"], el=self.free["el"], dist=self.free["dist"]),
                    cams=list(self.cam_ids.keys()) + ["free"],
                    logs=list(self.logs)[-25:], scene=os.path.relpath(self.xml, PROJECT))

    def log(self, msg):
        self.logs.append(f"[{time.strftime('%H:%M:%S')}] {msg}")

    # ---------------- exec ----------------
    def exec_code(self, code):
        ns = {
            "m": self.m, "d": self.d, "np": np, "math": math, "time": time,
            "set_joints": self.set_joints,
            "set_gripper": self.set_gripper,
            "preset": self.apply_preset,
            "reset": self.reset,
            "wait": lambda s: time.sleep(float(s)),
            "tcp": lambda side="L": self._tcp(side),
            "log": self.log,
            "pause": lambda: setattr(self, "paused", True),
            "resume": lambda: setattr(self, "paused", False),
        }
        self.log("执行代码:\n" + "\n".join("  " + ln for ln in code.strip().splitlines()[:8]))
        try:
            exec(compile(code, "<web>", "exec"), ns)
        except Exception:  # noqa: BLE001
            self.log("代码异常:\n" + traceback.format_exc(limit=4))

    # ---------------- loop ----------------
    def set_cam(self, payload):
        mode = payload.get("mode")
        if mode in self.cam_ids or mode == "free":
            self.cam_mode = mode
        if mode == "free" or "az" in payload:
            with self.lock:
                if "lookat" in payload:
                    self.free["lookat"] = [float(v) for v in payload["lookat"]]
                for k in ("az", "el", "dist"):
                    if k in payload:
                        self.free[k] = float(payload[k])
                self.free["el"] = max(-89.0, min(30.0, self.free["el"]))
                self.free["dist"] = max(0.3, min(6.0, self.free["dist"]))

    def _render(self):
        with self.lock:
            if self.cam_mode == "free":
                cam = mujoco.MjvCamera()
                cam.lookat[:] = self.free["lookat"]
                cam.azimuth = self.free["az"]
                cam.elevation = self.free["el"]
                cam.distance = self.free["dist"]
                self.renderer.update_scene(self.d, cam)
            else:
                self.renderer.update_scene(self.d, camera=self.cam_ids[self.cam_mode])
            rgb = self.renderer.render()
        ok, buf = cv2.imencode(".jpg", cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR),
                               [int(cv2.IMWRITE_JPEG_QUALITY), self.quality])
        if ok:
            with self.cond:
                self.seq += 1
                self.frame = buf.tobytes()
                self.cond.notify_all()

    def run(self):
        self.renderer = mujoco.Renderer(self.m, height=self.height, width=self.width)
        dt = float(self.m.opt.timestep)
        t0 = time.monotonic()
        sim0 = float(self.d.time)
        last_render = 0.0
        frames = 0
        ft0 = t0
        while not self.stop:
            if self.rebase:
                with self.lock:
                    self.rebase = False
                    t0 = time.monotonic()
                    sim0 = float(self.d.time)
            now = time.monotonic()
            if not self.paused:
                with self.lock:
                    self.d.ctrl[:] = self.target
                due = int((now - t0) * self.speed / dt) - int((self.d.time - sim0) / dt)
                n = max(0, min(due, 300))
                if n:
                    with self.lock:
                        for _ in range(n):
                            mujoco.mj_step(self.m, self.d)
            if now - last_render >= 1.0 / self.fps_target:
                self._render()
                last_render = now
                frames += 1
                if now - ft0 >= 1.0:
                    self.fps_meas = frames / (now - ft0)
                    frames, ft0 = 0, now
            time.sleep(0.0005)
        self.renderer.close()

    def start(self):
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"
    sim = None

    def log_message(self, *args):
        pass

    def _send_bytes(self, ctype, body, code=200):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _json(self, obj, code=200):
        self._send_bytes("application/json; charset=utf-8",
                         json.dumps(obj, ensure_ascii=False).encode("utf-8"), code)

    def _read_json(self):
        n = int(self.headers.get("Content-Length") or 0)
        raw = self.rfile.read(n) if n else b"{}"
        return json.loads(raw.decode("utf-8") or "{}")

    def do_GET(self):
        path = self.path.split("?")[0]
        if path in ("/", "/index.html"):
            try:
                with open(os.path.join(HERE, "index.html"), "rb") as f:
                    self._send_bytes("text/html; charset=utf-8", f.read())
            except OSError:
                self._send_bytes("text/plain", b"index.html missing", 404)
        elif path == "/stream.mjpg":
            self._stream()
        elif path == "/snapshot.jpg":
            with self.sim.cond:
                frame = self.sim.frame
            if frame:
                self._send_bytes("image/jpeg", frame)
            else:
                self._send_bytes("text/plain", b"no frame yet", 503)
        elif path == "/api/state":
            self._json(self.sim.state())
        elif path in ("/piper-lab/", "/piper-lab/index.html",
                      "/piper-lab/app.js", "/piper-lab/mjpeg.js", "/piper-lab/panel.css"):
            name = path.rsplit("/", 1)[-1] or "index.html"
            mime = {"html": "text/html", "js": "text/javascript", "css": "text/css"}
            try:
                with open(os.path.join(HERE, "piper-lab", name), "rb") as f:
                    panel = f.read()
            except OSError:
                self._send_bytes("text/plain", b"panel file missing", 404)
            else:
                self._send_bytes(mime[name.rsplit(".", 1)[-1]] + "; charset=utf-8", panel)
        elif path == "/favicon.ico":
            self.send_response(204)
            self.send_header("Content-Length", "0")
            self.end_headers()
        else:
            self._send_bytes("text/plain", b"not found", 404)

    def do_POST(self):
        path = self.path.split("?")[0]
        try:
            payload = self._read_json()
        except Exception:  # noqa: BLE001
            return self._json({"ok": False, "error": "bad json"}, 400)
        try:
            if path == "/api/target":
                side = payload.get("side", "both")
                sides = ("L", "R") if side == "both" else (side,)
                for s in sides:
                    if payload.get("deg") is not None:
                        self.sim.set_joints(s, payload["deg"])
                    if payload.get("gripper_mm") is not None:
                        self.sim.set_gripper(s, payload["gripper_mm"])
                return self._json({"ok": True})
            if path == "/api/preset":
                self.sim.apply_preset(payload.get("name"))
                return self._json({"ok": True})
            if path == "/api/control":
                if "paused" in payload:
                    self.sim.paused = bool(payload["paused"])
                if payload.get("reset"):
                    self.sim.reset()
                return self._json({"ok": True})
            if path == "/api/cam":
                self.sim.set_cam(payload)
                return self._json({"ok": True})
            if path == "/api/exec":
                code = str(payload.get("code", ""))
                if len(code) > 8000:
                    return self._json({"ok": False, "error": "代码过长"}, 400)
                threading.Thread(target=self.sim.exec_code, args=(code,), daemon=True).start()
                return self._json({"ok": True})
            return self._json({"ok": False, "error": "unknown api"}, 404)
        except Exception as exc:  # noqa: BLE001
            return self._json({"ok": False, "error": str(exc)}, 400)

    def _stream(self):
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        last = -1
        try:
            while not self.sim.stop:
                with self.sim.cond:
                    self.sim.cond.wait_for(lambda: self.sim.seq != last, timeout=2.0)
                    last, jpg = self.sim.seq, self.sim.frame
                if not jpg:
                    continue
                self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                 + str(len(jpg)).encode() + b"\r\n\r\n" + jpg + b"\r\n")
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
            pass


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scene", default=os.path.join("scenes", "table_grasp.xml"))
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=8090)
    ap.add_argument("--width", type=int, default=1280)
    ap.add_argument("--height", type=int, default=800)
    ap.add_argument("--fps", type=float, default=30.0)
    ap.add_argument("--quality", type=int, default=80)
    ap.add_argument("--speed", type=float, default=1.0)
    args = ap.parse_args()

    sim = Sim(args.scene, args.width, args.height, args.fps, args.quality, args.speed)
    Handler.sim = sim
    server = ThreadingHTTPServer((args.host, args.port), Handler)
    server.daemon_threads = True
    sim.start()
    print(f"webview ready: http://{args.host}:{args.port}/  scene={sim.xml}", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        sim.stop = True
        server.shutdown()


if __name__ == "__main__":
    main()
