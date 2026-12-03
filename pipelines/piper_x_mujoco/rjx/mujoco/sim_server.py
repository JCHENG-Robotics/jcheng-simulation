#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""5090 侧 MuJoCo 仿真服务器（带录像）：给 Thor 的 NetworkSim 提供 obs/action。

录像：三路相机横排 672×224，写到 --video 指定的 mp4（mp4v）。
协议与无录像版本一致；SIGINT/SIGTERM 会释放 writer。
"""
from __future__ import annotations

import argparse
import os
import signal
import socket
import struct
import sys

os.environ.setdefault("MUJOCO_GL", "egl")

import cv2  # noqa: E402
import numpy as np  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from envs.grasp_env import GraspEnv  # noqa: E402

CAMS = ("top", "left_wrist", "right_wrist")
STATE_DIM = 14
WRITER = None


def recv_exact(conn: socket.socket, n: int) -> bytes:
    buf = bytearray()
    while len(buf) < n:
        chunk = conn.recv(n - len(buf))
        if not chunk:
            raise ConnectionError("client closed")
        buf.extend(chunk)
    return bytes(buf)


def make_frame(obs: dict, size: int) -> np.ndarray:
    tiles = []
    for c in CAMS:
        img = obs["images"][c]
        if img.dtype != np.uint8:
            img = np.clip(img * 255.0, 0, 255).astype(np.uint8)
        tile = np.ascontiguousarray(img)
        cv2.putText(tile, c, (6, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                    (255, 255, 255), 1, cv2.LINE_AA)
        tiles.append(tile)
    return cv2.cvtColor(np.hstack(tiles), cv2.COLOR_RGB2BGR)


def send_obs(conn: socket.socket, obs: dict, size: int) -> None:
    state = np.asarray(obs["state"], np.float32).reshape(STATE_DIM)
    imgs = []
    for c in CAMS:
        img = obs["images"][c]
        if img.dtype != np.uint8:
            img = np.clip(img * 255.0, 0, 255).astype(np.uint8)
        imgs.append(np.ascontiguousarray(img))
    payload = b"".join(x.tobytes() for x in imgs) + state.tobytes()
    conn.sendall(struct.pack("<I", len(payload)) + payload)
    if WRITER is not None:
        WRITER.write(make_frame(obs, size))


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=5555)
    ap.add_argument("--size", type=int, default=224)
    ap.add_argument("--fps", type=float, default=30.0)
    ap.add_argument("--obj-x", type=float, default=None)
    ap.add_argument("--obj-y", type=float, default=None)
    ap.add_argument("--video", default="")
    ap.add_argument("--video-fps", type=float, default=30.0)
    args = ap.parse_args()

    obj_xy = None
    if args.obj_x is not None and args.obj_y is not None:
        obj_xy = (args.obj_x, args.obj_y)

    env = GraspEnv(render_size=(args.size, args.size), ctrl_hz=args.fps)
    print(f"[sim_server] GraspEnv ready  image={args.size}x{args.size} fps={args.fps}", flush=True)

    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((args.host, args.port))
    srv.listen(1)
    print(f"[sim_server] listening {args.host}:{args.port}", flush=True)

    global WRITER
    if args.video:
        WRITER = cv2.VideoWriter(args.video, cv2.VideoWriter_fourcc(*"mp4v"),
                                 args.video_fps, (args.size * 3, args.size))
        print(f"[sim_server] recording -> {args.video}", flush=True)

    def _stop(signum, frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGINT, _stop)
    signal.signal(signal.SIGTERM, _stop)

    try:
        while True:
            conn, addr = srv.accept()
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            print(f"[sim_server] client {addr[0]}:{addr[1]}", flush=True)
            n_steps = 0
            try:
                obs = env.reset(obj_xy=obj_xy)
                send_obs(conn, obs, args.size)
                while True:
                    cmd = recv_exact(conn, 1)
                    if cmd == b"R":
                        obs = env.reset(obj_xy=obj_xy)
                        send_obs(conn, obs, args.size)
                        n_steps = 0
                        print("[sim_server] reset", flush=True)
                    elif cmd == b"A":
                        vals = np.frombuffer(recv_exact(conn, STATE_DIM * 4), np.float32)
                        obs, info = env.step(vals.astype(np.float64))
                        send_obs(conn, obs, args.size)
                        n_steps += 1
                        if n_steps % 300 == 0:
                            print(f"[sim_server] {n_steps} steps  lift={info['obj_lift']*1000:+.0f}mm", flush=True)
                    elif cmd == b"Q":
                        break
                    else:
                        print(f"[sim_server] bad cmd {cmd!r}", flush=True)
                        break
            except (ConnectionError, OSError) as exc:
                print(f"[sim_server] disconnected: {exc}", flush=True)
            finally:
                conn.close()
    except KeyboardInterrupt:
        print("[sim_server] stopping", flush=True)
    finally:
        if WRITER is not None:
            WRITER.release()
            print(f"[sim_server] video saved: {args.video}", flush=True)
        srv.close()


if __name__ == "__main__":
    main()
