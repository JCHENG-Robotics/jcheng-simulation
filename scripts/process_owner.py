#!/usr/bin/env python3
"""Scoped simulation process ownership (DTC workstream G).

Only processes whose /proc/<pid>/cmdline contains an explicit ownership token
are managed. There is no killall and no broad pkill: a token is a unique
worktree/experiment path supplied by the caller.

Usage:
    python3 scripts/process_owner.py --token <unique-path> find
    python3 scripts/process_owner.py --token <unique-path> record --out run.json
    python3 scripts/process_owner.py --record run.json cleanup
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import os
import signal
import time


def _cmdline(pid: int) -> str:
    try:
        raw = Path(f"/proc/{pid}/cmdline").read_bytes()
    except OSError:
        return ""
    return raw.replace(b"\x00", b" ").decode("utf-8", "replace").strip()


def find_owned(token: str) -> list[dict]:
    if not token or len(token) < 8:
        raise ValueError("ownership token must be at least 8 characters")
    owned: list[dict] = []
    # Never manage the orchestrator's own process group: a token that appears
    # in the caller's command line (e.g. a worktree path) must not let cleanup
    # kill the shell that started the experiment.
    try:
        own_group = os.getpgid(0)
    except OSError:
        own_group = -1
    for entry in Path("/proc").iterdir():
        if not entry.name.isdigit():
            continue
        pid = int(entry.name)
        if pid == os.getpid():
            continue
        try:
            if os.getpgid(pid) == own_group:
                continue
        except OSError:
            continue
        cmdline = _cmdline(pid)
        if token in cmdline:
            owned.append({"pid": pid, "cmdline": cmdline})
    return owned


def record(token: str, out: Path) -> dict:
    owned = find_owned(token)
    payload = {
        "schema_version": 1,
        "token": token,
        "recorded_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "processes": owned,
    }
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    return payload


def cleanup(record_path: Path) -> dict:
    data = json.loads(record_path.read_text(encoding="utf-8"))
    token = str(data.get("token", ""))
    killed: list[int] = []
    skipped: list[dict] = []
    for item in data.get("processes", []):
        pid = int(item["pid"])
        # Re-verify ownership at cleanup time: the PID may have been reused.
        cmdline = _cmdline(pid)
        if token not in cmdline:
            skipped.append({"pid": pid, "reason": "token no longer matches"})
            continue
        try:
            os.kill(pid, signal.SIGTERM)
            killed.append(pid)
        except ProcessLookupError:
            skipped.append({"pid": pid, "reason": "already gone"})
        except PermissionError:
            skipped.append({"pid": pid, "reason": "permission denied"})
    deadline = time.monotonic() + 8
    while time.monotonic() < deadline:
        if not any(Path(f"/proc/{pid}").exists() for pid in killed):
            break
        time.sleep(0.5)
    forced: list[int] = []
    for pid in killed:
        if Path(f"/proc/{pid}").exists():
            try:
                os.kill(pid, signal.SIGKILL)
                forced.append(pid)
            except OSError:
                pass
    return {"killed": killed, "forced": forced, "skipped": skipped}


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--token", default=None)
    parser.add_argument("--record", default=None)
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("find")
    p_record = sub.add_parser("record")
    p_record.add_argument("--out", required=True)
    sub.add_parser("cleanup")
    args = parser.parse_args()

    if args.command == "find":
        print(json.dumps(find_owned(args.token or ""), indent=2))
        return 0
    if args.command == "record":
        payload = record(args.token or "", Path(args.out))
        print(json.dumps(payload, indent=2))
        return 0
    if args.command == "cleanup":
        if not args.record:
            parser.error("cleanup requires --record")
        print(json.dumps(cleanup(Path(args.record)), indent=2))
        return 0
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
