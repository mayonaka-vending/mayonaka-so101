"""Commands for the local SO-101 research registry."""
import argparse
import os
from pathlib import Path
import subprocess
import sys
import time

from . import benchmarks, evaluation
from .registry import ARMS, Registry, atomic, encode, read_json, require, safe, status
from .tasks import OWNERS, task

ROOT = Path(__file__).resolve().parents[1]


def parser():
    p = argparse.ArgumentParser(prog="./rd", description="SO-101 offline R&D. Choose an arm before writing.")
    p.add_argument("arm", choices=ARMS)
    cmd = p.add_subparsers(dest="action", required=True)
    board = cmd.add_parser("board", help="Collect ready work, show the queue and refresh the offline report")
    board.add_argument("--owner", choices=OWNERS)
    show = cmd.add_parser("show", help="Print a task or run as JSON")
    show.add_argument("id")
    add = cmd.add_parser("add", help="Register a new manual experiment")
    add.add_argument("id")
    add.add_argument("owner", choices=OWNERS)
    add.add_argument("question")
    add.add_argument("--stop", required=True)
    add.add_argument("--input", action="append", default=[], help="Pinned file path, repeatable")
    add.add_argument("--needs", action="append", default=[], help="Task requiring acceptance, repeatable")
    add.add_argument("--paused", action="store_true")
    for name in ("pause", "resume"):
        cmd.add_parser(name, help=f"{name.title()} a queued task").add_argument("id")
    claim = cmd.add_parser("claim", help="Reserve a manual task and prepare a private work directory")
    claim.add_argument("id", help="Task ID or next for the first ready task owned by this worker")
    claim.add_argument("owner", choices=OWNERS)
    claim.add_argument("session", help="Distinct chat or operator label")
    bench = cmd.add_parser("bench", help="Run or reuse one stock benchmark")
    bench.add_argument("benchmark", choices=("saved",))
    evaluation_cmd = cmd.add_parser("eval", help="Preregister and score stock manipulation evidence offline")
    operations = evaluation_cmd.add_subparsers(dest="operation", required=True)
    for op, detail in (("init", "Create a draft evaluation"), ("freeze", "Pin the plan and draw cases"),
                       ("next", "Print the next blank trial form"), ("record", "Append one observed trial"),
                       ("score", "Verify all evidence and report per-surface results")):
        sub = operations.add_parser(op, help=detail)
        sub.add_argument("name", help="Local evaluation ID")
        if op == "next":
            sub.add_argument("phase", choices=("sim", "real"))
        if op == "record":
            sub.add_argument("input", type=Path, help="Completed trial JSON")
    sandbox = cmd.add_parser("sandbox", help="Run a local command in an active manual workspace")
    sandbox.add_argument("run")
    sandbox.add_argument("command", nargs=argparse.REMAINDER)
    collect = cmd.add_parser("collect", help="Collect completed work/ready.json files")
    collect.add_argument("--watch", action="store_true", help="Poll every 15 seconds in foreground")
    cmd.add_parser("submit", help="Collect a completed work/result.json now").add_argument("run")
    for name in ("cancel", "review"):
        c = cmd.add_parser(name, help="Close an active claim" if name == "cancel" else "Record a research decision")
        c.add_argument("run")
        if name == "review":
            c.add_argument("decision", choices=("accept", "reject", "retry"))
        c.add_argument("note")
    cmd.add_parser("verify", help="Check identity, snapshots, frozen results and attachment hashes")
    return p


def display(reg, owner):
    print(f"{reg.identity['arm']} / {reg.identity['revision']}     {reg.home / 'index.html'}")
    for key, item in sorted(reg.tasks.items()):
        if owner and item["owner"] != owner:
            continue
        rid = item["latest"]
        suffix = f"  [{rid}]" if rid else ""
        print(f"{key:<6} {status(reg.db, key):<10} {item['owner']:<8} {item['question']}{suffix}")


def collect_ready(reg):
    errors = 0
    for rid, run in reg.runs.items():
        if run["state"] != "active" or run["manifest"]["spec"]["mode"] != "manual":
            continue
        try:
            if safe(reg.folder(rid), "work/ready.json").exists():
                reg.collect(rid)
                print(f"Collected {rid}", flush=True)
        except (ValueError, OSError, TypeError, OverflowError) as e:
            print(f"Rejected {rid}: {e}", file=sys.stderr)
            errors += 1
    return errors


def benchmark(reg, mode):
    with reg.lock():
        require(reg.identity["arm"] == "stock-5", "No six-axis benchmarks are registered")
        key = "R02"
        rid, cached = reg.start(key, "codex", "offline-runner", benchmark=True)
        folder = reg.folder(rid)
        if cached:
            print("Reused verified result", folder / "collected/result.json")
            return
        reg.save()
    print(f"Running {rid} in {folder}", flush=True)
    start = time.monotonic()
    inputs, work = folder / "inputs", folder / "work"
    try:
        result = benchmarks.saved(inputs, work)
        result["metrics"].append(dict(name="runner.wall_time", unit="s",
                                      value=round(time.monotonic() - start, 3)))
        template = read_json(work / "result.json")
        template.update(result)
        atomic(work / "result.json", encode(template))
        with reg.lock():
            reg.collect(rid, "result.json", built_in=True)
            reg.save()
        print(result["summary"], "\nCollected for review", folder / "collected/result.json")
    except (Exception, KeyboardInterrupt) as exc:
        reason = " ".join(str(exc).split())[:650] or type(exc).__name__
        with reg.lock():
            if reg.runs[rid]["state"] == "active":
                reg.close(rid, "failed", reason)
                reg.save()
        raise


def sandbox(reg, rid, command):
    require(command, "Supply an explicit command to run")
    with reg.lock():
        folder = reg.folder(rid)
        run = reg.runs[rid]
        require(run["state"] == "active" and run["manifest"]["spec"]["mode"] == "manual",
                "Only active manual runs can use a sandbox")
        reg.verify(rid)
        work = safe(folder, "work")
        inputs = safe(folder, "inputs")
    args = ["bwrap", "--unshare-all", "--die-with-parent", "--new-session", "--clearenv"]
    for path in ("/usr", "/bin", "/lib", "/lib64"):
        args += ["--ro-bind", path, path]
    args += ["--dev", "/dev", "--proc", "/proc", "--tmpfs", "/tmp",
             "--ro-bind", str(inputs), "/inputs", "--bind", str(work), "/work",
             "--setenv", "HOME", "/tmp", "--setenv", "PATH", "/usr/bin:/bin",
             "--setenv", "LC_ALL", "C.UTF-8", "--chdir", "/work", "--"]
    return subprocess.run(args + command).returncode


def dispatch(reg, a):
    if a.action == "bench":
        benchmark(reg, a.benchmark)
        return 0
    if a.action == "sandbox":
        return sandbox(reg, a.run, a.command)
    errors = 0
    with reg.lock():
        if a.action == "eval":
            print(encode(evaluation.command(reg, a)))
            return 0
        if a.action in ("collect", "board"):
            errors = collect_ready(reg)
            if a.action == "board":
                display(reg, a.owner)
        elif a.action == "show":
            value = reg.tasks.get(a.id) or reg.runs.get(a.id)
            require(value, "Unknown task or run")
            print(encode(value))
            return 0
        elif a.action == "add":
            reg.add(a.id, task(a.owner, a.question, a.stop, a.input, a.needs, paused=a.paused))
        elif a.action in ("pause", "resume"):
            require(a.id in reg.tasks and status(reg.db, a.id) in ("ready", "waiting", "paused"),
                    "Only queued tasks can be paused or resumed")
            reg.tasks[a.id]["paused"] = a.action == "pause"
        elif a.action == "claim":
            rid, _ = reg.start(a.id, a.owner, a.session)
            print(rid)
            print(reg.folder(rid) / "brief.md")
        elif a.action == "submit":
            reg.collect(a.run, "result.json")
            print("Collected for review", a.run)
        elif a.action in ("review", "cancel"):
            out = {"accept": "accepted", "reject": "rejected", "retry": "retry"}
            reg.close(a.run, out[a.decision] if a.action == "review" else "cancelled", a.note)
        elif a.action == "verify":
            for rid in reg.runs:
                reg.verify(rid)
            print(f"Verified {len(reg.runs)} runs for {a.arm}")
            return 0
        reg.save(refresh=a.action == "board")
    return int(bool(errors))


def main():
    os.umask(0o077)
    a = parser().parse_args(sys.argv[1:] or ["stock-5", "board"])
    try:
        reg = Registry(ROOT, a.arm)
        while True:
            code = dispatch(reg, a)
            if not getattr(a, "watch", False):
                return code
            time.sleep(15)
    except KeyboardInterrupt:
        return 130
    except (ValueError, OSError, TypeError, KeyError, OverflowError, subprocess.SubprocessError) as e:
        print("rd:", str(e)[:700], file=sys.stderr)
        return 1
