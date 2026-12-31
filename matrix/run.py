#!/usr/bin/python3 -B
"""Build the headless simulator, compile clean models and verify new numerical results."""
import argparse
import csv
import fcntl
import gzip
import hashlib
import json
import os
from pathlib import Path
import platform
import re
import shutil
import subprocess
import sys
import tempfile
from xml.etree import ElementTree

import fetch
from scene import assemble

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
ENV = dict(os.environ, OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1", LC_ALL="C")
TOTALS = ("ticks", "checks", "writes", "reads", "physics_steps", "sidecar_rows")
HEADER = (b"poll,csv_line,t,part,row_check,rx_ns,motor_id,attempt,accepted,packet_check,"
          b"status,alarm,on,pos,load,volts,temp,mA,raw_hex")
INSTALL = "On Ubuntu/Debian: sudo apt install build-essential cmake zlib1g-dev"


def require(ok, message):
    if not ok:
        raise ValueError(message)


def read(path):
    return json.loads(path.read_text())


def sha(path):
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def load_plan():
    with (HERE / "expected.csv").open(newline="") as f:
        rows = list(csv.DictReader(f))
    cases = read(HERE / "model/cases.json")
    variants = read(HERE / "model/variants.json")
    telemetry = read(HERE / "telemetry.json")
    keys = {row["case"] for row in rows}
    require(len(rows) == len(keys) == 58 and keys == set(telemetry) == set(cases),
            "Expected exactly 58 distinct cases")
    require(keys == {p.stem for p in (HERE / "cases").glob("*.json")}, "Case files do not match")
    require(set(cases.values()) == set(variants) and len(variants) == 26, "Model inventory mismatch")
    for row in rows:
        key = row["case"]
        require(re.fullmatch(r"[a-zA-Z0-9_-]+", key), "Unsafe case name")
        require(read(HERE / "cases" / (key + ".json"))["kind"] == row["task"], "Wrong task")
        row["telemetry_sha256"] = telemetry[key]
    return rows, {key: variants[model] for key, model in cases.items()}


def preflight():
    missing = [tool for tool in ("cmake", "cc", "c++") if not shutil.which(tool)]
    if missing:
        raise ValueError(f"Missing build tools: {', '.join(missing)}. {INSTALL}")
    if platform.system() != "Linux" or platform.machine() != "x86_64":
        raise ValueError("The locked native dependencies require Linux x86-64")
    # Ask the compiler so custom include paths work. Preprocessing writes no object.
    probe = subprocess.run(["cc", "-E", "-x", "c", "-"], input=b"#include <zlib.h>\n",
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    if probe.returncode:
        raise ValueError(f"Cannot preprocess zlib.h. Check cc and the zlib headers. {INSTALL}")


def build(cache, out):
    # The reference used OpenBLAS's Haswell kernels on a Ryzen CPU. Pin the
    # dispatch selection on compatible hosts to reduce numerical drift.
    flags = next((line.split() for line in Path("/proc/cpuinfo").read_text().splitlines()
                  if line.startswith("flags")), [])
    if {"avx2", "fma"} <= set(flags):
        ENV["OPENBLAS_CORETYPE"] = "Haswell"
    numeric = out / "numeric"
    fetch.unpack(cache, numeric)
    build_dir = out / "build"
    with (out / "build.log").open("w") as log:
        for command in (
            ["cmake", "-S", ROOT, "-B", build_dir, "-DCMAKE_BUILD_TYPE=Release",
             "-DSO101_NUMERIC=" + str(numeric), "-DSO101_INPUTS=" + str(cache)],
            ["cmake", "--build", build_dir, "--parallel", "2", "--target", "compile_scene", "so101_sim"]
        ):
            subprocess.run(command, check=True, env=ENV, stdout=log, stderr=subprocess.STDOUT)
    return build_dir / "bin"


def feedback(path):
    digest = hashlib.sha256()
    count = 0
    with gzip.open(path, "rb") as f:
        require(f.readline().rstrip(b"\r\n") == HEADER, "Unexpected servo schema")
        for count, line in enumerate(f, 1):
            fields = line.split(b",")
            require(len(fields) == 19 and fields[5].isdigit(), "Malformed feedback record")
            del fields[5]  # Only the host receive timestamp is nondeterministic.
            digest.update(b",".join(fields))
    return count, digest.hexdigest()


def measure(output):
    report = read(output / "result.json")
    count, log_hash = feedback(output / "servo_logs/run.csv.gz")
    require(report["confirmed_off"] is True and report["off"] is True, "Unconfirmed simulated stop")
    require(report["trace"]["truncated"] is False and report["trace"]["attempts"] == count,
            "Incomplete servo log")
    return dict(report["stats"], stop=report["why"], physics_steps=report["steps"],
                sidecar_rows=count, telemetry_sha256=log_hash,
                events_sha256=sha(output / "events.bin"), result_sha256=sha(output / "result.json"))


def simulate(bins, cache, out, key, variant):
    # The simulator receives only the model and initial state. Compare after it exits.
    with tempfile.TemporaryDirectory(dir=out) as temp:
        folder = Path(temp)
        (folder / "assets").symlink_to(cache / "robot/assets", target_is_directory=True)
        shutil.copyfile(HERE / "cases" / (key + ".json"), folder / "scene.json")
        mode = read(folder / "scene.json")["mode"]
        robot = ElementTree.parse(HERE / "model/arm.xml")
        assemble(robot.getroot(), variant)
        robot.write(folder / "scene.xml", encoding="unicode")
        with (out / (key + ".log")).open("w") as log:
            for command in ([bins / "compile_scene", mode, "scene.xml", "model.mjb"],
                            [bins / "so101_sim", ".", out / key]):
                subprocess.run(command, cwd=folder, env=ENV, check=True, stdout=log,
                               stderr=subprocess.STDOUT)
    return measure(out / key)


def compare(row, actual):
    return [key for key in (*TOTALS, "stop", "events_sha256", "result_sha256", "telemetry_sha256")
            if str(actual[key]) != row[key]]


def output_conflict(path):
    return ValueError(f"Output directory {path} already exists; choose a new --out")


def run(cache, out, selected):
    rows, definitions = load_plan()
    if selected:
        rows = [r for r in rows if r["case"] == selected]
        require(len(rows) == 1, "Unknown case")
    fetch.verify(cache)
    try:
        out.mkdir(parents=True, exist_ok=False, mode=0o700)
    except FileExistsError as exc:
        raise output_conflict(out) from exc
    out = out.absolute()
    print(f"Building from source. Logs and results in {out}", flush=True)
    bins = build(cache, out)
    passed = 0
    totals = dict.fromkeys(TOTALS, 0)
    with (out / "cases.jsonl").open("w") as stream:
        for i, row in enumerate(rows, 1):
            key = row["case"]
            result = {"case": key, "task": row["task"], "passed": False}
            try:
                data = simulate(bins, cache, out, key, definitions[key])
                changed = compare(row, data)
                result.update(actual=data, mismatches=changed, passed=not changed)
                for metric in TOTALS:
                    totals[metric] += data[metric]
            except (OSError, ValueError, subprocess.CalledProcessError, KeyError) as exc:
                result["error"] = str(exc)
            stream.write(json.dumps(result, sort_keys=True) + "\n")
            stream.flush()
            passed += int(result["passed"])
            status = "PASS" if result["passed"] else "FAIL " + str(result.get("error", result.get("mismatches")))
            print(f"{i:02}/{len(rows)} {key} {status}", flush=True)
    summary = dict(passed=passed, cases=len(rows), full_matrix=len(rows) == 58, totals=totals,
                   simulator_sha256=sha(bins / "so101_sim"), expected_sha256=sha(HERE / "expected.csv"))
    (out / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(f"{passed}/{len(rows)} event, result and feedback comparisons passed")
    return 0 if passed == len(rows) else 1


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--cache", type=Path, default=fetch.DEFAULT)
    p.add_argument("--out", type=Path, help="new results directory")
    p.add_argument("--case", help="single case ID for debugging")
    p.add_argument("--list", action="store_true")
    args = p.parse_args()
    if args.list:
        for row in load_plan()[0]:
            print(row["case"])
        return 0
    preflight()
    if args.out is not None and (args.out.exists() or args.out.is_symlink()):
        raise output_conflict(args.out)
    local = ROOT / "build-matrix"
    local.mkdir(exist_ok=True)
    with (local / ".lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        out = args.out or Path(tempfile.mkdtemp(dir=local, prefix="run-")) / "results"
        return run(args.cache.resolve(), out, args.case)


if __name__ == "__main__":
    try:
        sys.exit(main())
    except BlockingIOError:
        sys.exit("A matrix job is already active in this checkout")
    except (OSError, ValueError, KeyError, subprocess.CalledProcessError) as error:
        sys.exit(f"Matrix error: {error}")
