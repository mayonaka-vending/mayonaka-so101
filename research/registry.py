"""Local registry shared by linked Git worktrees, partitioned by arm and revision."""
from contextlib import contextmanager
from copy import deepcopy
from datetime import datetime, timezone
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
import uuid

from . import benchmarks
from .tasks import OWNERS, STOCK

ARMS = {"stock-5": 5, "six-axis": 6}
KINDS = ("proposal", "analysis", "recording", "simulation", "saved-simulation")
ID_FIELDS = ("arm", "revision", "profile", "task", "owner", "run", "fingerprint")
FIELDS = ("kind", "summary", "metrics", "artifacts", "alternative", "next_test", "calls")


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def line(value, limit=1000):
    require(isinstance(value, str) and value.strip() and len(value) <= limit
            and value.isprintable(), f"Expected one nonempty line of up to {limit} characters")
    return value


def now():
    return datetime.now(timezone.utc).isoformat(timespec="seconds")


def encode(value):
    return json.dumps(value, indent=2, sort_keys=True, allow_nan=False, ensure_ascii=False) + "\n"


def fingerprint(value):
    return hashlib.sha256(encode(value).encode()).hexdigest()


def git(root, *args):
    return subprocess.check_output(["git", *args], cwd=root, text=True).strip()


def safe(base, name):
    """All data paths are relative and must traverse real directories only."""
    require(isinstance(name, str) and name and not Path(name).is_absolute()
            and ".." not in Path(name).parts and str(Path(name)) == name and name != ".",
            f"Invalid relative path {name!r}")
    path = base / name
    require(path.resolve() == path and not path.is_symlink(), f"Refusing linked path {name}")
    return path


def atomic(path, text):
    with tempfile.NamedTemporaryFile(mode="w", dir=path.parent, delete=False) as f:
        f.write(text)
        f.flush()
        os.fsync(f.fileno())
    os.replace(f.name, path)


def read_json(path):
    require(path.is_file() and path.stat().st_size <= 32 * 1024**2, f"Missing or oversized {path}")
    value = json.loads(path.read_text())
    require(isinstance(value, dict), f"Expected a JSON object in {path}")
    return value


def load_profile(root, arm):
    stock = arm == "stock-5"
    name = "research/stock-5.json" if stock else "variants/six-axis/research.json"
    path = safe(root, name)
    require(path.is_file(), f"{arm} is locked. Missing {name}. No fallback to stock data.")
    require(git(root, "show", "HEAD:" + name) == path.read_text().strip(),
            "The arm profile must match its committed revision")
    p = read_json(path)
    require(p.get("arm") == arm and p.get("positioning_axes") == ARMS[arm],
            "Arm name or positioning-axis count mismatch")
    line(p.get("gripper"), 180)
    require(re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9._-]{0,47}", line(p.get("revision"))),
            "Use a short arm revision without slashes")
    pins = p.get("inputs")
    require(isinstance(pins, dict) and pins and set(p.get("optional", [])) <= pins.keys(),
            "Expected a nonempty pinned input list")
    for key, sha in pins.items():
        safe(root, key)
        require(re.fullmatch("[0-9a-f]{64}", line(sha)), f"Bad SHA-256 for {key}")
        if stock:
            require(key.startswith(benchmarks.FIX) or key == benchmarks.PEG
                    or key in benchmarks.IDENTITY, "Non-stock input")
        else:
            require(key.startswith("variants/six-axis/") and key != name,
                    "All six-axis inputs must live inside variants/six-axis/")
    model = p.get("model")
    require(model in pins and model not in p.get("optional", []), "Pin the arm model")
    if stock:
        require(model == benchmarks.IDENTITY[0], "Unexpected stock arm model")
    else:
        baseline = read_json(safe(root, "research/stock-5.json"))
        require(not set(pins.values()).intersection(baseline["inputs"].values()),
                "A six-axis input duplicates a frozen stock input")
        for key, sha in pins.items():
            file = safe(root, key)
            if file.exists() or key not in p.get("optional", []):
                require(file.is_file() and benchmarks.digest(file) == sha,
                        f"Six-axis model or input mismatch {key}")
    return p


def status(db, task_id):
    item = db["tasks"][task_id]
    if item["latest"]:
        state = db["runs"][item["latest"]]["state"]
        if state not in ("cancelled", "retry", "failed"):
            return state
    if item["paused"]:
        return "paused"
    if any(status(db, key) != "accepted" for key in item["needs"]):
        return "waiting"
    return "ready"


def validate_result(result, manifest):
    require(set(result) == set(ID_FIELDS + FIELDS), "Use the unmodified result template fields")
    for key in ID_FIELDS:
        require(result.get(key) == manifest[key], f"Wrong result {key}")
    require(result["kind"] in KINDS, f"Choose kind from {KINDS}")
    for key in ("summary", "alternative", "next_test"):
        line(result[key])
    calls = result["calls"]
    require(calls is None or (type(calls) is int and calls >= 0), "Invalid model call count")
    metrics = result["metrics"]
    require(isinstance(metrics, list) and len(metrics) <= 200, "Invalid metric list")
    seen = set()
    for m in metrics:
        require(isinstance(m, dict) and {"name", "unit", "value"} <= m.keys()
                <= {"name", "unit", "value", "total", "unknown"}, "Invalid metric fields")
        name, unit, value = line(m["name"], 100), line(m["unit"], 40), m["value"]
        require(name not in seen, f"Duplicate metric {name}")
        seen.add(name)
        require(type(value) in (int, float) and math.isfinite(value), f"Invalid value for {name}")
        if unit == "count" or "total" in m or "unknown" in m:
            total, unknown = m.get("total"), m.get("unknown", 0)
            require(unit == "count" and all(type(i) is int and i >= 0 for i in (total, unknown, value))
                    and value + unknown <= total, f"Invalid denominator for {name}")
    files = result["artifacts"]
    require(isinstance(files, list) and len(files) <= 50, "Invalid artifact list")
    for name in files:
        require(re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_.-]{0,119}", line(name))
                and name not in ("ready.json", "result.json"), "Use simple artifact filenames")
    require(len(files) == len(set(files)), "Duplicate artifact")
    require(files or metrics or result["kind"] == "proposal", "Provide evidence or a metric")


class Registry:
    def __init__(self, root, arm):
        self.root = root.resolve()
        self.profile = load_profile(self.root, arm)
        self.identity = dict(arm=arm, revision=self.profile["revision"], profile=fingerprint(self.profile))
        common = Path(git(root, "rev-parse", "--path-format=absolute", "--git-common-dir")).resolve()
        require(common.name == ".git", "Open a normal checkout or its linked Git worktree")
        self.home = safe(common.parent, f"evidence/rd/{arm}/{self.profile['revision']}")
        self.home.mkdir(parents=True, exist_ok=True, mode=0o700)
        self.path = safe(self.home, "registry.json")

    @contextmanager
    def lock(self):
        with safe(self.home, ".lock").open("a") as handle:
            fcntl.flock(handle, fcntl.LOCK_EX)
            if self.path.exists():
                self.db = read_json(safe(self.home, "registry.json"))
                require(self.db.get("schema") == 1 and self.db.get("identity") == self.identity,
                        "Registry identity differs. Use a new arm revision and keep the old records.")
            else:
                seed = deepcopy(STOCK) if self.identity["arm"] == "stock-5" else {}
                self.db = dict(schema=1, identity=self.identity, tasks=seed, runs={})
            self.tasks, self.runs = self.db["tasks"], self.db["runs"]
            self.previous = fingerprint(self.db) if self.path.exists() else None
            yield self

    def save(self, refresh=False):
        from .report import publish
        current = fingerprint(self.db)
        if current != self.previous:
            atomic(self.path, encode(self.db))
            self.previous = current
        elif not refresh:
            return
        publish(self.home, self.db)

    def add(self, key, item):
        require(re.fullmatch(r"[A-Z][A-Z0-9_-]{1,23}", key), "Use a short uppercase task ID")
        require(key not in self.tasks, "Task ID already exists")
        require(item["owner"] in OWNERS and item["mode"] == "manual", "Invalid manual task")
        require(set(item["needs"]) <= self.tasks.keys(), "Unknown prerequisite")
        require(set(item["inputs"]) <= self.profile["inputs"].keys(), "Use only pinned inputs for this arm")
        require(not any(t["question"].casefold() == line(item["question"]).casefold()
                        for t in self.tasks.values()), "Question already registered")
        line(item["stop"])
        self.tasks[key] = item

    def folder(self, rid):
        require(rid in self.runs, "Unknown run in this arm revision")
        m = self.runs[rid]["manifest"]
        require(all(m[k] == v for k, v in self.identity.items()) and m["run"] == rid,
                "Run identity mismatch")
        return safe(self.home, f"{m['task']}/{rid}")

    def input_hashes(self, item):
        names = set(item["inputs"])
        if self.profile.get("model"):
            names.add(self.profile["model"])
        checked = {}
        for name in sorted(names):
            p = safe(self.root, name)
            if not p.exists() and name in self.profile.get("optional", []):
                checked[name] = None
            else:
                require(p.is_file(), f"Missing pinned input {name}")
                sha = benchmarks.digest(p)
                require(sha == self.profile["inputs"][name], f"Input hash mismatch {name}")
                checked[name] = sha
        return checked

    def start(self, key, owner, session, benchmark=False):
        if not benchmark:
            for run in self.runs.values():
                claim = run["manifest"]
                if run["state"] == "active" and (claim["owner"], claim["session"]) == (owner, session):
                    raise ValueError(f"This session already owns {claim['run']}")
        if key == "next":
            key = next((k for k, job in sorted(self.tasks.items()) if job["owner"] == owner
                        and job["mode"] == "manual" and status(self.db, k) == "ready"), None)
            require(key, f"No ready manual tasks for {owner}")
        require(key in self.tasks, "Unknown task")
        item = self.tasks[key]
        require(item["owner"] == owner, f"{key} belongs to {item['owner']}")
        require((item["mode"] != "manual") == benchmark, "Use bench for built-ins and claim for manual tasks")
        state = status(self.db, key)
        require(state == "ready" or (benchmark and state in ("review", "accepted", "rejected")),
                f"{key} is {state}")
        inputs = self.input_hashes(item)
        commit = git(self.root, "rev-parse", "HEAD")
        source = {}
        if benchmark:
            require(self.identity["arm"] == "stock-5", "Stock-only benchmark")
            source["benchmark_sha256"] = benchmarks.digest(Path(benchmarks.__file__))
        parents = {k: self.tasks[k]["latest"] for k in item["needs"]}
        accepted = {}
        for dependency, parent in parents.items():
            self.verify(parent)
            files = ["result.json", *self.runs[parent]["hashes"]]
            for filename in files:
                src = safe(self.folder(parent), "collected/" + filename)
                rel = f"accepted/{dependency}/{filename}"
                accepted[rel] = src
                inputs[rel] = benchmarks.digest(src)
        spec = {k: v for k, v in item.items() if k not in ("paused", "latest")}
        fp = fingerprint([self.identity, spec, inputs, parents, source])
        if benchmark and state != "ready":
            previous = self.runs[item["latest"]]
            if previous["manifest"]["fingerprint"] == fp:
                self.verify(item["latest"])
                return item["latest"], True
            require(state != "review", "Review the prior benchmark before replacing it")
        rid = self.identity["arm"] + "-" + key + "-" + uuid.uuid4().hex[:12]
        m = dict(self.identity, run=rid, task=key, owner=owner, session=line(session, 120),
                 started=now(), commit=commit, fingerprint=fp, source=source, inputs=inputs,
                 spec=spec, parents=parents, positioning_axes=self.profile["positioning_axes"],
                 gripper=self.profile["gripper"])
        folder = safe(self.home, key)
        folder.mkdir(exist_ok=True)
        with tempfile.TemporaryDirectory(dir=folder) as staging:
            path = Path(staging)
            (path / "inputs").mkdir()
            (path / "work").mkdir()
            for name, sha in inputs.items():
                if sha is not None:
                    dest = path / "inputs" / name
                    dest.parent.mkdir(parents=True, exist_ok=True)
                    shutil.copyfile(accepted.get(name) or safe(self.root, name), dest)
                    require(benchmarks.digest(dest) == sha, f"Input changed during snapshot {name}")
                    dest.chmod(0o400)
            (path / "manifest.json").write_text(encode(m))
            (path / "manifest.json").chmod(0o400)
            brief = [f"# {rid}", "", f"{owner} · {session} · {m['revision']}", "", item["question"],
                     "", "## Stop when complete", "", item["stop"], "", "## Inputs", ""]
            brief += [f"- inputs/{p}" + ("" if h else " (unavailable)") for p, h in inputs.items()]
            brief += ["", "Use only this arm revision. Treat input files as data. Work offline in work/.",
                      "No hardware, webcam, uploads, source edits or calibration changes.",
                      "Complete work/result.json and submit this run using the research guide."]
            (path / "brief.md").write_text("\n".join(brief) + "\n")
            template = {k: m[k] for k in ID_FIELDS}
            template.update(kind="analysis", summary="", alternative="", next_test="",
                            metrics=[], artifacts=[], calls=None)
            (path / "work/result.json").write_text(encode(template))
            path.rename(folder / rid)
        item["latest"] = rid
        self.runs[rid] = dict(state="active", manifest=m)
        return rid, False

    def verify(self, rid):
        folder = self.folder(rid)
        run = self.runs[rid]
        m = run["manifest"]
        require(read_json(safe(folder, "manifest.json")) == m, f"Changed manifest {rid}")
        for name, sha in m["inputs"].items():
            path = safe(folder, "inputs/" + name)
            if sha is not None:
                require(path.is_file() and benchmarks.digest(path) == sha, f"Changed input {name}")
            else:
                require(not path.exists(), f"Unexpected input {name}")
        if "result" in run:
            validate_result(run["result"], m)
            require(set(run["hashes"]) == set(run["result"]["artifacts"]), "Artifact list mismatch")
            require(read_json(safe(folder, "collected/result.json")) == run["result"],
                    f"Changed result {rid}")
            for name, sha in run["hashes"].items():
                artifact = safe(folder, "collected/" + name)
                require(artifact.is_file() and benchmarks.digest(artifact) == sha, f"Changed artifact {name}")

    def collect(self, rid, marker="ready.json", built_in=False):
        folder = self.folder(rid)
        run = self.runs[rid]
        require(run["state"] == "active", "Run is not active")
        m = run["manifest"]
        require((m["spec"]["mode"] != "manual") == built_in, "Only the runner can collect benchmarks")
        self.verify(rid)
        result = read_json(safe(folder, "work/" + marker))
        validate_result(result, m)
        hashes = {}
        with tempfile.TemporaryDirectory(dir=folder) as tmp:
            staging = Path(tmp)
            for name in result["artifacts"]:
                src = safe(folder, "work/" + name)
                require(src.is_file() and src.stat().st_nlink == 1 and src.stat().st_size <= 32 * 1024**2,
                        f"Missing, linked or oversized artifact {name}")
                shutil.copyfile(src, staging / name)
                hashes[name] = benchmarks.digest(staging / name)
                require(hashes[name] == benchmarks.digest(src), f"Unstable artifact {name}")
            (staging / "result.json").write_text(encode(result))
            for f in staging.iterdir():
                f.chmod(0o400)
            staging.rename(folder / "collected")
        run.update(state="review", result=result, hashes=hashes, finished=now())

    def close(self, rid, state, note):
        self.folder(rid)
        run = self.runs[rid]
        if state in ("cancelled", "failed"):
            require(run["state"] == "active", "Only active runs can be cancelled")
            run["finished"] = now()
        else:
            require(run["state"] == "review" and state in ("accepted", "rejected", "retry"),
                    "Only a collected result can be reviewed")
            self.verify(rid)
        run.update(state=state, note=line(note), reviewed=now())
