"""Offline bookkeeping for stock manipulation. This module never launches a policy."""
from collections import Counter
from datetime import datetime, timezone
import hashlib
import math
import re
import secrets

from .benchmarks import digest, IDENTITY
from .registry import atomic, encode, fingerprint, git, line, now, read_json, require, safe

SURFACES = ("hard-table", "soft-mat")
# Minimums are per surface. A session may predeclare more physical trials.
PROTOCOL = "stock-pick-place-v1"
DRAFT = dict(object="", start_distribution="", target_and_observer="", deadline_s=None,
             max_attempts=3, physical_per_surface=10, history_complete=False, first_transfer=None,
             sim_config="", real_config="", calibration="", setup_and_sampler="", policy_review="")
INPUTS = ("sim_config", "real_config", "calibration", "setup_and_sampler", "policy_review")
CHANGE = dict(model="", public_model_url="", feedback_source="", feedback="", rationale="",
              change="", before_commit="", after_commit="", before_result="", after_result="",
              paired_evidence="", disposition="")
STAGES = ("localized", "planned", "lifted", "retained", "placed")
CONDITIONS = ("independent_reset", "autonomous", "guard_ok")
FLAGS = CONDITIONS + STAGES


def folder(reg, name):
    require(reg.identity["arm"] == "stock-5", "This protocol is for stock-5 only")
    require(re.fullmatch(r"[a-z][a-z0-9_-]{0,55}", name), "Choose a short lowercase study ID")
    return safe(reg.home, "evaluations/" + name)


def init(home):
    home.mkdir(mode=0o700, parents=True, exist_ok=False)
    for name in ("files", "records"):
        (home / name).mkdir()
    for name, data in (("plan", DRAFT), ("history", {"changes": []}), ("change-template", CHANGE)):
        atomic(home / (name + ".json"), encode(data))


def file_hash(home, name):
    path = safe(safe(home, "files"), line(name))
    require(path.is_file() and path.stat().st_size > 0, f"Missing or empty evidence file {name}")
    return digest(path)


def check_plan(home, plan, history):
    require(plan.keys() == DRAFT.keys(), "Use the supplied plan fields")
    for name in ("object", "start_distribution", "target_and_observer"):
        line(plan[name])
    for name, low in (("deadline_s", 1), ("max_attempts", 1), ("physical_per_surface", 10)):
        require(type(plan[name]) is int and plan[name] >= low, f"{name} must be an integer >= {low}")
    require(type(plan["history_complete"]) is bool and
            type(plan["first_transfer"]) in (bool, type(None)), "Invalid transfer declaration")
    require(set(history) == {"changes"} and isinstance(history["changes"], list), "Invalid history")
    files = {k: file_hash(home, plan[k]) for k in INPUTS}
    for i, change in enumerate(history["changes"]):
        require(isinstance(change, dict) and change.keys() == CHANGE.keys(), "Use change-template.json")
        for value in change.values():
            line(value)
        require(change["feedback_source"] in ("sim", "real") and
                change["disposition"] in ("retained", "rejected", "reverted"), "Invalid change entry")
        require((change["model"] == "human" and change["public_model_url"] == "n/a")
                or (change["model"] != "human" and change["public_model_url"].startswith("https://")),
                "Document the public model or mark a human change")
        a, b = change["before_commit"], change["after_commit"]
        require(a != b and all(re.fullmatch("[0-9a-f]{40}", v) for v in (a, b)),
                "List distinct full before and after commit IDs")
        require(not (plan["first_transfer"] and change["feedback_source"] == "real"),
                "Prior real-feedback changes rule out a first transfer")
        files[f"change-{i+1}"] = file_hash(home, change["paired_evidence"])
    return files


def schedule(seed, count):
    # Independent streams, with surface order randomized in each block of two.
    for phase, n in (("sim", 100), ("real", count)):
        for i in range(n):
            token = hashlib.sha256(f"{seed}/{phase}/{i}".encode()).digest()
            for j in range(2):
                yield dict(phase=phase, number=2*i+j+1, surface=SURFACES[(token[0]+j) % 2],
                           seed=int.from_bytes(token[1+6*j:7+6*j], "big"))


def freeze(reg, home):
    path = safe(home, "freeze.json")
    require(not path.exists(), "Already frozen. Give a revision a new study ID.")
    require(not git(reg.root, "status", "--porcelain", "--", "live_native", "research", "rd",
                    "assets/fixtures", "matrix"), "Commit policy, evaluator and fixture edits before freezing")
    plan = read_json(safe(home, "plan.json"))
    history = read_json(safe(home, "history.json"))
    inputs = check_plan(home, plan, history)
    for change in history["changes"]:
        before, after = change["before_commit"], change["after_commit"]
        require(git(reg.root, "diff", "--name-only", before, after, "--"),
                "A policy change must have a committed diff, including any parameter edits.")
    reg.input_hashes({"inputs": IDENTITY})
    seed = secrets.token_hex(16)
    cases = list(schedule(seed, plan["physical_per_surface"]))
    require(len({c["seed"] for c in cases}) == len(cases), "Seed collision. Freeze again.")
    data = dict(reg.identity, study=home.name, protocol=PROTOCOL, frozen=now(), seed=seed,
                commit=git(reg.root, "rev-parse", "HEAD"), native_tree=git(reg.root, "rev-parse", "HEAD:live_native"),
                plan=plan, history=history, hashes=inputs, cases=cases)
    atomic(path, encode(dict(data, freeze_id=fingerprint(data))))
    path.chmod(0o400)
    return fingerprint(data)


def load(reg, home):
    data = read_json(safe(home, "freeze.json"))
    fid = data.pop("freeze_id")
    require(fingerprint(data) == fid and data["protocol"] == PROTOCOL and data["study"] == home.name
            and all(data[k] == v for k, v in reg.identity.items()), "Wrong or modified freeze")
    require(data["cases"] == list(schedule(data["seed"], data["plan"]["physical_per_surface"])),
            "Modified schedule")
    require(check_plan(home, data["plan"], data["history"]) == data["hashes"],
            "A frozen input or change record has changed")
    return dict(data, freeze_id=fid)


def form(data, case):
    return dict(case, freeze_id=data["freeze_id"], started_utc=None, actual_start=None,
                **dict.fromkeys(FLAGS), attempts=None, elapsed_s=None, notes=None,
                receipt=None, trace=None, observation=None, video=None)


def timestamp(value):
    dt = datetime.fromisoformat(line(value))
    require(dt.utcoffset() is not None, "Timestamp needs a UTC offset")
    return dt


def validate(data, case, row):
    require(isinstance(row, dict) and row.keys() == form(data, case).keys(), "Use the supplied trial fields")
    require(all(type(row[k]) is type(v) and row[k] == v for k, v in case.items())
            and row["freeze_id"] == data["freeze_id"], "Wrong study or out-of-order trial")
    require(timestamp(data["frozen"]) <= timestamp(row["started_utc"]) <= datetime.now(timezone.utc),
            "Trial predates freeze or starts in the future")
    line(row["notes"])
    for k in ("actual_start", "receipt", "trace", "observation", "video"):
        if row[k] is not None:
            line(row[k])
    for key in FLAGS:
        require(type(row[key]) in (bool, type(None)), f"{key} must be true, false or null")
    tries, seconds = row["attempts"], row["elapsed_s"]
    require(tries is None or (type(tries) is int and tries >= 0), "Invalid attempts")
    require(seconds is None or (type(seconds) in (int, float) and math.isfinite(seconds)
                                and seconds >= 0), "Invalid elapsed time")


def evidence(home, data, case, row):
    names = ("receipt", "trace", "observation", "video")
    hashes = {k: file_hash(home, row[k]) for k in names if row[k] is not None}
    require(len(set(hashes.values())) == len(hashes), "Supply separate evidence files for each role")
    if "receipt" in hashes:
        receipt = read_json(safe(safe(home, "files"), row["receipt"]))
        expected = dict(case, arm=data["arm"], revision=data["revision"], commit=data["commit"],
                        config_sha256=data["hashes"][case["phase"] + "_config"],
                        calibration_sha256=data["hashes"]["calibration"], freeze_id=data["freeze_id"])
        require(all(type(receipt.get(k)) is type(v) and receipt[k] == v for k,v in expected.items()),
                "Runtime receipt does not match the frozen case, commit, configuration or calibration")
    return hashes


def append_checked(data, case, item, group, seen):
    entry = item["entry"]
    row = entry["trial"]
    require(fingerprint(entry) == item["id"], "Modified trial record")
    validate(data, case, row)
    require(case["number"] == len(group)+1, "Gap in consecutive trials")
    require(entry["previous"] == (group[-1]["id"] if group else data["freeze_id"]), "Broken trial order")
    if group:
        previous = group[-1]["entry"]["trial"]
        gap = timestamp(row["started_utc"]) - timestamp(previous["started_utc"])
        require(gap.total_seconds() >= (previous["elapsed_s"] or 0) and gap.total_seconds() > 0,
                "Trial starts must be consecutive and trials cannot overlap")
    for key in ("receipt", "trace", "video"):
        if key in entry["hashes"]:
            value = entry["hashes"][key]
            require(value not in seen, "Repeated runtime evidence")
            seen.add(value)
    group.append(item)


def records(home, data, *, verify, pending=None):
    """Check ordered prefixes. Rehash the potentially large media at report time."""
    directory = safe(home, "records")
    paths = {p.name for p in directory.iterdir()}
    seen = set()
    result = {"sim": [], "real": []}
    for case in data["cases"]:
        group = result[case["phase"]]
        name = f"{case['phase']}-{case['number']:04d}.json"
        if name not in paths:
            continue
        paths.remove(name)
        item = read_json(safe(directory, name))
        append_checked(data, case, item, group, seen)
        if verify:
            entry = item["entry"]
            require(entry["hashes"] == evidence(home, data, case, entry["trial"]), "Changed trial evidence")
    require(not paths, "Unexpected file in records/")
    if pending is not None:
        phase = pending["phase"]
        require(phase in ("sim", "real"), "Unknown phase")
        group = result[phase]
        number = len(group)+1
        case = next((c for c in data["cases"] if c["phase"] == phase and c["number"] == number), None)
        require(case is not None, "All declared trials are recorded")
        validate(data, case, pending)
        entry = dict(trial=pending, hashes=evidence(home, data, case, pending),
                     previous=group[-1]["id"] if group else data["freeze_id"])
        item = dict(entry=entry, id=fingerprint(entry))
        append_checked(data, case, item, group, seen)
        path = safe(home, f"records/{phase}-{number:04d}.json")
        atomic(path, encode(item))
        path.chmod(0o400)
    return result


def summary(plan, phase, rows):
    n = 100 if phase == "sim" else plan["physical_per_surface"]
    threshold = 95 if phase == "sim" else 90
    counts = Counter()
    for r in rows:
        files = ("trace", "receipt", "observation") + (("video",) if phase == "real" else ())
        missing = any(r[k] is None for k in (*files, "actual_start"))
        tries, elapsed = r["attempts"], r["elapsed_s"]
        failed = (any(r[k] is False for k in FLAGS)
                  or (tries is not None and not 1 <= tries <= plan["max_attempts"])
                  or (elapsed is not None and elapsed > plan["deadline_s"]))
        unknown = missing or tries is None or elapsed is None or any(r[k] is None for k in FLAGS)
        counts["missing_evidence"] += missing
        counts["guard_or_protocol_issue"] += any(r[k] is not True for k in CONDITIONS)
        counts["retries"] += max(0, (tries or 0)-1)
        for k in STAGES:
            counts[k] += r[k] is True
        if failed:
            counts["failure"] += 1
        elif unknown:
            counts["unknown"] += 1
        else:
            counts["success"] += 1
            counts["first_attempt"] += tries == 1
    complete = len(rows) == n
    rate = 100 * counts["success"] / n if complete else None
    return dict(planned=n, recorded=len(rows), success=counts["success"], first_attempt=counts["first_attempt"],
                failure=counts["failure"], unknown=counts["unknown"], retries=counts["retries"],
                confirmed={k: counts[k] for k in STAGES}, missing_evidence=counts["missing_evidence"],
                guard_or_protocol_issue=counts["guard_or_protocol_issue"], percent=rate, minimum=threshold,
                meets_rate=complete and rate >= threshold,
                ready_for_review=complete and rate >= threshold and not counts["missing_evidence"]
                and not counts["guard_or_protocol_issue"])


def score(home, data):
    groups = records(home, data, verify=True)
    plan = data["plan"]
    changes = data["history"]["changes"]
    edits = sum(c["feedback_source"] == "real" for c in changes)
    first = plan["history_complete"] and plan["first_transfer"] is True and not edits
    sim_first = False
    if len(groups["sim"]) == 100 * len(SURFACES) and groups["real"]:
        last = groups["sim"][-1]["entry"]["trial"]
        start_real = timestamp(groups["real"][0]["entry"]["trial"]["started_utc"])
        gap = (start_real - timestamp(last["started_utc"])).total_seconds()
        sim_first = last["elapsed_s"] is not None and gap >= last["elapsed_s"] and gap > 0
    per_surface = {}
    for surface in SURFACES:
        rates = {}
        for phase, group in groups.items():
            rows = [it["entry"]["trial"] for it in group if it["entry"]["trial"]["surface"] == surface]
            rates[phase] = summary(plan, phase, rows)
        sim, real = rates["sim"]["percent"], rates["real"]["percent"]
        rates["real_minus_sim_pp"] = real-sim if real is not None and sim is not None else None
        transferable = (first and sim_first and not rates["real"]["missing_evidence"]
                        and not rates["real"]["guard_or_protocol_issue"])
        rates["zero_shot_percent"] = real if transferable else None
        per_surface[surface] = rates
    return dict(study=home.name, protocol=PROTOCOL, arm=data["arm"], commit=data["commit"],
                freeze_id=data["freeze_id"], surfaces=per_surface, simulation_first=sim_first,
                last_record={k: v[-1]["id"] if v else None for k, v in groups.items()},
                documented_iterations=len(changes), documented_real_feedback_edits=edits,
                model_iterations=sum(c["model"] != "human" for c in changes),
                real_feedback_edits=edits if plan["history_complete"] else None,
                numerical_and_evidence_checks=sim_first and all(
                    r[p]["ready_for_review"] for r in per_surface.values() for p in ("sim", "real")),
                review="Manual review required for provenance, independence, policy, video and public release. "
                       "Manipulation scores cannot establish locomotion eligibility or authorize hardware.")


def command(reg, args):
    home = folder(reg, args.name)
    if args.operation == "init":
        init(home)
        return dict(draft=str(home), status="Draft only. No test or hardware action.")
    if args.operation == "freeze":
        return dict(freeze_id=freeze(reg, home), path=str(home / "freeze.json"))
    data = load(reg, home)
    if args.operation == "score":
        return score(home, data)
    if args.operation == "record":
        trial = read_json(args.input)
        groups = records(home, data, verify=False, pending=trial)
        return dict(record_id=groups[trial["phase"]][-1]["id"])
    n = len(records(home, data, verify=False)[args.phase])
    for case in data["cases"]:
        if case["phase"] == args.phase and case["number"] == n+1:
            return form(data, case)
    raise ValueError("All declared trials are recorded")
