"""Score reduced, previously simulated outcomes."""
import csv
import hashlib
import json

FIX = "assets/fixtures/"
IDENTITY = [
    "live_native/core/plant/servo.c",
    "live_native/core/control/packets.c",
    "live_native/core/feedback/so101_feedback.h",
    "live_native/core/plan/model.inc",
    "matrix/profile.c",
    "matrix/model/arm.xml",
    "matrix/model/variants.json",
    "matrix/model/cases.json",
    "matrix/inputs.json"
]
PEG = "assets/fixtures/optional-peg.csv"
EXPECTED = {"1": "LIGHT", "2": "MEDIUM", "3": "HEAVY"}
PROFILES = {"nominal": "sort", "calibrated": "calibrated"}
SORT = [FIX + group + "/" + name for group in PROFILES.values()
        for name in ("expected.csv", "finish.json")]
SAVED = SORT + [FIX + "archive.csv", PEG]


def digest(path):
    with path.open("rb") as data:
        return hashlib.file_digest(data, "sha256").hexdigest()


def rows(file):
    with file.open(newline="") as f:
        return list(csv.DictReader(f))


def count(name, value, total, unknown=0):
    return dict(name=name, value=value, unit="count", total=total, unknown=unknown)


def sorting(work, sources):
    metrics, decisions = [], []
    for label, (report, table) in sources.items():
        data, records = json.loads(report.read_text()), rows(table)
        if len(records) != 3 or {row["part_id"] for row in records} != set(EXPECTED):
            raise ValueError(f"{label} needs exactly one final row for each stock object")
        if data["why"] != "finished normally" or data["off"] is not True:
            raise ValueError(f"{label} did not reach the expected simulated stop")
        correct = misses = 0
        for r in records:
            item = r["part_id"]
            held, assigned = data["held"][item], r["assigned_bin"]
            if r["dropped"] not in ("0", "1") or not isinstance(held, bool):
                raise ValueError("Incomplete sorter outcome")
            released = r["dropped"] == "1"
            matched = released and assigned == EXPECTED[item]
            correct += matched
            misses += not held
            decisions.append([label, item, EXPECTED[item], assigned, held, released,
                              matched, "unknown", r["cycle_time_s"]])
        metrics.extend([count(f"{label}.correct_assignments", correct, 3),
                        count(f"{label}.missed_grasps", misses, 3),
                        count(f"{label}.confirmed_landings", 0, 3, unknown=3)])
    with (work / "assignments.csv").open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["profile", "id", "expected", "assigned", "held", "released",
                         "assignment_matched", "independent_landing", "cycle_s"])
        writer.writerows(decisions)
    return metrics


def saved(inputs, work):
    files = {label: (inputs / FIX / group / "finish.json", inputs / FIX / group / "expected.csv")
             for label, group in PROFILES.items()}
    metrics = sorting(work, files)
    cases = rows(inputs / FIX / "archive.csv")
    metrics.append(count("archive.release_parity",
                         sum(r["match_release"] == "True" for r in cases), len(cases)))
    artifacts = ["assignments.csv"]
    summary = "Indexed saved simulations. Normal termination can include wrong bin assignments."
    if (inputs / PEG).exists():
        # Only the warm series has full precision for all four paired layouts.
        warm = [r for r in rows(inputs / PEG) if r["case"].startswith("warm/")]
        if len({(r["case"], r["slot"]) for r in warm}) != 20 or len(warm) != 20:
            raise ValueError("Incomplete or duplicated warm peg series")
        for field in ("correct_hole_depth", "strict_radius_pass", "first_search"):
            if any(r[field] not in {"0", "1"} for r in warm):
                raise ValueError(f"Missing peg observation {field}")
            metrics.append(count("warm." + field, sum(int(r[field]) for r in warm), len(warm)))
        with (work / "warm.csv").open("w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(warm[0]))
            writer.writeheader()
            writer.writerows(warm)
        artifacts.append("warm.csv")
        summary += " Warm peg results count 20 targets in four layouts."
    else:
        summary += " Peg archive unavailable. No peg comparison."
    return dict(kind="saved-simulation", summary=summary, metrics=metrics, artifacts=artifacts,
                alternative="A drop command does not establish a final position.",
                next_test="Check the outcome rule on independent layouts.", calls=0)
