"""Rebuildable local views. The registry is the source of truth."""
import csv
from html import escape
import io
from pathlib import Path
from string import Template

from .registry import atomic, status


def measured(m):
    if "total" not in m:
        value = m["value"]
        display = format(value, ".9g") if isinstance(value, float) else str(value)
        return f"{display} {m['unit']}"
    unknown = m.get("unknown", 0)
    if unknown and unknown == m["total"]:
        return f"Unknown for all {unknown}"
    return f"{m['value']} / {m['total']}" + (f" · {unknown} unknown" if unknown else "")


def csv_cell(value):
    if isinstance(value, str) and value.lstrip().startswith(("=", "+", "-", "@")):
        return "'" + value
    return value


def publish(home, db):
    identity, jobs, runs = db["identity"], db["tasks"], db["runs"]
    tasks, history = [], []
    states = {k: status(db, k) for k in jobs}
    output = io.StringIO()
    writer = csv.writer(output)
    writer.writerow(["arm", "revision", "profile", "task", "run", "owner", "state", "commit",
                     "fingerprint", "kind", "finished_utc", "metric", "value", "unit", "total", "unknown"])
    for key, job in sorted(jobs.items(), key=lambda pair: (states[pair[0]] != "ready", pair[0])):
        state = states[key]
        need = " · Needs " + ", ".join(job["needs"]) if job["needs"] else ""
        last = job["latest"]
        link = f'<a href="#{last}">{last}</a>' if last else ""
        tasks.append(f'<tr data-search><td>{key}</td><td><strong>{escape(job["question"])}</strong>'
                     f'<small>{escape(job["stop"] + need)}</small>{link}</td><td>{job["owner"]}</td>'
                     f'<td><span class="tag {state}">{state}</span></td></tr>')
    ordered = sorted(runs.items(), key=lambda pair: pair[1]["manifest"]["started"], reverse=True)
    for rid, run in ordered:
        m, result, state = run["manifest"], run.get("result", {}), run["state"]
        key = m["task"]
        files = f'<a href="{key}/{rid}/manifest.json">Manifest</a>'
        if result:
            files += f' · <a href="{key}/{rid}/collected/result.json">Result</a>'
            for name in result["artifacts"]:
                files += f' · <a download href="{key}/{rid}/collected/{name}">{name}</a>'
        values = []
        for metric in result.get("metrics", []):
            name = metric["name"]
            label = name.replace("_", " ").replace(".", " · ")
            label = label[:1].upper() + label[1:]
            values.append(f'<li title="{escape(name)}"><span>{escape(label)}</span>'
                          f'<b>{escape(measured(metric))}</b></li>')
            row = [m[k] for k in ("arm", "revision", "profile", "task", "run", "owner")]
            row += [state, m["commit"], m["fingerprint"], result["kind"], run["finished"]]
            row += [metric.get(k, "") for k in ("name", "value", "unit", "total", "unknown")]
            writer.writerow(list(map(csv_cell, row)))
        detail = ""
        for label, value in [("Alternative", result.get("alternative")), ("Next", result.get("next_test")),
                             ("Review", run.get("note"))]:
            if value:
                detail += f"<p><b>{label}</b> {escape(value)}</p>"
        calls = result.get("calls")
        usage = f" · {calls} model calls" if calls is not None else ""
        history.append(f'<article id="{rid}" data-search><span class="tag {state}">{state}</span>'
                       f'<h3>{key} · {escape(m["spec"]["question"])}</h3>'
                       f'<small>{rid} · {m["owner"]} · {escape(m["session"])} · {m["started"]} '
                       f'· {m["commit"][:10]} · {result.get("kind", "no result")}{usage}</small>'
                       f'<p>{escape(result.get("summary", ""))}</p><ul>{"".join(values)}</ul>'
                       f'{detail}<footer>{files}</footer></article>')
    template = Template(Path(__file__).with_name("board.html").read_text())
    totals = [list(states.values()).count(k) for k in ("ready", "active", "review")]
    page = template.substitute(arm=identity["arm"], revision=identity["revision"],
                               ready=totals[0], active=totals[1], review=totals[2],
                               runs=len(runs), tasks="\n".join(tasks),
                               history="\n".join(history) or "<p>No runs yet.</p>")
    atomic(home / "metrics.csv", output.getvalue())
    atomic(home / "index.html", page)
