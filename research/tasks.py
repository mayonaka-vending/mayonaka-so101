"""Stock queue for a new registry. Runtime assignments live outside Git."""
from .benchmarks import FIX, SAVED, SORT, PEG

OWNERS = ("worker-a", "worker-b", "worker-c", "worker-d", "worker-e", "worker-f")


def task(owner, question, stop, inputs=(), needs=(), *, mode="manual", paused=False):
    return dict(owner=owner, question=question, stop=stop, inputs=list(inputs),
                needs=list(needs), mode=mode, paused=paused, latest=None)


STOCK = {
    "R01": task("worker-b", "How should we score pickup, release and verified placement across tasks?",
                "One protocol with controls, unknowns and a held-out test. No code.", SORT + [PEG]),
    "R02": task("worker-a", "Index saved sorter and motion outcomes",
                "Count assignments, known misses and recorded parity flags.", SAVED, mode="saved"),
    "R03": task("worker-a", "Apply the agreed placement rule to the indexed evidence",
                "Return a reproducible exception table. Preserve missing labels.", SAVED, ["R01", "R02"]),
    "R04": task("worker-c", "Explain the first unresolved placement discrepancy",
                "One competing explanation and one discriminating test.", SAVED, ["R03"], paused=True),
    "R05": task("worker-e", "Test the placement rule on a different fixture",
                "One falsifiable counterexample.", needs=["R01"], paused=True),
    "R06": task("worker-c", "Which archived fault cases could hide behind a normal exit?",
                "Group the 58 cases by stop and task. Identify one missing control.",
                [FIX + "archive.csv"]),
    "R07": task("worker-d", "Design an offline test for grip loss during transport",
                "One small prototype and a negative control. Separate jaw pressure from actual retention. "
                "List missing observations. Do not alter the controller.", SORT),
    "R09": task("worker-d", "How often do releases lack independent confirmation?",
                "Count unknown outcomes separately by profile.", SORT),
}
