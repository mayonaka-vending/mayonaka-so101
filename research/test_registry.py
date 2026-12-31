"""Exercise the real CLI in disposable Git checkouts. No robot runtime required."""
import concurrent.futures
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

from research.benchmarks import IDENTITY, PEG, SAVED


class ResearchTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name) / "checkout"
        self.root.mkdir()
        src = Path(__file__).resolve().parents[1]
        shutil.copy2(src / "rd", self.root)
        shutil.copytree(src / "research", self.root / "research")
        for file in SAVED + IDENTITY:
            if file != PEG:
                dest = self.root / file
                dest.parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(src / file, dest)
        self.git("init", "-q")
        self.git("add", "rd", "research", "assets", "live_native", "matrix")
        self.git("commit", "-qm", "Fixture")
        self.home = self.root / "evidence/rd/stock-5/stock-matrix-v1"

    def git(self, *args):
        subprocess.run(["git", "-c", "user.name=Local test", "-c", "user.email=test@localhost",
                        "-c", "core.hooksPath=/dev/null", "-c", "commit.gpgsign=false", *args],
                       cwd=self.root, check=True, capture_output=True)

    def call(self, *args, ok=True, arm="stock-5", root=None):
        p = subprocess.run(["./rd", arm, *args], cwd=root or self.root, text=True,
                           capture_output=True, timeout=30)
        if ok is not None:
            self.assertEqual(p.returncode == 0, ok, p.stdout + p.stderr)
        self.assertNotIn("Traceback", p.stderr)
        return p

    def db(self):
        return json.loads((self.home / "registry.json").read_text())

    def claim(self, key="R06", owner="worker-c", arm="stock-5"):
        rid, brief = self.call("claim", key, owner, "worker", arm=arm).stdout.splitlines()
        work = Path(brief).parent / "work"
        result = json.loads((work / "result.json").read_text())
        result.update(summary="Observed <flag>", alternative="Clock drift", next_test="Verify offset",
                      metrics=[dict(name="cases", unit="count", value=1, total=3, unknown=1)])
        return rid, work, result

    def activate_test_profile(self):
        # Deliberately artificial identity. Never installed in the real workspace.
        name = "variants/six-axis/model.test"
        path = self.root / name
        path.parent.mkdir(parents=True)
        path.write_text("Test-only payload")
        profile = dict(arm="six-axis", revision="test-v1", positioning_axes=6,
                       gripper="test-only", model=name,
                       inputs={name: hashlib.sha256(path.read_bytes()).hexdigest()})
        (path.parent / "research.json").write_text(json.dumps(profile))
        self.git("add", "variants")
        self.git("commit", "-qm", "Synthetic test manifest")
        return path

    def test_simultaneous_worktree_claims(self):
        other = self.root.parent / "other"
        self.git("worktree", "add", "-q", "--detach", str(other), "HEAD")
        def compete(i):
            return self.call("claim", "R07", "worker-d", str(i), ok=None,
                             root=self.root if i % 2 else other).returncode
        with concurrent.futures.ThreadPoolExecutor(6) as workers:
            codes = list(workers.map(compete, range(6)))
        self.assertEqual(codes.count(0), 1)
        self.assertEqual(len(self.db()["runs"]), 1)
        self.assertFalse((other / "evidence").exists())

    def test_ownership_dependencies_and_review(self):
        self.call("claim", "R06", "worker-d", "wrong", ok=False)
        self.call("claim", "R03", "worker-a", "early", ok=False)
        self.call("claim", "R05", "worker-e", "paused", ok=False)
        self.call("add", "Q1", "worker-d", "Test two", "--stop", "One table", "--needs", "R06")
        self.call("add", "Q2", "worker-c", "Test two", "--stop", "One table", ok=False)
        self.call("add", "Q3", "worker-c", "Missing", "--stop", "One table", "--needs", "BAD", ok=False)
        rid, work, result = self.claim()
        (work / "note.txt").write_text("Evidence")
        result["artifacts"] = ["note.txt"]
        (work / "ready.json").write_text(json.dumps(result))
        self.call("board")
        self.call("collect")
        self.call("claim", "Q1", "worker-d", "early", ok=False)
        self.call("submit", rid, ok=False)
        self.call("review", rid, "accept", "Evidence checked")
        (work / "note.txt").write_text("Draft changed")
        self.call("verify")
        child, out, _ = self.claim("Q1", "worker-d")
        self.assertEqual((out.parent / "inputs/accepted/R06/note.txt").read_text(), "Evidence")
        self.assertNotEqual(rid, child)
        self.assertIn("Observed &lt;flag&gt;", (self.home / "index.html").read_text())
        self.assertIn("cases,1,count,3,1", (self.home / "metrics.csv").read_text())
        (work.parent / "collected/note.txt").unlink()
        self.call("verify", ok=False)

    def test_next_and_single_active_claim_per_session(self):
        rid, work, result = self.claim("next", "worker-d")
        self.assertEqual(result["task"], "R07")
        self.call("claim", "next", "worker-d", "worker", ok=False)
        self.call("pause", "R09")
        self.call("claim", "next", "worker-d", "different", ok=False)
        self.call("resume", "R09")
        second = self.call("claim", "next", "worker-d", "different")
        self.assertIn("stock-5-R09-", second.stdout)
        self.call("claim", "next", "worker-e", "paused", ok=False)

    def test_cross_arm_data_rejected(self):
        self.call("board", arm="six-axis", ok=False)
        self.assertFalse(self.home.parent.parent.exists())
        model = self.activate_test_profile()
        self.call("bench", "saved", arm="six-axis", ok=False)
        self.call("add", "R06", "worker-f", "Other arm", "--stop", "One result",
                  "--input", SAVED[0], arm="six-axis", ok=False)
        self.call("add", "R06", "worker-f", "Other arm", "--stop", "One result", arm="six-axis")
        stock, work, result = self.claim()
        other, other_work, other_result = self.claim("R06", "worker-f", "six-axis")
        self.assertNotEqual(work.parent.parent.parent, other_work.parent.parent.parent)
        self.call("show", stock, arm="six-axis", ok=False)
        self.call("show", other, ok=False)
        (work / "ready.json").write_text(json.dumps(other_result))
        self.call("collect", ok=False)
        self.assertEqual(self.db()["runs"][stock]["state"], "active")
        self.assertFalse((work.parent / "collected").exists())
        model.write_text("Changed model")
        self.call("board", arm="six-axis", ok=False)
        self.call("verify")

    def test_malformed_or_partial_input_does_not_block_other_workers(self):
        rid, work, result = self.claim()
        second, more, good = self.claim("R07", "worker-d")
        (work / "ready.json").write_text("{")
        (more / "ready.json").write_text(json.dumps(good))
        self.call("collect", ok=False)
        self.assertEqual(self.db()["runs"][second]["state"], "review")
        for changes in (dict(arm="six-axis"), dict(run=second), dict(owner="worker-d"),
                        dict(fingerprint="bad"), dict(metrics=[dict(name="bad", unit="count", value=4, total=3)]),
                        dict(metrics=[dict(name="bad", unit="s", value=float("nan"))]),
                        dict(artifacts=["../manifest.json"])):
            (work / "ready.json").write_text(json.dumps(result | changes))
            self.call("collect", ok=False)
        (work / "linked").symlink_to(self.root / "rd")
        (work / "ready.json").write_text(json.dumps(result | dict(artifacts=["linked"])))
        self.call("collect", ok=False)
        self.assertEqual(self.db()["runs"][rid]["state"], "active")
        (work / "ready.json").unlink()
        (work / "result.json").write_text(json.dumps(result))
        self.call("submit", rid)
        self.call("review", rid, "retry", "Different question")
        replacement, _, _ = self.claim()
        self.assertNotEqual(replacement, rid)
        self.call("cancel", replacement, "Abandoned")
        self.assertEqual(self.db()["runs"][replacement]["state"], "cancelled")

    def test_frozen_hashes_and_read_only_snapshots(self):
        self.call("add", "Q1", "worker-d", "Unpinned", "--stop", "One", "--input", "../rd", ok=False)
        rid, work, data = self.claim()
        snap = work.parent / "inputs/assets/fixtures/archive.csv"
        snap.chmod(0o600)
        snap.write_text("Altered")
        (work / "result.json").write_text(json.dumps(data))
        self.call("submit", rid, ok=False)
        self.call("verify", ok=False)
        (self.root / SAVED[0]).write_text("Wrong baseline")
        self.call("bench", "saved", ok=False)
        self.assertEqual(len(self.db()["runs"]), 1)

    def test_saved_cache_and_missing_optional_archive(self):
        self.call("bench", "saved")
        self.assertIn("Reused", self.call("bench", "saved").stdout)
        runs = self.db()["runs"]
        self.assertEqual(len(runs), 1)
        result = next(iter(runs.values()))["result"]
        self.assertIn("unavailable", result["summary"])
        metrics = {r["name"]: r for r in result["metrics"]}
        self.assertEqual(metrics["nominal.correct_assignments"]["value"], 3)
        self.assertEqual(metrics["calibrated.correct_assignments"]["value"], 0)
        self.assertEqual(metrics["calibrated.missed_grasps"]["value"], 1)
        self.assertEqual(metrics["calibrated.confirmed_landings"]["unknown"], 3)
        self.assertEqual(metrics["archive.release_parity"]["total"], 58)
        self.call("verify")

    @unittest.skipUnless(shutil.which("bwrap"), "Bubblewrap unavailable")
    def test_isolated_workspace(self):
        rid, work, result = self.claim()
        self.call("sandbox", rid, "--", "/bin/sh", "-ec",
                  "test ! -e /dev/video0; test ! -e /dev/ttyUSB0; test ! -e /home; "
                  "test -f /inputs/assets/fixtures/archive.csv; "
                  "if touch /inputs/other; then exit 1; fi; echo ok > check.txt")
        self.assertEqual((work / "check.txt").read_text(), "ok\n")


if __name__ == "__main__":
    unittest.main()
