"""Only synthetic paperwork in disposable Git checkouts. No policy execution."""
from datetime import datetime, timedelta, timezone
import json
import unittest
from unittest.mock import patch

from research import evaluation as ev, test_registry as fixtures
from research.registry import Registry, encode


class EvaluationTests(unittest.TestCase):
    def setUp(self):
        f = fixtures.ResearchTests()
        f.setUp()
        self.addCleanup(f.doCleanups)
        self.fixture = f
        self.reg = Registry(f.root, "stock-5")
        self.home = ev.folder(self.reg, "example")
        ev.init(self.home)
        self.plan = dict(ev.DRAFT, object="fixture", start_distribution="test sampler",
                         target_and_observer="labelled test region", deadline_s=30)
        for key in ev.INPUTS:
            self.plan[key] = self.file(key, key)
        self.origin = datetime(2025, 1, 1, tzinfo=timezone.utc)

    def file(self, name, content):
        (self.home / "files" / name).write_text(content)
        return name

    def freeze(self):
        (self.home / "plan.json").write_text(encode(self.plan))
        with patch.object(ev, "now", return_value=self.origin.isoformat()):
            ev.freeze(self.reg, self.home)
        self.data = ev.load(self.reg, self.home)

    def trial(self, case):
        row = ev.form(self.data, case)
        name = f"{case['phase']}-{case['number']}"
        start = self.origin + timedelta(minutes=case["number"] + (300 if case["phase"] == "real" else 0))
        receipt = dict(case, arm="stock-5", revision=self.data["revision"], commit=self.data["commit"],
                       config_sha256=self.data["hashes"][case["phase"]+"_config"],
                       calibration_sha256=self.data["hashes"]["calibration"], freeze_id=self.data["freeze_id"])
        row.update(dict.fromkeys(ev.FLAGS, True))
        row.update(attempts=1, elapsed_s=8, started_utc=start.isoformat(), notes="Synthetic",
                   actual_start="reset "+name, observation=self.file(name+".obs", name+"-o"),
                   trace=self.file(name+".log", name+"-t"), receipt=self.file(name+".json", encode(receipt)))
        if case["phase"] == "real":
            row["video"] = self.file(name+".mp4", name+"-v")
        return row

    def record(self, row):
        return ev.records(self.home, self.data, verify=False, pending=row)

    def test_cli_freeze_does_not_assume_success(self):
        call = self.fixture.call
        call("eval", "init", "example", ok=False)
        call("eval", "init", "another")
        call("eval", "freeze", "another", ok=False)
        self.freeze()
        call("eval", "freeze", "example", ok=False)
        packet = json.loads(call("eval", "next", "example", "real").stdout)
        self.assertEqual(packet, ev.form(self.data, self.data["cases"][200]))
        row = self.trial(self.data["cases"][200])
        row.update(placed=None, video=None)
        incoming = self.home / "trial.json"
        incoming.write_text(encode(row))
        call("eval", "record", "example", str(incoming))
        call("eval", "record", "example", str(incoming), ok=False)
        report = json.loads(call("eval", "score", "example").stdout)
        self.assertIsNone(report["real_feedback_edits"])
        group = report["surfaces"][row["surface"]]
        self.assertEqual(group["real"]["unknown"], 1)
        self.assertEqual(group["real"]["missing_evidence"], 1)
        self.assertIsNone(group["real"]["percent"])
        self.assertIsNone(group["zero_shot_percent"])
        self.assertFalse(report["numerical_and_evidence_checks"])
        self.fixture.activate_test_profile()
        call("eval", "init", "example", arm="six-axis", ok=False)

    def test_frozen_configuration_and_sources(self):
        self.plan["physical_per_surface"] = 9
        with self.assertRaises(ValueError):
            self.freeze()
        self.plan["physical_per_surface"] = 10
        extra = self.fixture.root / "live_native/uncommitted.cpp"
        extra.write_text("test")
        with self.assertRaises(ValueError):
            self.freeze()
        extra.unlink()
        self.freeze()
        self.assertEqual(len({x["seed"] for x in self.data["cases"]}), 220)
        self.file("real_config", "changed")
        with self.assertRaisesRegex(ValueError, "frozen input"):
            ev.load(self.reg, self.home)
        self.file("real_config", "real_config")
        path = self.home / "freeze.json"
        path.chmod(0o600)
        path.write_text(path.read_text().replace("test sampler", "changed sampler"))
        with self.assertRaisesRegex(ValueError, "modified freeze"):
            ev.load(self.reg, self.home)

    def test_no_swaps_duplicates_or_altered_artifacts(self):
        self.freeze()
        first, second, third = map(self.trial, self.data["cases"][:3])
        for row in (second, dict(first, seed=0), dict(first, localized="false"),
                    dict(first, started_utc="2001-01-01T00:00:00Z"),
                    dict(first, receipt=second["receipt"]), dict(first, observation="../plan.json")):
            with self.assertRaises(ValueError):
                self.record(row)
        self.record(first)
        for row in (third, dict(second, trace=first["trace"]),
                    dict(second, started_utc=first["started_utc"])):
            with self.assertRaises(ValueError):
                self.record(row)
        self.record(second)
        self.file(second["trace"], "changed")
        with self.assertRaisesRegex(ValueError, "Changed trial"):
            ev.score(self.home, self.data)
        (self.home/"records/sim-0001.json").unlink()
        with self.assertRaisesRegex(ValueError, "Gap"):
            ev.score(self.home, self.data)

    def test_thresholds_and_first_transfer(self):
        self.plan.update(history_complete=True, first_transfer=True)
        self.freeze()
        for case in self.data["cases"]:
            row = self.trial(case)
            if case["number"] <= (10 if case["phase"] == "sim" else 2):
                row.update(attempts=3, placed=False)
            self.record(row)
        report = ev.score(self.home, self.data)
        self.assertTrue(report["numerical_and_evidence_checks"])
        self.assertEqual(report["real_feedback_edits"], 0)
        for stats in report["surfaces"].values():
            self.assertEqual(stats["sim"]["success"], 95)
            self.assertEqual(stats["real"]["success"], 9)
            self.assertEqual(stats["real"]["retries"], 2)
            self.assertEqual(stats["real_minus_sim_pp"], -5)
            self.assertEqual(stats["zero_shot_percent"], 90)
        with self.assertRaisesRegex(ValueError, "All declared"):
            self.record(row)

    def test_receipt_identity_and_larger_declared_sample(self):
        self.plan["physical_per_surface"] = 11
        self.freeze()
        self.assertEqual(len(self.data["cases"]), 222)
        row = self.trial(self.data["cases"][200])
        receipt = json.loads((self.home / "files" / row["receipt"]).read_text())
        for key in ("arm", "revision", "phase", "seed", "config_sha256", "commit",
                    "calibration_sha256", "freeze_id"):
            self.file(row["receipt"], encode(dict(receipt, **{key: "wrong"})))
            with self.assertRaisesRegex(ValueError, "Runtime receipt"):
                self.record(row)
        miss = dict(row, placed=False)
        self.assertIsNone(ev.summary(self.plan, "real", [row]*10)["percent"])
        self.assertFalse(ev.summary(self.plan, "real", [row]*9+[miss]*2)["meets_rate"])
        self.assertTrue(ev.summary(self.plan, "real", [row]*10+[miss])["meets_rate"])

    def test_no_pooling_no_rescue_by_retries(self):
        self.freeze()
        for case in self.data["cases"][200:]:
            row = self.trial(case)
            if case["surface"] == "soft-mat" and case["number"] <= 4:
                row.update(attempts=4)
            self.record(row)
        report = ev.score(self.home, self.data)["surfaces"]
        self.assertEqual(report["hard-table"]["real"]["percent"], 100)
        self.assertEqual(report["soft-mat"]["real"]["percent"], 80)
        self.assertFalse(report["soft-mat"]["real"]["meets_rate"])
        self.assertIsNone(report["hard-table"]["zero_shot_percent"])
        r = self.trial(self.data["cases"][200])
        for problem in (dict(guard_ok=False), dict(autonomous=False), dict(independent_reset=False),
                        dict(video=None), dict(elapsed_s=31), dict(lifted=None), dict(placed=False)):
            result = ev.summary(self.plan, "real", [dict(r, **problem)])
            self.assertEqual(result["success"], 0)
        guarded = ev.summary(self.plan, "real", [r]*9+[dict(r, guard_ok=False)])
        self.assertTrue(guarded["meets_rate"])
        self.assertFalse(guarded["ready_for_review"])

    def test_real_feedback_disqualifies_first_transfer(self):
        git = self.fixture.git
        before = ev.git(self.reg.root, "rev-parse", "HEAD")
        (self.fixture.root / "live_native/change.cpp").write_text("synthetic revision")
        git("add", "live_native")
        git("commit", "-qm", "Synthetic change")
        after = ev.git(self.reg.root, "rev-parse", "HEAD")
        change = dict.fromkeys(ev.CHANGE, "test-only")
        change.update(public_model_url="https://example.invalid", feedback_source="real", disposition="reverted",
                      before_commit=before, after_commit=after, paired_evidence=self.file("pair", "synthetic"))
        (self.home/"history.json").write_text(encode(dict(changes=[change])))
        self.plan.update(history_complete=True, first_transfer=True)
        with self.assertRaisesRegex(ValueError, "Prior real"):
            self.freeze()
        self.plan["first_transfer"] = False
        self.freeze()
        report = ev.score(self.home, self.data)
        self.assertEqual(report["real_feedback_edits"], 1)
        self.assertIsNone(report["surfaces"]["soft-mat"]["zero_shot_percent"])
