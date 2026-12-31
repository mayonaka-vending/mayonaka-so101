"""Offline checks for the matrix inputs and result verifier. No simulation needed."""
import gzip
import hashlib
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch
from xml.etree import ElementTree as et

import fetch
import run
import scene


class MatrixTests(unittest.TestCase):
    def setUp(self):
        folder = TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.folder = Path(folder.name)

    def test_missing_tools_leave_no_output(self):
        out = self.folder / "custom"
        for tool in ("cmake", "cc", "c++"):
            for args in ([], ["--out", str(out)]):
                with self.subTest(tool=tool, args=args), patch.object(run, "ROOT", self.folder), \
                        patch.object(sys, "argv", ["run.py", *args]), \
                        patch.object(run.shutil, "which", side_effect=lambda t: None if t == tool else t):
                    with self.assertRaises(ValueError) as exc:
                        run.main()
                    self.assertEqual(str(exc.exception), f"Missing build tools: {tool}. {run.INSTALL}")
                    self.assertFalse(list(self.folder.iterdir()))

    def test_missing_zlib_leaves_no_output(self):
        with patch.object(run, "ROOT", self.folder), patch.object(sys, "argv", ["run.py"]), \
                patch.object(run.shutil, "which", return_value="found"), \
                patch.object(run.platform, "system", return_value="Linux"), \
                patch.object(run.platform, "machine", return_value="x86_64"), \
                patch.object(run.subprocess, "run") as probe:
            probe.return_value.returncode = 1
            with self.assertRaisesRegex(ValueError, "zlib.h.*zlib1g-dev"):
                run.main()
        self.assertFalse(list(self.folder.iterdir()))

    def test_output_conflict_before_fetch_and_on_creation(self):
        out = self.folder / "existing"
        out.mkdir()
        marker = out / "keep"
        marker.write_text("untouched")
        message = f"Output directory {out} already exists; choose a new --out"
        with patch.object(run, "preflight"), patch.object(run, "ROOT", self.folder), \
                patch.object(sys, "argv", ["run.py", "--out", str(out)]), \
                patch.object(fetch, "verify") as check:
            with self.assertRaises(ValueError) as early:
                run.main()
            self.assertEqual(str(early.exception), message)
            check.assert_not_called()
            with self.assertRaises(ValueError) as late:
                run.run(self.folder, out, None)
            self.assertEqual(str(late.exception), message)
        self.assertEqual(marker.read_text(), "untouched")
        self.assertEqual(list(out.iterdir()), [marker])

    def test_inventory(self):
        rows, definitions = run.load_plan()
        self.assertEqual(len(rows), 58)
        self.assertEqual(len({id(spec) for spec in definitions.values()}), 26)
        self.assertEqual(len(fetch.LOCK), 17)
        for key, count in zip(run.TOTALS, (232209, 229356, 384578, 1784648, 9417700, 1397123)):
            self.assertEqual(sum(int(r[key]) for r in rows), count)
        for r in rows:
            for field in ("events_sha256", "result_sha256", "telemetry_sha256"):
                self.assertRegex(r[field], "^[0-9a-f]{64}$")

    def test_model_inputs(self):
        base = run.HERE / "model/arm.xml"
        arm = et.parse(base)
        self.assertEqual(arm.find("compiler").get("meshdir"), "assets")
        paths = {"robot/assets/" + node.get("file") for node in arm.findall(".//*[@file]")}
        self.assertEqual(paths, {k for k in fetch.LOCK if k.endswith(".stl")})
        for spec in run.read(run.HERE / "model/variants.json").values():
            world = scene.assemble(et.parse(base).getroot(), spec).find("worldbody")
            self.assertEqual(len(list(world.iter("joint"))), 12)
            self.assertIsNotNone(world.find("body[@name='pickblock']"))

    def test_every_comparison_matters(self):
        row = run.load_plan()[0][0]
        self.assertEqual(run.compare(row, dict(row)), [])
        for field in (*run.TOTALS, "stop", "events_sha256", "result_sha256", "telemetry_sha256"):
            self.assertEqual(run.compare(row, {**row, field: "changed"}), [field])

    def log(self, values):
        target = self.folder / "servo_logs/run.csv.gz"
        target.parent.mkdir(exist_ok=True)
        with gzip.open(target, "wb") as stream:
            stream.write(run.HEADER + b"\r\n" + b",".join(values) + b"\r\n")
        return target

    def test_only_host_timestamp_is_ignored(self):
        original = [b"0"] * 19
        count, expected = run.feedback(self.log(original))
        self.assertEqual(count, 1)
        for i in range(19):
            changed = original.copy()
            changed[i] = b"1"
            self.assertEqual(run.feedback(self.log(changed))[1] == expected, i == 5)
        with self.assertRaises(ValueError):
            run.feedback(self.log(original[:-1]))

    def test_incomplete_simulation_is_rejected(self):
        self.log([b"0"] * 19)
        report = dict(stats={}, why="test", steps=1, off=True, confirmed_off=True,
                      trace=dict(attempts=1, truncated=False))
        (self.folder / "events.bin").write_bytes(b"test")
        for field in ("off", "confirmed_off", "truncated", "attempts"):
            changed = dict(report)
            if field in report["trace"]:
                changed["trace"] = {**report["trace"], field: True if field == "truncated" else 2}
            else:
                changed[field] = False
            (self.folder / "result.json").write_text(json.dumps(changed))
            with self.assertRaises(ValueError):
                run.measure(self.folder)

    def test_cache_integrity(self):
        lock = {"local": dict(size=2, sha256=hashlib.sha256(b"ok").hexdigest())}
        with patch.object(fetch, "LOCK", lock):
            path = self.folder / "local"
            with self.assertRaises(ValueError):
                fetch.verify(self.folder)
            path.write_bytes(b"ok")
            fetch.verify(self.folder)
            path.write_bytes(b"no")
            with self.assertRaises(ValueError):
                fetch.verify(self.folder)
            with self.assertRaises(ValueError):
                fetch.fetch(self.folder)
            self.assertEqual(path.read_bytes(), b"no")
