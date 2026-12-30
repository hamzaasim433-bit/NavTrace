"""Release gates for the scan reader, training split and published data products."""
import base64
import gzip
import json
from pathlib import Path
import sqlite3
import struct
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

import pipeline
import sensors


class InstrumentTests(unittest.TestCase):
    def test_binary_contract(self):
        with tempfile.TemporaryDirectory() as td:
            path = Path(td) / "lidar.bin"
            values = [4000] * 180
            values[90] = 630
            good = b"NTS1" + struct.pack("<182H", 2, 0, *values)
            path.write_bytes(good)
            runs = {2: [[2, 0, 0, 0, 0, 0, 0, .630, .630]]}
            self.assertEqual(sensors.read_scans(path, runs)[2][0, 90], 630)
            for bad in [b"NT22" + good[4:], good[:-1], good + b"1",
                        good[:6] + b"\x01\x00" + good[8:], good[:8] + b"\xff\xff" + good[10:],
                        good[:188] + b"\x74\x02" + good[190:]]:
                path.write_bytes(bad)
                with self.assertRaises(ValueError):
                    sensors.read_scans(path, runs)

    def test_known_wall_and_missing_scan(self):
        beams = np.full((5, 180), 4000, dtype="<u2")
        beams[0, 90] = 1500
        beams[1, :] = sensors.MISSING
        x = sensors.extract(beams, np.ones(5), np.zeros(5))
        np.testing.assert_allclose(x[0, [0, 1, 5, 6, 7, 8]], [1.5, 1.5, .5, .5, 1.4, 1])
        self.assertEqual(x[1, 10], 1)
        self.assertEqual(x[1, 5], 4)

    def test_future_changes_cannot_reach_features(self):
        scan = np.full((40, 180), 1400, dtype="<u2")
        controls = np.zeros((40, 2))
        before = sensors.extract(*sensors.observe(33, scan, controls, "nominal"))
        scan[21:] = 300
        controls[21:] = .8
        after = sensors.extract(*sensors.observe(33, scan, controls, "nominal"))
        np.testing.assert_array_equal(before[:21], after[:21])
        self.assertFalse(np.array_equal(before[21:], after[21:]))

    def test_blind_sector_and_repeatability(self):
        clean = np.full((40, 180), 1300, dtype="<u2")
        command = np.zeros((40, 2))
        a = sensors.observe(0, clean, command, "degraded")
        b = sensors.observe(0, clean, command, "degraded")
        for x, y in zip(a, b):
            np.testing.assert_array_equal(x, y)
        self.assertTrue((a[0][:10, :18] == sensors.MISSING).all())
        self.assertTrue((a[0][10:, :18] != sensors.MISSING).any())


class SnapshotTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.db = sqlite3.connect("file:navtrace.sqlite?mode=ro", uri=True)
        cls.addClassCleanup(cls.db.close)

    def test_replay_matches_database(self):
        text = Path("NavTrace.html").read_text(encoding="utf-8")
        payload = text.split('<script id="payload" type="application/json">')[1].split("</script>")[0]
        data = json.loads(payload)
        for key, course in data["courses"].items():
            packed = gzip.decompress(base64.b64decode(course["scans"]))
            stored = self.db.execute("SELECT observed_mm FROM lidar WHERE run=? ORDER BY tick", (int(key),))
            self.assertEqual(packed, b"".join(row[0] for row in stored))
            frames = course["frames"]
            for tick, prob, label in self.db.execute(
                    "SELECT tick,probability,label FROM predictions WHERE run=? AND model='fusion'", (int(key),)):
                self.assertAlmostEqual(frames[tick][11], prob, delta=.000001)
                self.assertEqual(frames[tick][12], label)

    def test_training_only_scaling_and_sql_reconciliation(self):
        rows = pipeline.read_runs()
        raw = sensors.read_scans("lidar.bin", rows)
        train = {k: r for k, r in rows.items() if k < 100}
        x, _ = sensors.matrix(sensors.measure(train, raw, "nominal"), train, sorted(train))
        model = json.loads(Path("sensor-model.json").read_text())
        np.testing.assert_allclose(model["mean"], x.mean(0))
        np.testing.assert_allclose(model["std"], x.std(0))
        report = json.loads(Path("sensor-report.json").read_text())["nominal"]
        n = self.db.execute("SELECT count(*) FROM prediction_errors WHERE model='fusion'").fetchone()[0]
        self.assertEqual(n, report["model"]["fp"] + report["model"]["fn"])
        self.assertEqual(self.db.execute("SELECT sum(frames) FROM sensor_quality").fetchone()[0],
                         sum(map(len, rows.values())))
        self.assertEqual(self.db.execute("PRAGMA user_version").fetchone()[0], 3)

    def test_cache_and_corrupt_receipt(self):
        pipeline.verify(Path("."))
        with patch.object(pipeline, "build", side_effect=AssertionError("unexpected rebuild")):
            pipeline.publish(Path("."))
        with tempfile.TemporaryDirectory() as td:
            stage = Path(td)
            (stage / "manifest.json").write_text('{"version":2}')
            with self.assertRaises(ValueError):
                pipeline.verify(stage)

    def test_publish_recovers_on_file_lock(self):
        replace = pipeline.os.replace

        def build(stage, sources):
            for name in pipeline.OUTPUTS:
                (stage / name).write_bytes(b"new")

        def locked(source, target):
            if source.name == "metrics.json":
                raise PermissionError("locked by reader")
            replace(source, target)

        with tempfile.TemporaryDirectory() as td:
            destination = Path(td)
            (destination / "model.json").write_bytes(b"previous")
            with patch.object(pipeline, "build", build), patch.object(pipeline.os, "replace", locked):
                with self.assertRaises(PermissionError):
                    pipeline.publish(destination, force=True)
            self.assertEqual((destination / "model.json").read_bytes(), b"previous")
            self.assertFalse((destination / "manifest.json").exists())
