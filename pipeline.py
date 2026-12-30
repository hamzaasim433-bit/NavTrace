"""Build a validated snapshot from NavTrace telemetry in the current directory."""
import argparse
import base64
import csv
import gzip
import hashlib
import json
import math
import os
import shutil
import sqlite3
import tempfile
from collections import Counter, defaultdict
from contextlib import closing
from pathlib import Path

import numpy as np

import sensors

RAW = ("events.csv", "disks.csv", "plans.csv", "projection.csv", "lidar.bin")
INPUTS = RAW + ("pipeline.py", "sensors.py", "schema.sql", "template.html")
OUTPUTS = ("model.json", "metrics.json", "sensor-model.json", "sensor-report.json",
           "NavTrace.html", "navtrace.sqlite")
CLEAN = ["range_m", "front_m", "delta", "v", "turn", "arc_m", "straight_m", "first_m"]


def digest(path):
    data = path.read_bytes()
    if path.suffix not in {".bin", ".sqlite"}:
        data = data.replace(b"\r\n", b"\n")
    return hashlib.sha256(data).hexdigest()


def hashes(names, folder=Path(".")):
    return {name: digest(folder / name) for name in names}


def records(name, header):
    with open(name, newline="", encoding="utf-8") as stream:
        reader = csv.reader(stream)
        if next(reader, None) != header.split(","):
            raise ValueError(f"Invalid header in {name}")
        for line, row in enumerate(reader, 2):
            if len(row) != len(header.split(",")):
                raise ValueError(f"{name}:{line} wrong field count")
            yield row


def read_runs():
    runs = defaultdict(list)
    for row in records("events.csv", "run,tick,x,y,yaw,v,w,range_m,front_m,remaining_m,status"):
        run, tick = map(int, row[:2])
        values = list(map(float, row[2:-1]))
        if tick != len(runs[run]) or not all(map(math.isfinite, values)):
            raise ValueError(f"Invalid or missing tick {run}/{tick}")
        if runs[run] and runs[run][-1][-1] != "moving":
            raise ValueError("Events after terminal state")
        x, y, _, _, _, nearest, _, remaining = values
        if abs(math.hypot(7 - x, y) - remaining) > 7e-5 or tick > 500:
            raise ValueError(f"Invalid position or tick at {run}/{tick}")
        status = ("contact" if nearest <= .23 else "arrived" if remaining < .18
                  else "timeout" if tick == 500 else "moving")
        if row[-1] != status:
            raise ValueError(f"Inconsistent outcome at {run}/{tick}")
        runs[run].append([run, tick, *values, status])
    if set(runs) != set(range(100)) | set(range(125, 150)):
        raise ValueError("Unexpected scenario set")
    if any(len(r) < 14 or r[-1][-1] == "moving" for r in runs.values()):
        raise ValueError("Truncated course")
    return runs


def ingest(db, runs, sources):
    db.executescript(Path("schema.sql").read_text())
    for k, rows in sorted(runs.items()):
        db.execute("INSERT INTO runs VALUES(?,?,?)",
                   (k, "train" if k < 100 else "test", rows[-1][-1]))
        db.executemany("INSERT INTO samples VALUES(?,?,?,?,?,?,?,?,?,?)",
                       (r[:-1] for r in rows))
    db.executemany("INSERT INTO projections VALUES(?,?,?,?,?)",
                   records("projection.csv", "run,tick,arc_m,straight_m,first_m"))
    disks, plans = defaultdict(list), defaultdict(list)
    for run, *coords in records("disks.csv", "run,x,y,radius"):
        k = int(run)
        disk = list(map(float, coords))
        if k not in runs or not all(map(math.isfinite, disk)):
            raise ValueError(f"Invalid disk in course {k}")
        db.execute("INSERT INTO obstacles VALUES(?,?,?,?,?)", (k, len(disks[k]), *disk))
        disks[k].append(disk)
    for row in records("plans.csv", "run,tick,start_cost,goal_cost,waypoints"):
        k, tick, start, goal, count = map(int, row)
        if tick != len(plans[k]) * 5:
            raise ValueError(f"Invalid planning cadence in course {k}")
        db.execute("INSERT INTO plans VALUES(?,?,?,?,?)", (k, tick, start, goal, count))
        plans[k].append([start, count])
    for k, rows in runs.items():
        if len(disks[k]) != 15 or len(plans[k]) != (len(rows) + 4) // 5:
            raise ValueError(f"Missing layout or plan for course {k}")
    samples = sum(map(len, runs.values()))
    if db.execute("SELECT count(*) FROM projections").fetchone()[0] != samples:
        raise ValueError("Projection coverage mismatch")
    sizes = [samples, sum(map(len, disks.values())), sum(map(len, plans.values())), samples, samples]
    db.executemany("INSERT INTO sources VALUES(?,?,?)",
                   [(name, sources[name], size) for name, size in zip(RAW, sizes)])
    return disks, plans


def fit(db):
    def block(split):
        sql = f"SELECT {','.join(CLEAN)},label FROM features WHERE split=? ORDER BY run,tick"
        a = np.array(db.execute(sql, (split,)).fetchall())
        return a[:, :-1], a[:, -1]

    x, y = block("train")
    z, t = block("test")
    model = sensors.train(x, y, CLEAN)
    flag = sensors.predict(model, z) >= model["threshold"]
    early = (z[:, 0] >= .85) & (t == 1)
    report = dict(train=len(y), test=len(t), test_positive=int(t.sum()),
                  early_total=int(early.sum()), early_hits=int((early & flag).sum()),
                  model=sensors.metrics(t, flag), persistence=sensors.metrics(t, z[:, 0] < .85))
    return model, report


def store_predictions(db, frames, runs, models):
    for name, (model, report) in models.items():
        db.execute("INSERT INTO models VALUES(?,?,?)",
                   (name, json.dumps(model), json.dumps(report)))
    clean_features = defaultdict(list)
    for run, *features in db.execute(f"SELECT run,{','.join(CLEAN)},label FROM features ORDER BY run,tick"):
        clean_features[run].append(features)
    replay = {}
    for k, rows in sorted(runs.items()):
        mm, x, rate = frames[k]
        clean = np.array(clean_features[k])
        truth = sensors.labels(rows)
        if not np.array_equal(clean[:, -1], truth):
            raise ValueError(f"Label mismatch for course {k}")
        missing = (mm == sensors.MISSING).sum(1)
        db.executemany("INSERT INTO lidar VALUES(?,?,?)",
                       ((k, t, scan.tobytes()) for t, scan in enumerate(mm)))
        db.executemany("INSERT INTO instruments VALUES(?,?,?,?,?,?,?)",
                       ((k, t, x[t, 3], rate[t], x[t, 0], x[t, 5], int(missing[t]))
                        for t in range(len(rows))))
        scores = {}
        for name, design in [("clean", clean[:, :-1]), ("fusion", x[3:-10])]:
            prob = sensors.predict(models[name][0], design)
            db.executemany("INSERT INTO predictions VALUES(?,?,?,?,?)",
                           ((k, t, name, float(p), int(label))
                            for t, (p, label) in enumerate(zip(prob, truth), 3)))
            scores[name] = [None]*3 + np.round(prob, 6).tolist() + [None]*10
        samples = []
        for t, row in enumerate(rows):
            label = int(truth[t - 3]) if 3 <= t < len(rows) - 10 else None
            samples.append([*row[2:9], round(float(x[t, 3]), 4), round(float(rate[t]), 4),
                            int(missing[t]), scores["clean"][t], scores["fusion"][t], label])
        replay[k] = {
            "frames": samples, "status": rows[-1][-1],
            "scans": base64.b64encode(gzip.compress(mm.tobytes(), compresslevel=1, mtime=0)).decode()
        }
    for name, (_, report) in models.items():
        expected = report["model"] if name == "clean" else report["nominal"]["model"]
        counts = db.execute("""SELECT sum(tp),sum(fp),sum(fn),sum(tn) FROM course_scores
                               WHERE split='test' AND model=?""", (name,)).fetchone()
        if counts != tuple(expected[key] for key in ("tp", "fp", "fn", "tn")):
            raise ValueError(f"SQL evaluation mismatch for {name}")
    return replay


def save_json(path, value):
    path.write_text(json.dumps(value, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def build(stage, sources):
    runs = read_runs()
    scans = sensors.read_scans("lidar.bin", runs)
    with closing(sqlite3.connect(":memory:")) as db:
        disks, plans = ingest(db, runs, sources)
        clean, stats = fit(db)
        stats.update(samples=sum(map(len, runs.values())),
                     outcomes=Counter(r[-1][-1] for r in runs.values()),
                     test_outcomes=Counter(r[-1][-1] for k, r in runs.items() if k >= 125))
        model, report, frames = sensors.experiment(runs, scans)
        replay = store_predictions(db, frames, runs, {"clean": (clean, stats), "fusion": (model, report)})
        for k in runs:
            replay[k].update(disks=disks[k], plans=plans[k])
        db.commit()
        if db.execute("PRAGMA foreign_key_check").fetchone() or db.execute("PRAGMA integrity_check").fetchone() != ("ok",):
            raise ValueError("Snapshot integrity check failed")
        with closing(sqlite3.connect(stage / "navtrace.sqlite")) as target:
            db.backup(target)
    for file, obj in zip(OUTPUTS[:4], [clean, stats, model, report]):
        save_json(stage / file, obj)
    snapshot = {"courses": replay, "clean": stats, "sensor": report, "sources": sources}
    template = Path("template.html").read_text(encoding="utf-8")
    if template.count("__SNAPSHOT__") != 1:
        raise ValueError("Expected one replay payload marker")
    html = template.replace("__SNAPSHOT__", json.dumps(snapshot, separators=(",", ":"), allow_nan=False))
    (stage / "NavTrace.html").write_text(html, encoding="utf-8")
    print(f"{stats['samples']:,} scans, {len(runs)} courses, fusion F1 {report['nominal']['model']['f1']:.4f}")


def verify(folder):
    receipt = json.loads((folder / "manifest.json").read_text())
    if receipt["version"] != 3 or receipt["inputs"] != hashes(INPUTS):
        raise ValueError("Inputs or build code changed")
    if receipt["outputs"] != hashes(OUTPUTS, folder):
        raise ValueError("Output checksum mismatch")


def publish(folder, force=False):
    folder.mkdir(parents=True, exist_ok=True)
    if not force:
        try:
            verify(folder)
            print("Verified existing snapshot. No rebuild needed.")
            return
        except (OSError, ValueError, KeyError):
            pass
    with tempfile.TemporaryDirectory(dir=folder) as tmp:
        stage = Path(tmp)
        sources = hashes(INPUTS)
        build(stage, sources)
        if sources != hashes(INPUTS):
            raise RuntimeError("Input changed during build")
        save_json(stage / "manifest.json", dict(version=3, inputs=sources, outputs=hashes(OUTPUTS, stage)))
        # Stage on the same filesystem. Publish the receipt last so a reader can
        # detect an interrupted multi-file update. SQLite is a single replacement.
        replaced = []
        try:
            for name in (*OUTPUTS, "manifest.json"):
                dest = folder / name
                old = stage / (name + ".old")
                if dest.exists():
                    shutil.copyfile(dest, old)
                os.replace(stage / name, dest)
                replaced.append((dest, old))
        except OSError:
            for dest, old in reversed(replaced):
                if old.exists():
                    os.replace(old, dest)
                else:
                    dest.unlink(missing_ok=True)
            raise


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--out", type=Path, default=Path("."))
    flags = cli.add_mutually_exclusive_group()
    flags.add_argument("--force", action="store_true", help="Rebuild even when hashes match")
    flags.add_argument("--verify", action="store_true", help="Check the receipt without writing")
    options = cli.parse_args()
    if options.verify:
        verify(options.out)
        print("All input and output hashes match.")
    else:
        publish(options.out, options.force)
