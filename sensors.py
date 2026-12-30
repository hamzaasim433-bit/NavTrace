"""Offline LiDAR experiments. Only the label builder reads future frames."""
from dataclasses import asdict, dataclass
from pathlib import Path
import json

import numpy as np

BEAMS = 180
MISSING = 65535
NO_RETURN = 4000
ANGLES = np.deg2rad(np.arange(-180, 180, 2))
RECORD = np.dtype([("run", "<u2"), ("tick", "<u2"), ("mm", "<u2", BEAMS)])
FEATURES = [
    "range_m", "forward_m", "change_300ms", "speed_mps", "abs_gyro_rps",
    "arc_m", "straight_m", "first_m", "arc_500ms", "closing_m", "missing_fraction"
]


@dataclass(frozen=True)
class Noise:
    drop_rate: float
    range_std_m: float
    speed_std_mps: float
    gyro_std_rps: float
    blind_beams: int


PROFILES = {
    "nominal": Noise(.06, .015, .02, .03, 0),
    "degraded": Noise(.22, .05, .06, .09, 18),
}


def read_scans(path, runs):
    with Path(path).open("rb") as stream:
        if stream.read(4) != b"NTS1":
            raise ValueError("Expected NTS1 scan header")
        body = stream.read()
    if len(body) != sum(map(len, runs.values())) * RECORD.itemsize:
        raise ValueError("Scan length does not match events")
    raw = np.frombuffer(body, dtype=RECORD)
    offset = 0
    result = {}
    for run, rows in sorted(runs.items()):
        block = raw[offset:offset + len(rows)]
        offset += len(rows)
        if not np.all(block["run"] == run) or not np.array_equal(block["tick"], np.arange(len(rows))):
            raise ValueError(f"Out-of-order scan at run {run}")
        mm = block["mm"]
        if np.any(mm > NO_RETURN) or np.any(mm == 0):
            raise ValueError(f"Range outside sensor contract in run {run}")
        # Maximum rounding error is 0.5 mm plus the CSV precision.
        near = np.array([[r[7], r[8]] for r in rows])
        minima = np.column_stack([mm.min(1), mm[:, 78:103].min(1)])
        if np.max(np.abs(minima - near * 1000)) > .51:
            raise ValueError(f"Scan and telemetry disagree in run {run}")
        result[run] = mm
    return result


def observe(run, mm, controls, profile):
    """Noise streams are independent by course and instrument."""
    config = PROFILES[profile]
    seeds = np.random.SeedSequence([4721, run]).spawn(4)
    lidar, drop, wheel, gyro = map(np.random.default_rng, seeds)
    noisy = mm.astype(float) + lidar.normal(0, 1000 * config.range_std_m, mm.shape)
    observed = np.where(mm == NO_RETURN, NO_RETURN, np.clip(np.rint(noisy), 1, 3999)).astype("<u2")
    observed[drop.random(mm.shape) < config.drop_rate] = MISSING
    if config.blind_beams:
        # One contiguous blind sector for a second in each four-second cycle.
        first = (run * 47) % BEAMS
        columns = (first + np.arange(config.blind_beams)) % BEAMS
        observed[np.ix_(np.arange(len(mm)) % 40 < 10, columns)] = MISSING
    v = controls[:, 0] + wheel.normal(0, config.speed_std_mps, len(mm))
    w = controls[:, 1] + gyro.normal(0, config.gyro_std_rps, len(mm))
    return observed, np.clip(v, 0, 1.2), np.clip(w, -2, 2)


def extract(mm, v, w):
    """Causal features in sensor coordinates. Missing rays never create hits."""
    distance = np.minimum(mm, NO_RETURN) / 1000.
    nearest = distance.min(1)
    change = np.zeros(len(v))
    change[3:] = nearest[3:] - nearest[:-3]
    # Work on valid hits only, with range-capped minima per frame.
    row, col = np.nonzero(mm < NO_RETURN)
    x = distance[row, col] * np.cos(ANGLES[col])
    y = distance[row, col] * np.sin(ANGLES[col])
    px = np.zeros(len(v))
    py = np.zeros(len(v))
    arc = np.full(len(v), 16.)
    straight = arc.copy()
    for j in range(10):
        px += .1 * v * np.cos(.1 * j * w)
        py += .1 * v * np.sin(.1 * j * w)
        np.minimum.at(arc, row, (x - px[row])**2 + (y - py[row])**2)
        np.minimum.at(straight, row, (x - .1 * (j + 1) * v[row])**2 + y*y)
        if j == 0:
            first = np.sqrt(arc)
        if j == 4:
            mid = np.sqrt(arc)
    return np.column_stack([
        nearest, distance[:, 78:103].min(1), change, v, np.abs(w),
        np.sqrt(arc), np.sqrt(straight), first, mid, nearest - np.sqrt(arc),
        (mm == MISSING).mean(1)
    ])


def train(x, y, features, penalty=.1):
    """Standardized logistic regression with an unpenalized intercept."""
    mean = x.mean(0)
    scale = np.maximum(x.std(0), 1e-8)
    design = np.column_stack([np.ones(len(x)), (x - mean) / scale])
    w = np.zeros(design.shape[1])
    reg = np.diag([0.] + [penalty] * x.shape[1])
    for _ in range(40):
        prob = sigmoid(design @ w)
        hessian = design.T @ ((prob * (1 - prob))[:, None] * design) + reg
        step = np.linalg.solve(hessian, design.T @ (prob - y) + reg @ w)
        w -= step
        if np.linalg.norm(step) < 1e-7:
            break
    else:
        raise ArithmeticError("Logistic regression did not converge")
    return dict(features=features, mean=mean.tolist(), std=scale.tolist(),
                intercept_and_weights=w.tolist(), threshold=.5, penalty=penalty)


def sigmoid(logit):
    return 1 / (1 + np.exp(-np.clip(logit, -40, 40)))


def predict(model, x):
    w = np.array(model["intercept_and_weights"])
    return sigmoid(((x - model["mean"]) / model["std"]) @ w[1:] + w[0])


def metrics(y, flag):
    y = np.asarray(y, bool)
    tp = int((flag & y).sum())
    fp = int((flag & ~y).sum())
    fn = int((~flag & y).sum())
    tn = len(y) - tp - fp - fn
    return dict(tp=tp, fp=fp, fn=fn, tn=tn, precision=tp/max(1,tp+fp),
                recall=tp/max(1,tp+fn), f1=2*tp/max(1,2*tp+fp+fn))


def labels(rows):
    ranges = np.array([r[7] for r in rows])
    return np.lib.stride_tricks.sliding_window_view(ranges[4:], 10).min(1) < .85


def measure(runs, scans, profile):
    frames = {}
    for run, rows in sorted(runs.items()):
        controls = np.array([r[5:7] for r in rows])
        mm, speed, yaw_rate = observe(run, scans[run], controls, profile)
        frames[run] = (mm, extract(mm, speed, yaw_rate), yaw_rate)
    return frames


def matrix(frames, runs, ids):
    return (np.concatenate([frames[k][1][3:-10] for k in ids]),
            np.concatenate([labels(runs[k]) for k in ids]))


def evaluate(model, frames, runs, ids):
    x, y = matrix(frames, runs, ids)
    prob = predict(model, x)
    flags = prob >= model["threshold"]
    # Sample whole runs, preserving correlation within overlapping windows.
    counts = []
    offset = 0
    for k in ids:
        sl = slice(offset, offset + len(runs[k]) - 13)
        m = metrics(y[sl], flags[sl])
        counts.append([m["tp"], m["fp"], m["fn"]])
        offset = sl.stop
    sample = np.random.default_rng(21).integers(len(ids), size=(1000, len(ids)))
    tp, fp, fn = np.array(counts)[sample].sum(1).T
    bounds = np.percentile(2*tp / np.maximum(1, 2*tp+fp+fn), [2.5, 97.5])
    return dict(examples=len(y), courses=len(ids), model=metrics(y, flags),
                current_range=metrics(y, x[:, 0] < .85), projected_arc=metrics(y, x[:, 5] < .85),
                brier=float(np.mean((prob - y)**2)), f1_interval=bounds.tolist(),
                missing_fraction=float(x[:, -1].mean()))


def experiment(runs, scans):
    train_ids = sorted(k for k in runs if k < 100)
    test_ids = sorted(k for k in runs if k >= 125)
    nominal = measure(runs, scans, "nominal")
    x, y = matrix(nominal, runs, train_ids)
    model = train(x, y, FEATURES, penalty=1.)
    report = {"training_examples": len(y), "profiles": {k: asdict(v) for k,v in PROFILES.items()}}
    report["nominal"] = evaluate(model, nominal, runs, test_ids)
    test = {k: runs[k] for k in test_ids}
    report["degraded"] = evaluate(model, measure(test, scans, "degraded"), test, test_ids)
    return model, report, nominal


if __name__ == "__main__":
    import argparse
    import csv
    from collections import defaultdict

    parser = argparse.ArgumentParser(description="Score fixed sensor weights on the 50 stress layouts")
    parser.add_argument("folder", type=Path)
    args = parser.parse_args()
    runs = defaultdict(list)
    with (args.folder / "events.csv").open() as stream:
        for k, tick, *vals, status in list(csv.reader(stream))[1:]:
            if int(tick) != len(runs[int(k)]):
                raise ValueError("Non-contiguous stress data")
            runs[int(k)].append([int(k),int(tick),*map(float,vals),status])
    if set(runs) != set(range(150,200)):
        raise ValueError("Expected stress IDs 150-199")
    model = json.loads(Path("sensor-model.json").read_text())
    scans = read_scans(args.folder / "lidar.bin", runs)
    print(json.dumps({p: evaluate(model, measure(runs, scans, p), runs, sorted(runs))
                      for p in PROFILES}, indent=2))
