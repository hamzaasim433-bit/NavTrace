# From LiDAR scans to a forecast

The operational boundary is the telemetry log. The C++ controller has no Python, database or learned-model dependency. A training failure cannot change a velocity command. Replaying an old course uses its recorded decisions.

```mermaid
flowchart TD
  Scan["180 ranges at 10 Hz"] --> Map["Cost map and A* at 2 Hz"]
  Map --> Follow["Pure pursuit at 10 Hz"]
  Follow --> Motion["Advance pose by 0.1 s"]
  Motion --> Scan
  Scan --> Binary["lidar.bin"]
  Follow --> CSV["Events and projections"]
  Map --> CSV
  Binary --> Check["Check tick order, coverage and ranges"]
  CSV --> Check
  Check --> Clean["Clean labels and baseline"]
  Check --> Noise["Noisy beams, wheel speed and yaw rate"]
  Noise --> Model["Sensor model"]
  Clean --> Model
  Model --> Warehouse["SQLite snapshot"]
  Clean --> Warehouse
  Warehouse --> SQL["Quality and error analysis"]
  Model --> HTML["Offline replay"]
```

## Inputs and units

One run is one static layout. The simulator uses a Mersenne Twister seeded with 1300 + run ID. Ticks start at zero. Positions are metres, orientations radians, speeds m/s and yaw rates rad/s. There are no geographic coordinates. Both grids use a local Cartesian frame. Each course starts at (-7, 0) and ends within 0.18 m of (7, 0), at sampled contact, or after 50 seconds.

| Input | Grain | Checks |
|---|---|---|
| events.csv | run, tick | Complete course set, consecutive ticks, finite values, distance and terminal state |
| plans.csv | run, tick divisible by five | Monotonic cadence, start and goal costs, nonnegative path size |
| disks.csv | run, obstacle by input order | 15 finite circles per course with positive radii |
| projection.csv | run, tick | Exactly one bounded projection per existing sample |
| lidar.bin | run, tick | File magic, length, ordered keys, range limits and agreement with the logged minima |

**Binary contract.** Four ASCII bytes `NTS1`, followed by 364-byte records. Each record contains the run, tick and 180 ranges as unsigned little-endian 16-bit integers. The first beam points at -180° and the increment is +2°. Beam 90 points forward. Ranges are rounded to millimetres. Value 4000 is the range cap. Only the derived noisy stream uses 65535 for missing returns. Front-sector indices 78–102 cover ±24°. A 0.51 mm tolerance allows for both quantization and CSV precision.

```python
import sqlite3
import numpy as np

with sqlite3.connect("file:navtrace.sqlite?mode=ro", uri=True) as db:
    blob, = db.execute(
        "SELECT observed_mm FROM lidar WHERE run=? AND tick=?", (131, 66)
    ).fetchone()
    scan = np.frombuffer(blob, dtype="<u2")
    print(len(scan), (scan == 65535).sum())  # 180 beams, 17 missing
```

## Data model

Each database is one snapshot. Keys are scoped to that snapshot. Do not concatenate snapshots without including a snapshot identifier. The clean stream and the noisy stream share a clock. There is no nearest-time join that could accidentally pick a future observation.

| Relation | Primary key | Why it exists |
|---|---|---|
| runs | run | Split ownership and terminal outcome |
| samples, projections | run, tick | Motion and clean geometric features |
| obstacles | run, obstacle | Scene geometry for clearance checks |
| plans | run, tick | Replanning evidence, including empty routes |
| lidar | run, tick | Nominal noisy scan as a 360-byte BLOB |
| instruments | run, tick | Numeric channels and sensor quality metrics |
| models | name | Parameters, feature ordering and evaluation report |
| predictions | model, run, tick | Probability and binary label, only with full history and horizon |
| sources | name | Input SHA-256 and record counts |

**Why store scans separately?** Exploding this benchmark would produce 4,522,680 beam rows. Most queries need one value per tick. Keeping the payload on its own keyed table avoids scanning millions of beam rows to compute loss rates. Beam-level queries require decoding the BLOB. The raw input retains the entire clean scan.

**Views.** `features` computes lag and future labels within each run. `summary` aggregates motion. `sensor_quality` reports loss and deviations from reference channels. `course_scores` stores no duplicate totals, computing confusion counts from scored frames. `prediction_errors` selects held-out mistakes. See [analysis.sql](analysis.sql) for reconciliation and point-in-time joins.

## Training boundary

- Train on IDs 0–99. IDs 100–124 were used in exploratory work and are excluded. Test on 125–149. Score 150–199 separately without fitting. Both models use the same split.
- For tick t, use range history through t, the current scan and the current simulated motion channels. Use the clean minimum from t+1 through t+10 for supervision. Three initial and ten final ticks per run lack full context, leaving 23,501 eligible windows across the 125 runs.
- Reference labels use exact logged range values at CSV precision. Both noise conditions preserve the labels. The SQL window and NumPy sliding-window implementations must agree before publication.
- The clean model uses eight reference features. The sensor model uses 11 features, including range change, forward minimum, wheel speed, absolute yaw rate, projected distances, closing distance and missing fraction. Forward projection holds the measured command constant against current returns for ten steps. A changing command can invalidate that approximation.
- The sensor model is logistic regression with training-only standardization and an L2 penalty of 1 on non-intercept weights. Both models classify at 0.5. Scores are uncalibrated model probabilities. Reported F1 intervals resample whole runs. They cannot measure performance in an unfamiliar physical environment.

### Simulated instrument faults

| Parameter | Nominal | Degraded |
|---|---:|---:|
| Independent beam loss | 6% | 22% |
| Gaussian range noise, σ | 15 mm | 50 mm |
| Gaussian wheel-speed noise, σ | 0.02 m/s | 0.06 m/s |
| Gaussian gyro noise, σ | 0.03 rad/s | 0.09 rad/s |
| Blind sector | None | 18 adjacent beams for 10 of every 40 ticks |

The nominal model is frozen before degraded evaluation. The speed and yaw measurements are noisy proxies around the commands, not independent physical sensor samples. Per-run random streams are deterministic. Missing beams never create a projected hit. A missing beam remains distinct from a valid no-return. A fully missing scan gives a capped minimum and 100% loss. This model is unsuitable for safety decisions under sensor failure.

## Publishing and recovery

Run `python pipeline.py --out build` for a separate snapshot, then `python pipeline.py --out build --verify`. Use `--force` to retrain. The input receipt includes raw files, schema, pipeline, sensor code and HTML template. Text hashes normalize CRLF to LF. Binary hashes use exact bytes. The receipt identifies content, not a signature or a dependency lock.

1. If the input and output fingerprints match, skip training. Any changed input triggers a full rebuild because the model depends on all training courses.
2. Build in memory, check keys, counts, labels and model metrics, then validate SQLite integrity and write to a fresh directory on the destination filesystem.
3. Recheck inputs. Replace files individually and publish the manifest last. On a file error, restore already replaced files from temporary copies.
4. Use a single writer per destination. The database replacement is atomic. The entire group of files is not atomic across a power loss. Verify the receipt before consuming a snapshot. After an interrupted update, rebuild from raw inputs. Never repair a missing scan by relabelling the next tick.

This is deliberately a local batch design. The simulator does not stream to a cloud service. For multi-vehicle ingestion, the first necessary changes would be a device and session key, capture timestamps, a clock-skew policy and partitioned storage. None are needed for the fixed-clock benchmark.

## Runtime

Windows x64, Visual Studio 2026 Build Tools, C++17 with /O2, same 125 courses, three sequential process timings per version using PowerShell Measure-Command. The old executable ran first. Neither build used fast math.

| Build | Run 1 | Run 2 | Run 3 | Median |
|---|---:|---:|---:|---:|
| Earlier simulator | 13.078 s | 13.151 s | 11.294 s | 13.078 s |
| Cached inflation and scan logging | 7.248 s | 6.855 s | 7.109 s | 7.109 s |

The measured reduction was 45.6%. Timing includes writing the simulator logs. Python snapshot generation and the browser are separate workloads. The scan file adds about 9.15 MB. The replay keeps compressed nominal scans by course and inflates only the selected one. Background tabs pause playback. The visual path interpolates between poses, while displayed readings remain at their actual sampling cadence.

The map cache is keyed by grid size, spacing and radius. The C++ tests compare its cells against a direct distance calculation and check A* against Dijkstra on 500 binary layouts. The Python suite checks trajectory integration, segment clearance, binary corruption, deterministic noise, causal feature extraction, score reconciliation, manifest validation and publication rollback.
