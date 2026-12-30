# NavTrace

NavTrace turns simulated robot telemetry into a dataset you can query, replay and use to train a one-second proximity forecast. The same course and tick identify a row in SQLite, a scan in the binary log and a frame in the replay.

[![Linux benchmark and ROS 2](https://github.com/hamzaasim433-bit/NavTrace/actions/workflows/validate.yml/badge.svg)](https://github.com/hamzaasim433-bit/NavTrace/actions/workflows/validate.yml)
[![Gazebo integration](https://github.com/hamzaasim433-bit/NavTrace/actions/workflows/gazebo.yml/badge.svg)](https://github.com/hamzaasim433-bit/NavTrace/actions/workflows/gazebo.yml)

**[Download the offline replay](https://github.com/hamzaasim433-bit/NavTrace/raw/refs/heads/main/NavTrace.html)** · [SQL examples](analysis.sql) · [Data contracts](ARCHITECTURE.md) · [Gazebo footage](evidence/Gazebo.mp4)

[![Recorded course 86 with noisy LiDAR returns and synchronized model scores](replay.png)](https://github.com/hamzaasim433-bit/NavTrace/raw/refs/heads/main/NavTrace.html)

Open the downloaded HTML in a current browser. Start with **Model evaluation → Missed detection**. Step through the next second to see what the robot actually encountered. **Export CSV** saves the selected trajectory. The replay interpolates motion between 10 Hz samples and displays each scan at the pose where it was taken.

## A miss worth investigating

On course 131, tick 66, the sensor model gave a close pass a probability of just 1.3%. The scan lost 17 beams. The projected arc came within 0.852 m of a return, just outside the 0.85 m threshold. One second later, the measured range was 0.837 m. This example shows how a few centimetres and a hard time cutoff can change a label. It does not establish that lost beams caused the miss.

```sql
SELECT s.tick, s.range_m, i.dropped, round(i.projected_m, 3) AS arc_m,
       round(p.probability, 3) AS forecast, p.label
FROM samples s JOIN instruments i USING (run, tick)
JOIN predictions p USING (run, tick)
WHERE s.run = 131 AND s.tick BETWEEN 66 AND 76 AND p.model = 'fusion'
ORDER BY s.tick;
```

## What changes when the sensors get worse?

The model combines LiDAR returns with simulated wheel speed and yaw rate. It predicts whether **any of the next ten clean ranges will be below 0.85 m** from the sensor centre. The target includes ongoing close passes. The controller uses clean simulation inputs throughout. Forecasts never steer the robot.

| Evaluation | Range rule F1 | Projected arc F1 | Model F1 | Precision | Recall |
|---|---:|---:|---:|---:|---:|
| 25 test layouts, nominal | 0.716 | 0.912 | **0.942** | 96.9% | 91.6% |
| Same layouts, degraded | 0.722 | 0.793 | **0.914** | 88.6% | 94.4% |
| 50 stress layouts, nominal | 0.701 | 0.883 | **0.937** | 94.9% | 92.6% |
| Same stress layouts, degraded | 0.693 | 0.759 | **0.901** | 85.6% | 95.2% |

On the nominal test split, the model produced 29 false alarms and 82 misses. The arc rule produced 162 false alarms and 22 misses. If missing a close pass costs more than frequent alerts, the arc rule deserves consideration. Under heavier noise the model raised 119 false alarms. These are overlapping frames, not independent incidents.

The model trained on 18,743 windows from 100 courses. Test and stress IDs were excluded from fitting, though these layouts were used to evaluate earlier releases. Both sets come from the same generator. [Training and test metrics](sensor-report.json) and [stress metrics](sensor-stress.json) include confusion counts, Brier scores and 95% F1 intervals from resampling entire courses. [Clean-input results](metrics.json) are separate.

## Reproduce the pipeline

Requires Python 3.11 or later, NumPy and a C++17 compiler for simulation. The checked-in snapshot supports offline review without a compiler. Use a working copy since a full rebuild replaces generated files.

```sh
python3 -m venv .venv
. .venv/bin/activate
python -m pip install numpy
python pipeline.py --verify
python -m unittest -v
python check_replay.py
```

Open the generated `replay_check.html` for a browser self-test. If you have the SQLite CLI, run `sqlite3 -header -column navtrace.sqlite < analysis.sql` from a shell with input redirection.

### Regenerate from geometry

```sh
c++ -O2 -std=c++17 test_nav.cpp -o test_nav
./test_nav
c++ -O2 -std=c++17 simulate.cpp -o simulate
./simulate
python pipeline.py --force
python -m unittest -v
mkdir -p stress
(cd stress && ../simulate --stress)
python stress.py stress
python sensors.py stress
```

Use a separate directory for the 50 stress layouts. Both scorers load frozen weights. On Windows, compile in the Visual Studio x64 Native Tools prompt with `cl /std:c++17 /O2 /EHsc simulate.cpp` and the same flags for `test_nav.cpp`. Use the resulting .exe files. The reference used MSVC, Python 3.15 and NumPy 2.5.5. Floating-point results can vary across builds.

## Navigation and runtime

The 2D simulator casts 180 rays at 2° intervals, capped at 4 m. A 5 cm local grid contributes to a 10 cm global map. A* replans twice a second. The pure pursuit controller updates at 10 Hz and slows on sharp turns near obstacles. [Course 86](NavTrace-Demo.mp4) once stalled when its own map cell exceeded the blocking threshold. Slowing the approach kept the start cell open without relaxing that threshold.

All 125 benchmark layouts and 50 additional layouts reached their goals. Minimum swept footprint gaps were 0.219 m and 0.283 m respectively. These checks cover static circular obstacles, perfect pose estimates and simplified motion. There is no blocked-start recovery policy.

For v3, the cost map reuses an inflation kernel instead of computing the same distances around every hit. Three local Windows runs of the 125-course simulator took a median 7.11 s versus 13.08 s before the change, including scan logging in v3. Four CSV outputs matched the prior version. These are simulator timings on one machine, excluding Python training and dashboard generation. See the [measurement notes](ARCHITECTURE.md#runtime).

## ROS 2 and Gazebo

The [Linux workflow](.github/workflows/validate.yml) builds four ROS 2 Humble packages and checks message flow, forward movement and stale-input stopping. The [headless integration workflow](.github/workflows/gazebo.yml) runs the [pinned WATonomous world](https://github.com/WATonomous/wato_asd_training/tree/3faa008f659ba0bc32ef223eeed6343c7b3c4628) in Gazebo Fortress.

The [recorded trial](https://github.com/hamzaasim433-bit/NavTrace/actions/runs/52723259077) started 0.922 m from the goal at (-4.0, 0.6) m and ended 0.155 m away with five consecutive zero velocity commands. [Position log](evidence/positions.csv) · [Camera and route](evidence/Gazebo.mp4). The video holds the first and last frames. This single short approach does not validate obstacle avoidance in Gazebo. The 175-course result is from the custom simulator.

For a local run, follow the [ASD setup guide](https://wiki.watonomous.ca/admission_assignments/asd_admission_assignment/), then run the following from this repository.

```sh
git clone https://github.com/WATonomous/wato_asd_training.git ../asd-base
git -C ../asd-base checkout 3faa008f659ba0bc32ef223eeed6343c7b3c4628
python3 stage.py ../asd-base ../asd-navtrace
cd ../asd-navtrace
./watod build
./watod up
```

Use the upstream Foxglove layout. Check `/lidar` and `/odom/filtered` first. Send a PointStamped on `/goal_point` in the odometry frame. Check `/costmap`, `/map`, `/path` and `/cmd_vel`. The adapters assume odometry tracks the LiDAR frame. They cap scans at 10 m and refresh the map on movement or after 0.5 s. The complete local watod and Foxglove sequence remains unverified.

Independent, AI-assisted engineering project based on the WATonomous ASD admissions brief. No physical robot or team deployment is claimed.
