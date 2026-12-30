# NavTrace | LiDAR navigation and proximity forecasting

Independent, AI-assisted portfolio project inspired by the [WATonomous ASD admissions brief](https://wiki.watonomous.ca/admission_assignments/asd_admission_assignment/). The standalone benchmark runs a differential-drive simulation with synthetic LiDAR. The ROS 2 adapters also passed one short closed-loop trial in the WATonomous Gazebo world. This is an independent test, with no claim of team membership or admission.

[![Benchmark and ROS 2](https://github.com/hamzaasim433-bit/NavTrace/actions/workflows/validate.yml/badge.svg)](https://github.com/hamzaasim433-bit/NavTrace/actions/workflows/validate.yml)
[![Gazebo](https://github.com/hamzaasim433-bit/NavTrace/actions/workflows/gazebo.yml/badge.svg)](https://github.com/hamzaasim433-bit/NavTrace/actions/workflows/gazebo.yml)

**[Gazebo camera and trajectory](evidence/Gazebo.mp4)** · **[Recorded positions](evidence/positions.csv)** · **[Download interactive replay](https://github.com/hamzaasim433-bit/NavTrace/raw/refs/heads/main/NavTrace.html)**

[Watch course 86](NavTrace-Demo.mp4) or download NavTrace.html and open it locally. The replay shows recorded motion. The dashed line shows the remaining trace to the viewer only. The MP4 is a silent rendering of the recorded synthetic trajectory with short opening and closing holds.

## Results

| Evaluation | Original benchmark | Additional validation |
|---|---:|---:|
| Goals reached | 125/125 | 50/50 |
| Minimum estimated footprint gap | 0.219 m | 0.283 m |
| Forecast examples evaluated | 4,758 | 9,339 |
| Precision | 96.15% | 94.31% |
| Recall | 92.11% | 91.47% |
| F1 | 0.941 | 0.929 |
| False positives / false negatives | 36 / 77 | 88 / 136 |

These are measurements on fixed layouts with ideal sensors, static disks, perfect localization and simplified motion. There is no guarantee on new courses or hardware. Original navigation includes the 100 development layouts. The original ML column uses only IDs 125-149. Those layouts were seen during earlier evaluation. IDs 150-199 provide a separate check after the design was chosen. All layouts use the same distribution.

## Reproduce

Use a fresh working copy. The commands regenerate outputs. Requires Python 3.10+, NumPy and C++17 with assertions enabled.

```sh
python3 -m pip install numpy
c++ -std=c++17 -O2 test_nav.cpp -o test_nav
./test_nav
c++ -std=c++17 -O2 simulate.cpp -o simulate
./simulate
python3 pipeline.py
python3 -m unittest -v
mkdir -p stress
(cd stress && ../simulate --stress)
python3 stress.py stress
python3 check_replay.py
```

Open replay_check.html to run the interactive checks. Use an empty directory for the stress run to keep its CSV files separate. On Windows use the Visual Studio Native Tools prompt, compile with `cl /std:c++17 /O2 /EHsc simulate.cpp`, and similarly for test_nav.cpp. Use python in place of python3. To render the reference MP4 on Windows, compile demo.cpp with the same flags, then run demo.exe with the original benchmark logs. Its labels and expected trajectory length are specific to this release. Floating point differences may change routes on other platforms.

## Why the controller changed

Course 86 previously stalled at 16.5 seconds when the robot's cell cost reached 66 against a blocking threshold of 55. The previous benchmark reached 124 goals. The revised follower reduces forward speed to one quarter when the nearest return is under 0.65 m and heading error exceeds 0.25 rad. It retains the turn command so the robot can align in less space. The blocking threshold is unchanged. Course 86 now finishes in 22.3 seconds. No recovery manoeuvre is implemented if a future run actually becomes blocked.

## Data and prediction

- The simulator runs at 10 Hz with 180 rays capped at 4 m. It replans at 2 Hz. A 5 cm robot grid feeds a 10 cm world grid. A* considers eight directions and forbids cutting blocked corners. The pure pursuit follower uses 0.48 m lookahead and a 0.18 m arrival tolerance. A 50 s deadline ends stalled runs.
- The original suite emits 25,126 samples and 5,072 plans. SQL keys use run and tick. The pipeline joins each sample to three projections from its current scan. The target is any return below 0.85 m during the next ten ticks. Frames overlap and include ongoing proximity. This is an offline predictor with no steering authority.
- The eight inputs are nearest and forward range, three-tick range change, speed, absolute turn rate and three geometric estimates. The projections extrapolate the current command over an arc, a straight trajectory and the first step, comparing each with current scan points. They use no future poses, commands or disk coordinates.
- L2-regularized logistic regression fits 18,743 examples on IDs 0-99. Feature scaling uses only training rows. The 0.5 decision threshold yielded 899 true positives and 3,746 true negatives on the original test set. The current-range rule scored 0.700 F1. Among 430 positive frames that began outside the threshold, the model detected 382. These are frames, not distinct events.
- The eight Python checks include independent label and metric calculations, a swept circle check on recorded segments, motion consistency and data integrity. A C++ Dijkstra oracle checks 500 binary grids. See verification.txt, navigation-check.txt, metrics.json and stress.json.

## ROS 2 and Gazebo verification

[Linux validation](https://github.com/hamzaasim433-bit/NavTrace/actions/runs/52723259240) reproduced the benchmark, compiled four ROS 2 Humble packages and verified message flow, forward motion and stopping on stale input.

[Gazebo trial](https://github.com/hamzaasim433-bit/NavTrace/actions/runs/52723259077) used the [pinned upstream world and odometry](https://github.com/WATonomous/wato_asd_training/tree/3faa008f659ba0bc32ef223eeed6343c7b3c4628) in headless Fortress. The robot started 0.922 m from the target at (-4.0, 0.6) m in sim_world. Its LiDAR position finished 0.155 m from the target with five consecutive zero velocity commands. The camera panel and position trace come from that run. The short video samples camera frames at odometry updates, plays at 10 fps and holds the opening and closing frames. It is not a real-time screen recording.

The trial tests one short goal approach. It does not establish obstacle avoidance across the Gazebo world, performance on physical hardware or formal acceptance of an admissions submission. The 175 courses above use a separate custom simulator.

To reproduce the headless trial, run the Gazebo integration workflow manually. It builds the four navigation nodes and upstream odometry, bridges live topics and saves camera footage, logs and a position CSV. The recorded trajectory uses the upstream LiDAR frame as its reference point.

## Running the starter locally

Use a clean Linux or WSL environment with Docker as described in the official guide. The staging script reads a clean [starter checkout](https://github.com/WATonomous/wato_asd_training), copies it without Git history into a new sibling directory, and installs the four adapters, shared headers and build dependencies there. Run from the extracted NavTrace directory.

```sh
git clone https://github.com/WATonomous/wato_asd_training.git ../asd-base
python3 stage.py ../asd-base ../asd-navtrace
cd ../asd-navtrace
./watod build
./watod up
```

- Load the starter Foxglove layout. Check /lidar and /odom/filtered first. Verify that the LiDAR is centered and aligned with the base and that the goal frame matches the odometry frame. The adapters assume a planar, co-located scanner and latest odometry. Add a timestamped transform if those assumptions fail. Verify robot radius and tune inflation for the actual simulator.
- Inspect /costmap → /map → /path → /cmd_vel. The adapters use a 10 m scan cap and a 100.1 m square world centered on zero. Publish a PointStamped on /goal_point in the odometry frame. Mismatched goal frames produce an empty path. Test an unobstructed goal, a detour, a replacement goal and an unreachable point. Check for zero Twist at arrival and when odometry or paths go stale.
- The guide mentions both 1.5 m and 5 m updates. The adapter defaults to 1.5 m with a 0.5 s refresh so a stationary robot can perceive changes. This differs from strict distance-only updates. The simulator benchmark uses fixed 0.5 s updates.
- The headless test used the upstream world directly. The complete watod and Foxglove workflow remains untested. For a submission, verify the full launch, demonstrate a detour, credit collaborators and follow the current assignment instructions.
