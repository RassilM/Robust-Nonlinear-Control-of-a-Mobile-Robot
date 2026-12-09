# tb3_robust_control

ROS 2 Jazzy package to simulate robust nonlinear **trajectory tracking** of a **TurtleBot3 Burger** in a
furnished bedroom (free 2 m × 2 m robot area) in Gazebo, inject **noise and disturbances**, and measure the
tracking performance; the same controllers run on the [real robot](#real-robot).

```
 trajectory ──► controller_node ──/cmd_vel_nominal──► disturbance_node ──/cmd_vel──────────► Gazebo
               (inh_smc | fbsmc |                     actuator: gain, bias, sine, step,         (DiffDrive,
                kanayama)                             noise, delay, lag                          TurtleBot3)
                     ▲                                wind gust ──/world/rnc_world/wrench──────►   │
                     └──────/odom_measured──────────  sensor: noise, bias, drift  ◄─/ground_truth/odom
                                                                                   or /odom ───────┘
```

## Installation

```bash
# Requirements: Ubuntu 24.04 + ROS 2 Jazzy desktop (not Humble, not Gazebo Classic)
sudo apt install python3-colcon-common-extensions python3-rosdep ros-jazzy-turtlebot3-gazebo
source /opt/ros/jazzy/setup.bash

# Clone the repository inside a colcon workspace (path without spaces)
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/RassilM/Robust-Nonlinear-Control-of-a-Mobile-Robot.git

# Dependencies (run `sudo rosdep init` once per machine if rosdep was never initialized)
cd ~/ros2_ws
rosdep update && rosdep install --from-paths src --ignore-src -y

# Build and check
colcon build --packages-select tb3_robust_control --symlink-install
source install/setup.bash
ros2 pkg executables tb3_robust_control
```

If the repository already lives elsewhere (for instance in a path with spaces), link **its actual path** instead
of cloning it again: `ln -s "<repository path>/src/tb3_robust_control" ~/ros2_ws/src/`. A link to a path that
does not exist on the machine makes colcon report `ignoring unknown package 'tb3_robust_control'`.

## Quick start

```bash
ros2 launch tb3_robust_control simulation.launch.py
```

This opens Gazebo (furnished bedroom, camera placed above the robot area) and RViz (angled view), and the robot
tracks a figure-eight with the controller of Rehman et al. (2025) for 180 s. In RViz:
**yellow** = 2 m × 2 m robot area, **green** = reference path, **blue** = true path, **orange** = measured path
(what the controller sees), green arrow = current reference pose.

At the end, the metrics are printed and the run is saved in `~/rnc_results/` (CSV + JSON):

```bash
ros2 run tb3_robust_control plot_results --latest
```

Add `plot:=true` to the launch to open the curves automatically when tracking finishes and save a PNG
beside the CSV. The plot window remains available with `auto_shutdown:=true`.
The report contains reference/true/measured XY paths, x/y/heading errors, position-error norm,
separate linear/angular command plots (reference, nominal, applied), commanded world-frame Fx/Fy,
and the metrics. Applied velocities are commands sent to Gazebo, not measured body velocities.
Use `--save report.png --no-show` to export without a window, or pass CSV files to compare runs.
`--latest` recursively searches `~/rnc_results/`, ignores summary tables, and accepts `--log-dir`.

### Launch arguments

| Argument | Default | Values |
|---|---|---|
| `controller` | `inh_smc` | `inh_smc` (Rehman et al. 2025, paper gains), `inh_smc_tuned` (same law, fast return after a disturbance), `fbsmc` (classical flatness-based SMC), `kanayama` (baseline) |
| `trajectory` | `figure8` | `figure8`, `circle`, `lissajous` (centered on the robot area, see below) |
| `world` | `room` | `room` (furnished bedroom), `empty` (floor grid only) or a path to an SDF world named `rnc_world` |
| `scenario` | `nominal` | a file of `config/scenarios/` (without `.yaml`) or a path to your own YAML |
| `duration` | `180.0` | tracking duration [s] |
| `feedback` | `ground_truth` | pose used by the controller: `ground_truth` (motion-capture-like), `odom` (wheel odometry) or `lidar` (LiDAR scan matching, as on the real robot) |
| `x0`, `y0`, `yaw0` | `0.0` | offset of the robot from the start pose of the reference (initial-error tests) |
| `wheel_friction` | `1.0` | wheel/floor friction coefficient (lower = more slip) |
| `saturation` | `diamond` | `diamond` (wheel-speed limits), `box` (independent v / ω, as in the paper), `none` |
| `gui`, `rviz` | `true` | start the Gazebo GUI / RViz |
| `plot` | `false` | open curves after tracking and save a PNG beside the CSV |
| `nvidia_gpu` | `auto` | render the GUIs on the NVIDIA GPU of hybrid laptops (`auto` if `nvidia-smi` exists, `true`, `false`) |
| `auto_shutdown` | `false` | stop everything at the end of the run |
| `predictor`, `predictor_delay` | `false`, `0.21` | delay predictor (see [Real robot](#real-robot)); use with `scenario:=real_robot_delay` |
| `lidar_smoothing`, `lidar_fusion` | `0.5`, `smoother` | with `feedback:=lidar`: fusion of the odometry and the LiDAR pose, `smoother` (fixed time constant `lidar_smoothing`), `adaptive` (time constant following the quality of each scan) or `ekf` (Kalman filter odometry + IMU + LiDAR) |
| `log_dir`, `run_name` | `~/rnc_results`, auto | where and under which name the run is saved |

Controller gains, trajectory sizes and the robot area are in [`config/controllers.yaml`](config/controllers.yaml).

## World and trajectories

**Room** (`worlds/room.sdf`, default): a 6 m × 5 m bedroom with a bed, a nightstand and its lamp, a wardrobe,
a desk with a screen and a chair, a bookshelf, a plant, a door, a window and a painting, built from simple shapes
(no download needed). The **robot area** is the free 2 m × 2 m square at the center of the room (light mat,
yellow tape, 0.5 m grid); the furniture is at least 0.5 m away from it.

All trajectories are centered on the robot area and stay within ±0.8 m of its center (robot radius 0.105 m);
the robot is spawned at the start pose of the reference:

| Trajectory | Definition | Size | Reference speed |
|---|---|---|---|
| `figure8` | $`x = 0.8 \sin u`$, $`y = 0.6 \sin 2u`$, period 75 s | 1.6 m × 1.2 m | 0.05 – 0.12 m/s |
| `circle` | radius 0.75 m, period 50 s | 1.5 m × 1.5 m | 0.094 m/s |
| `lissajous` | $`x = 0.8 \sin 2u`$, $`y = 0.8 \sin 3u`$, period 140 s | 1.6 m × 1.6 m | 0.03 – 0.13 m/s |

To move the robot area, change `zone.center_x/center_y` in `config/controllers.yaml` **and** the furniture
layout of `worlds/room.sdf`.

**Performance on hybrid laptops**: rendering the Gazebo GUI on the integrated GPU slows the whole simulation down
(real-time factor ≈ 0.3 measured on an Intel UHD + GTX 1650 laptop). With `nvidia_gpu:=auto` (default), the
GUIs are rendered on the NVIDIA GPU (PRIME offload) and the simulation runs in real time. Simulation results do not
depend on the real-time factor (everything runs on the simulation clock), only the waiting time does.

## Noise and disturbances

Disturbances are injected by `disturbance_node` and configured by a YAML file. All of them are off by default;
times are counted from the start of the tracking run.

| Scenario | What it emulates |
|---|---|
| `nominal` | ideal simulation |
| `model_mismatch` | wrong wheel radius / separation: `v_real = 0.95 v`, `ω_real = 1.10 ω` |
| `actuator_disturbance` | sine disturbances on v and ω, step on ω at t = 60 s, 50 ms delay, 0.15 s actuator lag |
| `sensor_noise` | Gaussian noise on x, y (5 mm), yaw (0.01 rad), v and ω |
| `wind_gust` | 20 N lateral force on the robot for 2 s at t = 70 s (like the blower of the paper) |
| `push_lateral` | 15 N push towards the robot's left for 1 s every 20 s, starting at t = 15 s |
| `wind_constant` | steady 3 N force towards world +y from t = 10 s; use `wheel_friction:=0.3` |
| `wind_turbulent` | mean 2 N force towards world +y plus Gaussian fluctuations (1.5 N per axis, every 0.5 s); use `wheel_friction:=0.3` |
| `combined` | all of the above, moderate levels |
| `real_robot_delay` | response delay of the real TurtleBot3: commands act 0.21 s late, 0.09 s lag (to test `predictor:=true`) |

```bash
ros2 launch tb3_robust_control simulation.launch.py scenario:=wind_gust
ros2 launch tb3_robust_control simulation.launch.py scenario:=push_lateral duration:=75.0
ros2 launch tb3_robust_control simulation.launch.py scenario:=wind_constant wheel_friction:=0.3
ros2 launch tb3_robust_control simulation.launch.py scenario:=wind_turbulent wheel_friction:=0.3
```

**Your own scenario**: copy a file of `config/scenarios/`, keep only the lines you need, and pass its path:
`scenario:=/path/to/my_test.yaml`. Available parameters:

| Parameter | Unit | Effect |
|---|---|---|
| `actuator.gain_v`, `actuator.gain_w` | – | multiplicative error on the executed v, ω (model mismatch) |
| `actuator.bias_v`, `actuator.bias_w` | m/s, rad/s | constant offset |
| `actuator.sine_amp_v`, `actuator.sine_amp_w`, `actuator.sine_freq` | m/s, rad/s, Hz | sinusoidal disturbance |
| `actuator.step_v`, `actuator.step_w`, `actuator.step_start`, `actuator.step_duration` | m/s, rad/s, s, s | step disturbance during a time window |
| `actuator.noise_std_v`, `actuator.noise_std_w` | m/s, rad/s | Gaussian noise on the executed command |
| `actuator.delay` | s | pure delay (communication) |
| `actuator.lag_tau` | s | first-order lag (motor velocity loop) |
| `sensor.pos_noise_std`, `sensor.yaw_noise_std` | m, rad | Gaussian noise on the measured pose |
| `sensor.vel_noise_std`, `sensor.yaw_rate_noise_std` | m/s, rad/s | Gaussian noise on the measured velocities |
| `sensor.pos_bias_x`, `sensor.pos_bias_y` | m | constant position bias |
| `sensor.yaw_drift_rate` | rad/s | heading drift growing linearly in time |
| `wind.enabled`, `wind.start`, `wind.duration`, `wind.force_x`, `wind.force_y` | –, s, s, N, N | external force applied by Gazebo; duration 0 means until the end for constant/turbulent modes |
| `wind.mode` | – | `gust` (default), `gusts`, `constant`, or `turbulent` |
| `wind.frame` | – | `world` (default) or `robot` (x forward, y left), using the true heading even with `feedback:=odom` |
| `wind.period`, `wind.count` | s, – | interval and number of repeated pushes (`gusts`); count 0 means unlimited |
| `wind.std`, `wind.update_period` | N, s | Gaussian standard deviation per axis and update interval for turbulent wind |
| `seed` | – | random seed (reproducible noise) |

Other physical effects are launch arguments: `wheel_friction` (slip), `feedback:=odom` (odometry drift),
`x0/y0/yaw0` (initial error).

Wind is modelled as a prescribed horizontal force in newtons. For robot-frame gusts, the direction is fixed
at the beginning of each push; continuous forces are reoriented every `wind.update_period`. The commanded
world-frame force is published on `/disturbance/wind`, and cleared when commands time out. Combine wind and
sensor/actuator disturbances in one YAML file; see the French examples in [`guide.md`](../../guide.md#44-tester-le-vent-et-les-forces-externes).
New scenario files require a rebuild with `colcon build --packages-select tb3_robust_control --symlink-install`.

> **Physics notes.** With `wheel_friction:=1.0`, the wheels hold the robot against forces below ~7 N
> (only ~60 % of the weight is on the wheels, the caster is modelled as a frictionless ball); larger forces
> make it slide (10 N → 3 cm, 20 N → 15 cm deviation on the figure-eight). The wheel odometry of Gazebo
> drifts by ~3 % in heading (cylinder-wheel contact), as a real odometry would: with `feedback:=odom` the
> controller tracks the odometry well, but the true pose slowly diverges.

**LiDAR localization in simulation** (`feedback:=lidar`): the simulated LDS-01 (`/scan`, 360 beams, 5 Hz,
rendered by the Sensors system of the worlds) feeds `lidar_pose_node`, the same scan matching as on the real
robot, with the prior odometry rebuilt from the wheel speed and the IMU heading as the real TurtleBot3 driver
does (Gazebo's DiffDrive heading drifts when the wheels slip). The Gazebo true pose is still logged, so a run
gives both the localization error and the real tracking error. `inh_smc_tuned`, figure-eight:

| Scenario | Feedback | Pose error | Real RMSE | After the disturbance |
|---|---|---|---|---|
| nominal | lidar | 6 mm mean | 8 mm | – |
| `wind_gust` (20 N, 2 s) | ground_truth | 0 | 58 mm | below 1 cm in 5.5 s |
| | odom | 45 cm at the end | 238 mm | never back (the slide is not seen) |
| | lidar | 6 mm mean | 56 mm | below 1 cm in 5.1 s |
| `wind_constant` 5 N, `wheel_friction:=0.3` | ground_truth | 0 | 28 mm | – |
| | odom | 108 mm at the end | 79 mm | drifts |
| | lidar | 7 mm mean | 29 mm | 3-14 mm over the last 30 s |

Between two scans (0.2 s) the pose is predicted by the odometry, which misses a slide, and corrected by the next
scan. These corrections are smoothed over 0.5 s (`lidar_smoothing`, complementary filter `PoseSmoother`): fed back
raw, each step made the angular velocity command jump (3 times more agitated), the real robot oscillated even
without disturbance, and the constant wind run gave 88 mm instead of 29 mm. The cost is a slightly later reaction
to a gust (5.1 s instead of 4.6 s).

## Batch experiments

```bash
ros2 run tb3_robust_control run_experiments \
    --controllers inh_smc fbsmc kanayama --scenarios nominal wind_gust combined
```

Runs every pair without GUI (real time: ~3 min per 180 s run), prints a metrics table and saves
`summary.csv`. Compare figure-eight runs with `plot_results <dir>/*_figure8_*.csv`
(the summary table is not a trajectory log)

Compare constant and turbulent wind against a nominal run on the same slippery floor:

```bash
ros2 run tb3_robust_control run_experiments \
    --controllers inh_smc fbsmc kanayama --scenarios nominal wind_constant wind_turbulent \
    --duration 75 --launch-args wheel_friction:=0.3
```

## Metrics

Computed on the **true** pose (Gazebo) over the whole run, as in Table 1 of the paper:
`IAE_x`, `IAE_y` (∫|e|dt), `ISE_x`, `ISE_y` (∫e²dt), `RMSE` and `max_error` of the position error, and
`P_avg = mean(v² + ω²)` (average control effort).

## Controllers

**`inh_smc`**: finite-time flatness-based SMC of Rehman et al. (2025), with the integral terminal surface
$`s = \kappa_1 e + \kappa_2 \int |e|^{\Phi} \text{sign}(e)\,dt`$ and the hyperplane
$`\sigma = s + \mu |\dot{s}|^{\beta} \text{sign}(\dot{s})`$. The printed control law (Eqs. 20–21) is inconsistent with
the paper's proof, so it is **re-derived** to give exactly the closed loop used in Theorem 1:

```math
\nu_i = \ddot{\Gamma}_{i,d} - \frac{1}{\kappa_{i1}} \left( \kappa_{i2} \Phi_i |e_i|^{\Phi_i - 1} \dot{e}_i
+ \frac{1}{\mu_i \beta_i} |\dot{s}_i|^{2-\beta_i} \text{sign}(\dot{s}_i)
+ \Upsilon_{i1} \sigma_i + \Upsilon_{i2} \, \text{sign}(\sigma_i) \right)
```

then $`[\dot{v}, \omega]^\top = N^{-1}(\theta, v)\,\nu`$ and $`v = \int \dot{v}\,dt`$. Default gains = paper gains.
With `sign()` at 30 Hz, ω chatters by about ±0.1 rad/s; `boundary_layer: 0.005` in `config/controllers.yaml`
divides the total variation of ω by ~3 with almost no loss of accuracy.

**`inh_smc_tuned`**: the same control law tuned for a fast return to the reference after a disturbance.
With the paper gains the reaching phase is slow ($`\Upsilon_1 = 0.04`$): after a strong gust the robot does not
come back within tens of seconds. Here $`\kappa_1 = 3`$, $`\kappa_2 = 0.2`$, $`\Upsilon_1 = 1`$, $`\mu = 3`$, with:

- a **bounded correction** $`\|\nu - \ddot{\Gamma}_d\| \le \nu_{max} = 0.03`$ m/s², the integral of $`s`$ being
  frozen while the bound is active (anti-windup);
- an **integral zone**: the integral of $`s`$ only acts when the position error is below 3 cm, so that it
  compensates steady errors (constant wind) without winding up during a large deviation;
- $`\mu = 3`$ (1.14 in the paper): more weight on $`\dot{s}`$ in $`\sigma`$, i.e. more damping, so the robot does
  not overshoot the reference when it comes back;
- a boundary layer ($`\phi = 0.02`$) and a damped inverse of $`N`$ near $`v = 0`$,
  $`\omega = \ell\, v / (v^2 + \varepsilon^2)`$ with $`\varepsilon = 0.03`$ m/s.

**Why the bound matters.** In Gazebo the yaw rate of the Burger can only change at about 1.2 rad/s²
(about 0.36 rad/s² with `wheel_friction:=0.3`) because the wheels slip, and while the yaw rate lags behind its
command the robot also moves along its axis. An earlier tuning without bound ($`\kappa_1 = \kappa_2 = 1`$,
$`\Upsilon_1 = 2`$) looked fine on an ideal unicycle but made the robot spin in place in Gazebo as soon as a
disturbance appeared. `offline_sim.GAZEBO_ACTUATION` reproduces this response (identified with open-loop steps
in Gazebo), and the tests check the tuned law with it.

Gazebo results (figure-eight, 100 s, ground-truth feedback):

| Scenario | `inh_smc` (paper gains) | `inh_smc_tuned` |
|---|---|---|
| `wind_gust` (20 N, 2 s) | max 485 mm, not back 28 s later | max 393 mm, back below 1 cm in 7.3 s |
| `push_lateral` (15 N, 1 s) | max 19 mm, back below 1 cm in 2.6 s | max 34 mm, back below 1 cm in 1.9 s |
| `actuator_disturbance` | RMSE 18.9 mm | RMSE 12.9 mm |
| `wind_constant` 3 N, `wheel_friction:=0.3` | RMSE 30 mm, max 102 mm | RMSE 2.3 mm, max 12 mm |
| `wind_constant` 5 N, `wheel_friction:=0.3` | RMSE 36 mm, max 132 mm, 10 mm at the end | RMSE 24 mm, max 95 mm, 1 mm at the end |
| `wind_turbulent`, `wheel_friction:=0.3` | RMSE 49 mm, max 193 mm | RMSE 2.2 mm, max 13 mm |
| `nominal`, `sensor_noise` | RMSE 1.3 mm, 2.0 mm | RMSE 1.8 mm, 2.6 mm |

Only the first push of `push_lateral` makes the robot slide (the wheels hold during the next ones). The length
of that slide depends on the exact state of the robot when the friction breaks: 17 to 40 mm across five
variants of the tuned law, without trend; the return time grows with it.

**`fbsmc`**: classical SMC on the flat outputs, $`s = \dot{e} + \lambda e`$,
$`\nu = \ddot{\Gamma}_d - \lambda \dot{e} - k_1 s - k_2 \text{sign}(s)`$ (the paper does not give its gains).

**`kanayama`**: Lyapunov-based kinematic law (Kanayama et al., 1990), baseline.

All commands are saturated in the wheel-speed diamond $`|v| + \frac{L}{2}|\omega| \le 0.211`$ m/s (Burger firmware,
61 rpm), which keeps the path curvature; the flatness controllers use the saturated v (anti-windup).

## Real robot

The same controllers run on the real TurtleBot3 Burger (ROS 2 Humble or Jazzy on the robot, Jazzy on the PC,
same network and `ROS_DOMAIN_ID`). The watchdog on the robot converts the commands to the type of the TurtleBot3
driver (`Twist` on Humble, `TwistStamped` on Jazzy). Step-by-step commands (French): [guide § 9](../../guide.md#9-robot-réel-turtlebot3).

```
 PC: controller_node ──► disturbance_node ──/cmd_vel_watchdog──► robot: cmd_vel_watchdog.py ──/cmd_vel──► turtlebot3_node
            ▲                    │ (actuator / sensor injection)        (zero velocity after 0.3 s
            └── /odom_measured ◄─┘◄──────────────────── /odom ◄──────── without command)
```

```bash
# On the robot: driver + velocity watchdog (copy robot/cmd_vel_watchdog.py to the robot first)
ros2 launch turtlebot3_bringup robot.launch.py
python3 cmd_vel_watchdog.py
# On the PC: identify the actuation, check the controllers offline, then track
ros2 run tb3_robust_control identify_robot
ros2 launch tb3_robust_control robot.launch.py controller:=inh_smc_tuned
```

- **Pose**: wheel odometry and IMU (`/odom`), anchored so that the reference starts at the pose where the robot
  stands. Odometry does not see the robot slide: pushes and wind are neither measured nor corrected without an
  external pose measurement. The scenarios with a Gazebo force are refused; software disturbances work as in
  simulation.
- **LiDAR** (`lidar:=true`): `lidar_pose_node` matches every scan (5 Hz) with recent keyframes by ICP, starting
  from the wheel odometry (`lidar_localization.py`), anchors this pose on the start of the reference and publishes
  it on `/lidar/odom`, which the controller logs as the true pose: slips (pushes, fan) are measured. With
  `feedback:=lidar` the controller uses it and corrects them. On a lap recorded on the robot of the project
  (`record:=true`), the LiDAR pose moves 0.95 times the odometry distance, like the tape measure (47 cm for 50 cm);
  slam_toolbox, processing a scan every 2-10 cm, moved only 0.5-0.6 times the real distance. Rehearsal on a
  simulated robot with a LiDAR and two 10 cm slides: LiDAR pose within 5-6 mm on average; with the odometry
  feedback the robot stays 8-10 cm off after a push, with the LiDAR feedback it is back within ~4 mm in 8-12 s.
  The jumps of the pose at each scan (4 mm median, up to 2 cm on the real robot) are smoothed over
  `lidar_smoothing` (0.5 s): fed back raw, they made the real robot oscillate (largest jump 16 mm -> 1 mm).
  The odometry prior of a scan is taken at the middle of its revolution (the LDS-01 stamps a scan when it
  ends), which divides the largest heading corrections by 1.4 to 2 on the recorded runs. `lidar_replay` also
  reports the number of valid LiDAR points per scan (about 250 in the room of the project) and whether the LiDAR
  pose published during the recorded run was smoothed; with `--fusions` it compares the fusions below on the run.
  `lidar_fusion` (`pose_fusion.py`) chooses how the odometry and the LiDAR pose are fused: `smoother` (default,
  fixed `lidar_smoothing`), `adaptive` (time constant scaled at each scan by residual / √(matched points)) or `ekf`
  (extended Kalman filter: the odometry predicts with a noise growing with the distance, the rotation and time;
  each scan corrects with a noise growing when few points match; the covariance is published on `/lidar/odom`).
  On the recorded runs the noise of the scan matching does not depend on the number of points (2 mm per scan at
  rest with 103 to 259 points): the adaptive smoothing behaves like a fixed time constant equal to its average, and
  the EKF like the fixed smoothing with a little less heading agitation. In Gazebo (20 N gust) the EKF tracks at
  5.4 mm instead of 8.9 mm before the gust, for 10 % more agitation (main README).
  After 3 rejected scans in a row (a slide larger than the 25 cm / 17° gate, or one accumulated while the scans
  were masked), the pose is searched within 0.6 m and 34° of the odometry prediction and kept only without
  ambiguity (relocalization); a scan becomes a keyframe only if 60 % of its points match the map; with no matched
  scan for `lost_timeout` (3 s) the LiDAR is withdrawn. When, for 3 windows of 2 s in a row, the LiDAR pose
  travels less than 80 % (or more than 125 %) of the odometry distance, a warning is logged and the LiDAR pose is
  kept: a scale error, or the wheels slipping while a blower holds the robot (withdrawing the pose then, as the
  runs of 9 December 2026 did, lost the slides for the rest of the lap). Once withdrawn, the published pose follows the wheel
  odometry from the last LiDAR pose: the robot keeps tracking, without correcting its slides (main README,
  "Large slides").
  `check_lidar_scale` checks the LiDAR against the odometry and a tape measure (50 cm straight move).
- **`identify_robot`**: open-loop steps (turns on the spot up to 2 rad/s, ±20 cm forward/backward), then a fit of
  delay, first-order lag, acceleration limit and gain on each channel, and an offline simulation of `inh_smc` and
  `inh_smc_tuned` with this actuation (`offline_sim`, with the odometry rate). A controller reported unstable must
  not be run on the robot. `--analyze <csv>` re-runs the analysis.
- **Robot of the project** (Humble driver, identified 2026-10-23): loop delay 250 ms (v) and 225 ms (w), first-order
  lag 90 ms, acceleration 1.8 m/s² and 14 rad/s², gains 1.00 and 0.96, odometry at 25 Hz with a velocity noise of
  37 % (v) and 28 % (w). With this noise the flatness laws do better with the commanded velocity
  (`measured_velocity:=false`; offline, `inh_smc_tuned` max error 34 mm instead of 52 mm). The robot lags the
  reference by about v × delay (2.5 cm at 0.1 m/s). The old driver does not wrap the IMU heading difference:
  `identify_robot` ignores the resulting yaw-rate jumps.
- **Delay predictor** (`predictor:=true`, `delay_predictor.py`): open-loop identification on the odometry
  *pose* gives 215-250 ms of delay and a 90-100 ms lag, of which only about 30 ms are on the measurement side
  (transport and 25 Hz sampling): a command acts about 0.21 s after it is sent. The measured pose is propagated
  with the unicycle model and the commands already sent (delayed, lagged) up to the instant the new command acts,
  and compared, with the predicted velocities, to the reference at that instant (`predictor_delay`, default
  0.24 s). Offline on a model of the robot it halves the tracking error (RMSE 4.5 -> 1.8 mm, 6.4 -> 3.2 mm with a
  0.4 s delay). In Gazebo with `real_robot_delay` it changes nothing (the controller already compensates 0.21 s);
  with a 0.4 s delay it removes the oscillations (mean |ω - ω_ref| 0.165 -> 0.019 rad/s, error seen by the
  controller 5.9 -> 1.6 mm; with `feedback:=odom` the true error is dominated by the drift of the simulated
  odometry, which changes from run to run).
  It does not reduce the noise of the LiDAR pose (that is the smoothing) and returns from a push 0.2-0.3 s later.
  Not yet tested on the real robot.
- **Safety**: stop when the tracking error exceeds 0.3 m, when the robot leaves the area by more than 0.2 m or
  when the odometry is lost for 0.5 s (`controller_node` parameters `safety.*`, off in simulation); zero velocity on
  Ctrl+C; on the robot, `cmd_vel_watchdog.py` stops the robot when the PC commands stop for 0.3 s (the TurtleBot3
  firmware keeps the last velocity while the robot driver runs).

## Tests

```bash
cd src/tb3_robust_control && python3 -m pytest test/
```

Closed-loop tests of the controllers on a unicycle model (no ROS needed): nominal tracking, convergence
from an initial offset, robustness to bounded disturbances, reference derivatives and wheel limits. The tests of
`inh_smc_tuned` use the actuation identified in Gazebo (`GAZEBO_ACTUATION`): return after a push or a gust,
constant slide on a slippery floor, stability with noise, delays and a wrong wheel radius.
With ROS sourced, the force tests also check timing, frame rotation, turbulent updates, persistent-force
increments and cleanup on command timeout. They are skipped when ROS is unavailable.

## Troubleshooting

- **A simulation is already running**: stop the previous launch with Ctrl+C and wait for it to exit.
  Launches create separate Gazebo partitions and hold a lock per ROS domain, preventing competing controllers.
  Older launches created before this protection may still need to be stopped in their original terminal.
- **The robot body is missing or detached from the true path in RViz**: use the supplied RViz configuration,
  with `TurtleBot3` enabled and `Fixed Frame: world`. The body transform uses the true Gazebo pose;
  the wheel-odometry transform is not bridged. The angled view shows the chassis; `Top view` is saved in Views.
- **`world 'room' not found`** or **`can't copy ... doesn't exist`** at build time: the package was built before a
  file was added or renamed and `--symlink-install` kept stale links. Rebuild it cleanly:
  `rm -rf build/tb3_robust_control install/tb3_robust_control && colcon build --packages-select tb3_robust_control --symlink-install`.
- **`turtlebot3_gazebo` not found**: install it (`sudo apt install ros-jazzy-turtlebot3-gazebo`) and source
  `/opt/ros/jazzy/setup.bash`.
- **Low memory**: run without the Gazebo GUI (`gui:=false`), RViz is enough to follow the robot.
- **`gz topic` does not see the simulation topics**: set `GZ_IP=127.0.0.1` and use the `GZ_PARTITION` printed
  by the launch in your terminal before running `gz topic -l`.
- **Flatness-based controllers spin after a strong push**: when the robot is pushed ahead of the reference, the
  controller asks for v ≈ 0, where N⁻¹ is singular (limitation of the method, see `documentation/05_simulation.md`).
