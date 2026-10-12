# tb3_robust_control

ROS 2 Jazzy package to simulate robust nonlinear **trajectory tracking** of a **TurtleBot3 Burger** in a
furnished bedroom (free 2 m × 2 m robot area) in Gazebo, inject **noise and disturbances**, and measure the
tracking performance.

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
# 1. TurtleBot3 simulation packages (Gazebo models of the robot)
sudo apt install ros-jazzy-turtlebot3-gazebo

# 2. Add this package to a colcon workspace (a symbolic link avoids paths with spaces)
mkdir -p ~/ros2_ws/src
ln -s "<path to the repository>/src/tb3_robust_control" ~/ros2_ws/src/tb3_robust_control

# 3. Build
cd ~/ros2_ws
colcon build --packages-select tb3_robust_control --symlink-install
source install/setup.bash
```

## Quick start

```bash
ros2 launch tb3_robust_control simulation.launch.py
```

This opens Gazebo (furnished bedroom, camera placed above the robot area) and RViz (top view), and the robot
tracks a figure-eight with the controller of Rehman et al. (2025) for 180 s. In RViz:
**yellow** = 2 m × 2 m robot area, **green** = reference path, **blue** = true path, **orange** = measured path
(what the controller sees), green arrow = current reference pose.

At the end, the metrics are printed and the run is saved in `~/rnc_results/` (CSV + JSON):

```bash
ros2 run tb3_robust_control plot_results ~/rnc_results/<run>.csv
```

### Launch arguments

| Argument | Default | Values |
|---|---|---|
| `controller` | `inh_smc` | `inh_smc` (Rehman et al. 2025), `fbsmc` (classical flatness-based SMC), `kanayama` (baseline) |
| `trajectory` | `figure8` | `figure8`, `circle`, `lissajous` (centered on the robot area, see below) |
| `world` | `room` | `room` (furnished bedroom), `empty` (floor grid only) or a path to an SDF world named `rnc_world` |
| `scenario` | `nominal` | a file of `config/scenarios/` (without `.yaml`) or a path to your own YAML |
| `duration` | `180.0` | tracking duration [s] |
| `feedback` | `ground_truth` | pose used by the controller: `ground_truth` (motion-capture-like) or `odom` (wheel odometry) |
| `x0`, `y0`, `yaw0` | `0.0` | offset of the robot from the start pose of the reference (initial-error tests) |
| `wheel_friction` | `1.0` | wheel/floor friction coefficient (lower = more slip) |
| `saturation` | `diamond` | `diamond` (wheel-speed limits), `box` (independent v / ω, as in the paper), `none` |
| `gui`, `rviz` | `true` | start the Gazebo GUI / RViz |
| `nvidia_gpu` | `auto` | render the GUIs on the NVIDIA GPU of hybrid laptops (`auto` if `nvidia-smi` exists, `true`, `false`) |
| `auto_shutdown` | `false` | stop everything at the end of the run |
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
| `combined` | all of the above, moderate levels |

```bash
ros2 launch tb3_robust_control simulation.launch.py scenario:=wind_gust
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
| `wind.enabled`, `wind.start`, `wind.duration`, `wind.force_x`, `wind.force_y` | –, s, s, N, N | external force (world frame) applied by Gazebo |
| `seed` | – | random seed (reproducible noise) |

Other physical effects are launch arguments: `wheel_friction` (slip), `feedback:=odom` (odometry drift),
`x0/y0/yaw0` (initial error).

> **Physics notes.** With `wheel_friction:=1.0`, the wheels hold the robot against forces below ~7 N
> (only ~60 % of the weight is on the wheels, the caster is modelled as a frictionless ball); larger forces
> make it slide (10 N → 3 cm, 20 N → 15 cm deviation on the figure-eight). The wheel odometry of Gazebo
> drifts by ~3 % in heading (cylinder-wheel contact), as a real odometry would: with `feedback:=odom` the
> controller tracks the odometry well, but the true pose slowly diverges.

## Batch experiments

```bash
ros2 run tb3_robust_control run_experiments \
    --controllers inh_smc fbsmc kanayama --scenarios nominal wind_gust combined
```

Runs every pair without GUI (real time: ~3 min per 180 s run), prints a metrics table and saves
`summary.csv`. Compare the runs with `plot_results <dir>/*.csv`.

## Metrics

Computed on the **true** pose (Gazebo) over the whole run, as in Table 1 of the paper:
`IAE_x`, `IAE_y` (∫|e|dt), `ISE_x`, `ISE_y` (∫e²dt), `RMSE` and `max_error` of the position error, and
`P_avg = mean(v² + ω²)` (average control effort).

## Controllers

- **`inh_smc`**: finite-time flatness-based SMC of Rehman et al. (2025), with the integral terminal surface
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
- **`fbsmc`**: classical SMC on the flat outputs, $`s = \dot{e} + \lambda e`$,
  $`\nu = \ddot{\Gamma}_d - \lambda \dot{e} - k_1 s - k_2 \text{sign}(s)`$ (the paper does not give its gains).
- **`kanayama`**: Lyapunov-based kinematic law (Kanayama et al., 1990), baseline.

All commands are saturated in the wheel-speed diamond $`|v| + \frac{L}{2}|\omega| \le 0.211`$ m/s (Burger firmware,
61 rpm), which keeps the path curvature; the flatness controllers use the saturated v (anti-windup).

## Tests

```bash
cd src/tb3_robust_control && python3 -m pytest test/
```

Closed-loop tests of the three controllers on a unicycle model (no ROS needed): nominal tracking, convergence
from an initial offset, robustness to bounded disturbances, reference derivatives and wheel limits.

## Troubleshooting

- **The robot does not move / topics are mixed up**: a Gazebo server from an earlier run may still be alive.
  Check with `pgrep -a gz` and stop it with `pkill -f "gz sim"`.
- **`world 'room' not found`** or **`can't copy ... doesn't exist`** at build time: the package was built before a
  file was added or renamed and `--symlink-install` kept stale links. Rebuild it cleanly:
  `rm -rf build/tb3_robust_control install/tb3_robust_control && colcon build --packages-select tb3_robust_control --symlink-install`.
- **`turtlebot3_gazebo` not found**: install it (`sudo apt install ros-jazzy-turtlebot3-gazebo`) and source
  `/opt/ros/jazzy/setup.bash`.
- **Low memory**: run without the Gazebo GUI (`gui:=false`), RViz is enough to follow the robot.
- **`gz topic` does not see the simulation topics**: the launch file sets `GZ_IP=127.0.0.1` (Gazebo transport on
  the loopback interface, so that a Wi-Fi drop does not freeze the simulation). Use the same setting in your
  terminal: `GZ_IP=127.0.0.1 gz topic -l`.
- **Flatness-based controllers spin after a strong push**: when the robot is pushed ahead of the reference, the
  controller asks for v ≈ 0, where N⁻¹ is singular (limitation of the method, see `documentation/05_simulation.md`).
