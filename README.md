# Robust Nonlinear Control of a Mobile Robot (TurtleBot3)

![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-Jazzy-22314E?logo=ros)
![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-F58113)
![Ubuntu 24.04](https://img.shields.io/badge/Ubuntu-24.04-E95420?logo=ubuntu&logoColor=white)
![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)

Robust nonlinear **trajectory tracking** control of a differential-drive mobile robot (**TurtleBot3 Burger**),
from simulation (ROS 2 + Gazebo) to the real robot.

The project reproduces and extends the **finite-time, flatness-based sliding mode controller** of Rehman et al. (2025),
evaluates it under quantified disturbances, and compares it with baseline controllers.

## Objectives

1. **Reproduce** the controller of the reference paper in simulation (ROS 2 Jazzy, Gazebo, TurtleBot3).
2. **Compare** it with a classical tracking law (Kanayama et al., 1990) and a standard flatness-based SMC (FBSMC).
3. **Assess robustness** with a reproducible disturbance protocol: parameter errors, delay, actuator dynamics,
   additive disturbances, wheel slip and measurement noise.
4. **Validate on the real TurtleBot3** with the same scenarios and metrics (IAE, ISE, RMSE, control effort).

## Base Method: Rehman et al. (2025)

> I. U. Rehman, M. Labbadi, A. Abadi, L. L. Y. Voon, *Finite-Time Control Based on Differential Flatness for Wheeled
> Mobile Robots with Experimental Validation*, [arXiv:2512.20229](https://arxiv.org/abs/2512.20229), 2025.

**1. Flat model.** With flat outputs $`\Gamma = (x, y)`$, the disturbed unicycle model reads

```math
\ddot{\Gamma} =
\underbrace{\begin{bmatrix} \cos\theta & -v\sin\theta \\ \sin\theta & v\cos\theta \end{bmatrix}}_{N(\theta,\,v)}
\begin{bmatrix} \dot{v} \\ \omega \end{bmatrix} + \varpi
```

The input $`[\dot{v},\ \omega]^\top = N^{-1} [\nu_x,\ \nu_y]^\top`$ (valid for $`v \neq 0`$) turns it into two disturbed
double integrators $`\ddot{\Gamma}_i = \nu_i + \varpi_i`$, $`i \in \{x, y\}`$. The linear velocity $`v`$ is obtained by
integrating $`\dot{v}`$ (dynamic extension).

**2. Integral terminal sliding surface** (tracking error $`e_i = \Gamma_i - \Gamma_{i,d}`$):

```math
s_i = \kappa_{i1} e_i + \kappa_{i2} \int |e_i|^{\Phi_i} \, \text{sign}(e_i) \, dt, \qquad \Phi_i \in (0.5,\ 1)
```

**3. Nonsingular hyperplane-based manifold:**

```math
\sigma_i = s_i + \mu_i \, |\dot{s}_i|^{\beta_i} \, \text{sign}(\dot{s}_i), \qquad \mu_i > 0, \quad \beta_i > 1
```

**4. Control law** = equivalent term + switching term:

```math
\nu_i = \nu_{eq,i} + \nu_{sw,i}, \qquad
\nu_{sw,i} = -\frac{1}{\kappa_{i1}} \left( \Upsilon_{i1} \sigma_i + \Upsilon_{i2} \, \text{sign}(\sigma_i) \right)
```

The authors prove finite-time convergence in cascade: $`\sigma_i \to 0`$, then $`\dot{s}_i \to 0`$, then $`s_i \to 0`$,
then $`e_i \to 0`$.

**Experimental gains** (same for $`x`$ and $`y`$):

| κ₁ | κ₂ | Φ | μ | β | Υ₁ | Υ₂ |
|---|---|---|---|---|---|---|
| 3 | 0.1 | 0.95 | 1.14 | 1.28 | 0.04 | 0.02 |

**Reported experimental results** (real TurtleBot3, wind gusts applied around t = 70 s), used as comparison target:

| Controller | IAE<sub>x</sub> | IAE<sub>y</sub> | ISE<sub>x</sub> | ISE<sub>y</sub> | P<sub>avg</sub> |
|---|---|---|---|---|---|
| FBSMC | 7.0131 | 6.9040 | 0.9719 | 0.5829 | 0.0967 |
| Proposed (INH-SMC) | 3.8904 | 6.4075 | 0.2465 | 0.3763 | 0.0293 |

## Reproduction Notes

Issues found in the paper, to be addressed before implementation:

- **The reference trajectory is not specified** (only a ~150 s plot is given): a figure-eight (1.6 m × 1.2 m,
  period 75 s) is used, sized to fit the 2 m × 2 m robot area of the simulated room.
- **Printed Eqs. (20)–(21) are inconsistent with the proof of Theorem 1**: the equivalent term uses
  $`\dot{\Gamma}_{i,d}`$ (velocity level) while $`\nu_i`$ acts at acceleration level, and the terms cancelling
  $`\dot{s}_i`$ in $`\dot{\sigma}_i`$ are missing. A control law consistent with the proof has been re-derived
  (see the [package README](src/tb3_robust_control/README.md#controllers)).
- **The $`v = 0`$ singularity** of $`N^{-1}`$ and **wheel-speed saturation** must be handled explicitly. The real constraint is a
  diamond, $`|v| + \frac{L}{2}|\omega| \le r\,\bar{\omega}_w`$, whereas the paper saturates $`v`$ and $`\omega`$
  independently (0.22 m/s, 2.84 rad/s).

## Controller Used: `inh_smc_tuned`

The simulation runs shown in this README and the real-robot runs use `inh_smc_tuned`: the INH-SMC above, with a
control law re-derived from the proof of the paper and a few additions for a fast and safe return to the reference
after a disturbance. At each control step (30 Hz), for each flat output $`i \in \{x, y\}`$:

**1. Errors.** $`e_i = \Gamma_i - \Gamma_{i,d}`$ and $`\dot{e}_i = \dot{\Gamma}_i - \dot{\Gamma}_{i,d}`$, with
$`\dot{\Gamma} = v\,[\cos\theta,\ \sin\theta]^\top`$. On the real robot $`v`$ is the commanded velocity of the dynamic
extension (`measured_velocity:=false`), because the measured wheel velocity is too noisy.

**2. Surfaces** (as in the paper): $`s_i = \kappa_1 e_i + \kappa_2 \int |e_i|^{\Phi} \text{sign}(e_i)\,dt`$, so that
$`\dot{s}_i = \kappa_1 \dot{e}_i + \kappa_2 |e_i|^{\Phi} \text{sign}(e_i)`$, and
$`\sigma_i = s_i + \mu\,|\dot{s}_i|^{\beta} \text{sign}(\dot{s}_i)`$.

**3. Virtual input** (acceleration of the flat output):

```math
\nu_i = \ddot{\Gamma}_{i,d} - \frac{1}{\kappa_1}\left[
\kappa_2 \Phi |e_i|^{\Phi-1} \dot{e}_i
+ \frac{|\dot{s}_i|^{2-\beta}\,\text{sign}(\dot{s}_i)}{\mu \beta}
+ \Upsilon_1 \sigma_i + \Upsilon_2\,\text{sat}\!\left(\frac{\sigma_i}{\varepsilon}\right) \right]
```

With $`\ddot{e}_i = \nu_i - \ddot{\Gamma}_{i,d} + \varpi_i`$ and
$`\dot{\sigma}_i = \dot{s}_i + \mu\beta|\dot{s}_i|^{\beta-1}\ddot{s}_i`$, the first term cancels the derivative of
the integral part of $`\dot{s}_i`$ and the second cancels the $`\dot{s}_i`$ term, which gives exactly the dynamics
used in the proof of Theorem 1:

```math
\dot{\sigma}_i = \mu\beta\,|\dot{s}_i|^{\beta-1}\left(-\Upsilon_1 \sigma_i
- \Upsilon_2\,\text{sat}\!\left(\frac{\sigma_i}{\varepsilon}\right) + \kappa_1 \varpi_i\right)
```

These two cancelling terms are missing in the printed Eq. 20; the last two terms are the switching term of the
paper (Eq. 21).

**4. Back to the robot.** $`\dot{v} = \cos\theta\,\nu_x + \sin\theta\,\nu_y`$ is integrated into $`v`$, and
$`\omega = \lambda\,v / (v^2 + \delta^2)`$ with $`\lambda = -\sin\theta\,\nu_x + \cos\theta\,\nu_y`$: this damped
inverse of $`N`$ equals $`\lambda / v`$ away from $`v = 0`$ and stays bounded by $`|\lambda| / (2\delta)`$ at the
singularity. $`(v, \omega)`$ is then scaled into the wheel-speed limits $`|v| + \frac{L}{2}|\omega| \le r\,\bar{\omega}_w`$.

**Additions to the paper** (all switched off in `inh_smc`, which keeps the paper's gains and law):

- **Boundary layer** $`\varepsilon`$: $`\text{sign}(\sigma_i)`$ is replaced by $`\text{sat}(\sigma_i / \varepsilon)`$,
  which removes the chattering of the switching term.
- **Bounded correction with anti-windup**: the correction $`c = \nu - \ddot{\Gamma}_d`$ is scaled down to
  $`\|c\| \le \nu_{max}`$, and the integral term of $`s_i`$ is frozen while the bound is active. After a large push the
  robot comes back with an acceleration the wheels can follow (real robot: 250 ms loop delay; Gazebo: yaw
  acceleration limited to about 1.2 rad/s² by wheel slip) instead of spinning in place.
- **Integral zone**: the integral only accumulates while $`\|e\| <`$ 3 cm, so it removes small steady errors without
  winding up during a large deviation.
- **Damped inverse of $`N`$** (step 4, $`\delta`$): `inh_smc` divides by $`v`$ with $`|v|`$ lower-bounded by
  2 cm/s instead, so $`\omega`$ can reach $`50\,|\lambda|`$ when the robot slows down to $`v \approx 0`$.

| Gains | κ₁ | κ₂ | Φ | μ | β | Υ₁ | Υ₂ | ε | ν<sub>max</sub> | integral zone | δ |
|---|---|---|---|---|---|---|---|---|---|---|---|
| `inh_smc` (paper) | 3 | 0.1 | 0.95 | 1.14 | 1.28 | 0.04 | 0.02 | 0 (sign) | – | – | – |
| `inh_smc_tuned` | 3 | 0.2 | 0.95 | 3 | 1.28 | 1 | 0.02 | 0.02 | 0.03 m/s² | 0.03 m | 0.03 m/s |

With the paper's $`\Upsilon_1 = 0.04`$, the reaching phase is slow and the robot needs tens of seconds to come back
after a push; $`\Upsilon_1 = 1`$ makes it fast, and $`\mu = 3`$ puts more weight on $`\dot{s}_i`$ in $`\sigma_i`$
(more damping, no overshoot when coming back). On the real TurtleBot3, `inh_smc_tuned` tracks the figure-eight with an
RMSE of 8 mm (wheel odometry), against 25 to 27 mm with the paper's gains.

**Optional delay predictor for the real robot** (`predictor:=true`). On the real TurtleBot3 a command acts about
$`d_a`$ = 0.21 s after it is sent and the measured pose is about $`d_m`$ = 0.03 s old (open-loop identification on
the odometry pose), so the controller corrects an error that is already 0.24 s old. Like a Smith predictor, the
measured pose is propagated with the commands already sent, $`(v_c, \omega_c)`$, delayed by $`d_a`$ and filtered by
the wheel lag $`T`$ = 0.09 s, from the measured pose at $`t - d_m`$ to the instant the new command acts:

```math
\dot{\hat{x}} = \hat{v}\cos\hat{\theta},\quad \dot{\hat{y}} = \hat{v}\sin\hat{\theta},\quad
\dot{\hat{\theta}} = \hat{\omega},\qquad
T\,\dot{\hat{v}} + \hat{v} = v_c(s - d_a),\quad T\,\dot{\hat{\omega}} + \hat{\omega} = \omega_c(s - d_a),
\qquad s \in [\,t - d_m,\ t + d_a\,]
```

The control law above then uses $`(\hat{x}, \hat{y}, \hat{\theta}, \hat{v})`$ at $`t + d_a`$ and the reference at
$`t + d_a`$. Offline on a model of the robot it halves the tracking error; in Gazebo with a 0.4 s delay, where the
loop oscillates without it (mean $`|\omega - \omega_{ref}|`$ 0.165 rad/s, error seen by the controller 5.9 mm), it
brings the robot back to the behaviour without delay (0.019 rad/s, 1.6 mm). Not yet tested on the real robot.

## Environment

| Component | Version |
|---|---|
| OS | Ubuntu 24.04 LTS |
| Middleware | ROS 2 Jazzy |
| Simulator | Gazebo Harmonic (`ros_gz`) |
| Robot | TurtleBot3 Burger (r = 0.033 m, L = 0.160 m) |

## Simulation (Quick Start)

```bash
# Ubuntu 24.04 + ROS 2 Jazzy desktop
sudo apt install python3-colcon-common-extensions python3-rosdep ros-jazzy-turtlebot3-gazebo
source /opt/ros/jazzy/setup.bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/RassilM/Robust-Nonlinear-Control-of-a-Mobile-Robot.git
cd ~/ros2_ws && rosdep update && rosdep install --from-paths src --ignore-src -y
colcon build --packages-select tb3_robust_control --symlink-install
source install/setup.bash

ros2 launch tb3_robust_control simulation.launch.py                       # nominal run
ros2 launch tb3_robust_control simulation.launch.py scenario:=wind_gust   # with a disturbance
```

The robot tracks a figure-eight in the free 2 m × 2 m area at the center of a furnished bedroom (bed, wardrobe,
desk, bookshelf, ...). Gazebo and RViz show the reference, true and measured paths, and the metrics are saved to
`~/rnc_results/`. Noise and disturbances (model mismatch, actuator
disturbances, delay, sensor noise, wind gusts, wheel slip, odometry drift) are configured with YAML scenario files.
See the [package README](src/tb3_robust_control/README.md) for all options, or the step-by-step
[user guide (French)](guide.md) for every command.

> **The GIFs and plots of this section come from the Gazebo simulation** (simulated TurtleBot3 Burger and LDS-01
> LiDAR in the furnished room). The GIFs are the RViz window during the run. Real-robot results are in the
> [Real Robot](#real-robot) section.

### Simulation example: constant wind with LiDAR localization

```bash
ros2 launch tb3_robust_control simulation.launch.py controller:=inh_smc_tuned feedback:=lidar \
  scenario:=wind_constant wheel_friction:=0.3 duration:=75 plot:=true
```

A constant 5 N force (world +y) pushes the robot from t = 10 s on a slippery floor (wheel friction 0.3). The
controller does not use the true pose of Gazebo but the LiDAR localization of the real robot (scan matching of the
simulated LDS-01 on recent scans, starting from the wheel odometry), which sees the robot slide.

![Gazebo simulation, RViz view: tracking under a constant wind with LiDAR feedback](documentation/sim_lidar_wind_constant.gif)

*Gazebo simulation, RViz view, 4× speed. Green: reference figure-eight; blue: true path (Gazebo); orange: pose used by the controller
(LiDAR); red: LiDAR scan of the room walls; yellow: 2 m × 2 m robot area.*

When the wind starts, the wheels slip and the robot is pushed up to 11 cm off the reference. The controller brings
it back below 2 cm within 17 s of the wind onset, then tracks at 6 mm on average (14 mm at most) while the wind keeps
blowing. True RMSE (Gazebo pose) over the run: 28.8 mm, the same as with the exact Gazebo pose as feedback; the LiDAR pose stays 6 mm from the
true pose on average.

![Gazebo simulation, constant wind with LiDAR feedback: path, errors, external force, velocities and metrics](documentation/sim_lidar_wind_constant.png)

### Simulation example: wind gust with LiDAR localization

```bash
ros2 launch tb3_robust_control simulation.launch.py controller:=inh_smc_tuned feedback:=lidar \
  scenario:=wind_gust duration:=100 plot:=true
```

A 20 N gust (world +y) hits the robot for 2 s at t = 70 s, like the blower of the reference paper. The wheels cannot
hold the robot and it is thrown 36 cm off the reference. The wheel odometry does not see this slide (with
`feedback:=odom` the robot never comes back to the reference); the LiDAR localization does.

![Gazebo simulation, RViz view: tracking through a wind gust with LiDAR feedback](documentation/sim_lidar_wind_gust.gif)

*Gazebo simulation, RViz view, 4× speed, same colors as above.*

Before the gust the robot tracks at 4 mm on average. It is back below 1 cm 4.9 s after the end of the gust, then
tracks at 7 mm on average (14 mm at most). During the gust the LiDAR pose lags the true pose by up to 17 cm (the
slide is fast, the pose is corrected 5 times per second and these corrections are smoothed over 0.5 s), then
catches up. True RMSE (Gazebo pose) over the 100 s: 55 mm.

![Gazebo simulation, wind gust with LiDAR feedback: tracking results](documentation/sim_lidar_wind_gust.png)

### Simulation comparison: the same wind gust with the wheel odometry only

```bash
ros2 launch tb3_robust_control simulation.launch.py controller:=inh_smc_tuned feedback:=odom \
  scenario:=wind_gust duration:=100 plot:=true
```

Same gust, but the controller only uses the wheel odometry, without the LiDAR. The gust pushes the robot sideways
while its wheels keep turning as commanded: the odometry does not see the slide. The controller sees at most 3 mm of
error and keeps tracking its odometry perfectly, while the simulated robot (its true pose in Gazebo) stays 43 cm off
the reference until the end.

![Gazebo simulation, RViz view: the same wind gust with the wheel odometry only](documentation/sim_odom_wind_gust.gif)

*Gazebo simulation, RViz view, 4× speed. The orange odometry path stays on the green reference; the blue true path becomes a shifted copy
of the figure-eight.*

![Gazebo simulation, wind gust with the wheel odometry only: tracking results](documentation/sim_odom_wind_gust.png)

**Summary of the three simulated runs** (Gazebo, `inh_smc_tuned`, figure-eight, errors measured with the true pose
of Gazebo):

| Run | Pose used by the controller | Max error | After the disturbance | RMSE |
|---|---|---|---|---|
| Constant wind 5 N, wheel friction 0.3 | LiDAR | 110 mm | 6 mm on average | 28.8 mm |
| Wind gust 20 N, 2 s | LiDAR | 358 mm | below 1 cm 4.9 s after the gust, then 7 mm on average | 55 mm |
| Wind gust 20 N, 2 s | wheel odometry only | 445 mm | 43 cm off, never comes back | 233 mm |

## Real Robot

The same controllers run on the real TurtleBot3 Burger (PC with ROS 2 Jazzy, robot with ROS 2 Humble, on the same
network): an
identification tool measures the response of the motors and checks the controllers offline with it before any
closed-loop run, and the run stops on large errors, odometry loss or Wi-Fi loss (velocity watchdog on the robot).
See the [package README](src/tb3_robust_control/README.md#real-robot) and the [user guide § 9 (French)](guide.md).

```bash
ros2 run tb3_robust_control identify_robot                                   # once per robot
ros2 launch tb3_robust_control robot.launch.py controller:=inh_smc_tuned     # tracking run
```

### LiDAR pose smoothing (changes made for the real robot)

**Problem.** The LiDAR localization matches each LDS-01 scan (5 Hz) with the recent scans, starting from the wheel
odometry. Between two scans the pose follows the odometry; at each scan it jumped by the correction of the
matching (4 mm median, up to 2 cm on the real robot). With `feedback:=lidar`, each jump made the angular velocity
command jump by about 0.2 rad/s, five times per second, and with the 250 ms loop delay the real robot oscillated
even without any disturbance.

**1. Complementary filter on the published pose** (`PoseSmoother`): the odometry gives the fast motion, the LiDAR
the slow corrections. At each odometry message $`k`$ (25 Hz), with $`o_k`$ the odometry pose, $`P^{L}_k`$ the pose
from the last scan matching and $`\oplus`$ the composition of poses:

```math
\hat{P}^{-}_k = \hat{P}_{k-1} \oplus \left(o_{k-1}^{-1} \oplus o_k\right),
\qquad
\hat{P}_k = \hat{P}^{-}_k + \min\!\left(1,\ \frac{t_k - t_{k-1}}{\tau}\right)\left(P^{L}_k - \hat{P}^{-}_k\right)
```

The first step moves the published pose exactly like the odometry (no lag on the motion); the second spreads each
correction of the scan matching over about $`\tau`$ = 0.5 s instead of applying it at once. A real slide (push,
wind) is still seen, about 0.3 s later.

**2. Odometry taken at the middle of each scan** (`scan_time_reference`): the LDS-01 stamps a scan when its
revolution ends, so its beams were measured during the previous 0.2 s. The odometry prior of the scan matching is
now taken at $`t_{stamp} - T_{scan}/2`$ instead of $`t_{stamp}`$ (Gazebo scans are instantaneous: unchanged in
simulation).

**Files changed** (in `src/tb3_robust_control/`):

| File | Change |
|---|---|
| `tb3_robust_control/lidar_localization.py` | `PoseSmoother` (filter above) and `scan_time_reference` (mid-scan time) |
| `tb3_robust_control/lidar_pose_node.py` | publishes the smoothed pose on `/lidar/odom` and `world -> odom`; parameter `smoothing`; odometry at mid-scan; startup line `LiDAR localization: smoothing 0.5 s, 10 keyframes, odometry taken at mid-scan` |
| `launch/robot.launch.py`, `launch/simulation.launch.py` | argument `lidar_smoothing` (default 0.5 s, `0` = raw pose) |
| `tb3_robust_control/lidar_replay.py` | on a recorded run (`record:=true`): valid LiDAR points per scan, and whether the published pose was smoothed |
| `test/test_lidar_pose.py` | no lag on the odometry motion, a 1 cm jump spread over 2 s, a slide still seen, mid-scan time |

**Check on the robot**: the startup line above must appear when launching with `lidar:=true` or `feedback:=lidar`
(otherwise the PC runs an older version: `git pull` and rebuild). After a recorded run,
`ros2 run tb3_robust_control lidar_replay <run>_bag` must report about 150-250 valid points per scan and a
smoothed pose.

**Measured effect:**

| Where | Without smoothing | With smoothing (0.5 s) |
|---|---|---|
| Recorded real lap, largest jump of the published pose | 16 mm | 1.2 mm |
| Offline simulation with the real 250 ms delay, mean \|dω/dt\| | 0.84 rad/s² | 0.24 rad/s² |
| Gazebo, constant wind 5 N on a slippery floor, true RMSE | 88 mm | 29 mm |
| Gazebo, 20 N gust, back below 1 cm after | 4.6 s | 5.1 s |
| Real robot with a fan (`fan_lidar_3` → `fan_lidar_4`), mean \|dω/dt\| | 0.71 rad/s² | 0.23 rad/s² |

Taking the odometry at mid-scan divided the largest heading corrections of the scan matching by 1.4 to 2 on the
recorded real runs, without changing the measured distance (0.956 times the odometry, 0.94 with a tape measure).

### Real-robot example: fan with LiDAR localization

```bash
ros2 launch tb3_robust_control robot.launch.py measured_velocity:=false feedback:=lidar record:=true \
  run_name:=fan_lidar_4
```

A fan blows on the real TurtleBot3 Burger while it tracks the figure-eight with `inh_smc_tuned`. The controller uses
the LiDAR localization as feedback (scan matching of the LDS-01 on recent scans, starting from the wheel odometry,
smoothed over 0.5 s). The GIF is a replay of the recorded run (`record:=true`): real LiDAR scans and robot
transforms from the bag, with the reference and the paths of the run.

![Real robot, RViz replay: fan blowing on the robot with LiDAR feedback](documentation/real_fan_lidar_4.gif)

*Real robot, RViz replay of the recorded run, 4× speed. Green: reference; blue: LiDAR pose used by the controller;
orange: wheel odometry alone (not used), which drifts outwards because the wheels measure 50 cm for 47 cm
travelled; red: real LiDAR scan of the room.*

From 2 to 72 s the robot tracks at 12 mm on average (28 mm at most, RMSE 13.4 mm). Near the end (t ≈ 72 s) the
LiDAR sees the robot pushed about 9 cm in 1.2 s, a slide the wheels do not measure; the controller starts bringing
it back (error from 104 to 82 mm) when the run ends at 75 s. There is no exact pose on the real robot: errors are
measured with the LiDAR pose.

Smoothing the LiDAR pose made the difference on the real robot (the previous fan run was made without it; its scans
also had fewer valid points):

| Fan run | LiDAR pose smoothed | LiDAR points per scan | RMSE (2–72 s) | Max error | ω agitation (mean \|dω/dt\|) | Pose jumps (99 % below) |
|---|---|---|---|---|---|---|
| `fan_lidar_3` | no | 103 | 18.8 mm | 51 mm | 0.71 rad/s² | 13.1 mm |
| `fan_lidar_4` | yes (0.5 s) | 152 | 13.4 mm | 28 mm | 0.23 rad/s² | 0.9 mm |

![Real robot, fan with LiDAR feedback: tracking results](documentation/real_fan_lidar_4.png)

*Plots of the real run: "ground truth" is the LiDAR pose here.*

### Real-robot comparison: fan with the wheel odometry vs the LiDAR localization

```bash
# controller on the wheel odometry; the LiDAR localization only measures the real position
ros2 launch tb3_robust_control robot.launch.py measured_velocity:=false lidar:=true record:=true \
  run_name:=fan_odom_1
# controller on the LiDAR localization
ros2 launch tb3_robust_control robot.launch.py measured_velocity:=false feedback:=lidar record:=true \
  run_name:=fan_lidar_5
```

Two runs a few minutes apart, from the same start mark, with the same fan, stronger than in `fan_lidar_4`: it makes
the robot slide. Only the pose used by the controller changes. In both runs the LiDAR localization runs and gives
the real position of the robot.

| Feedback: wheel odometry (`fan_odom_1`) | Feedback: LiDAR localization (`fan_lidar_5`) |
|---|---|
| ![Real robot, RViz replay: fan with the wheel odometry as feedback](documentation/real_fan_odom_1.gif) | ![Real robot, RViz replay: fan with the LiDAR localization as feedback](documentation/real_fan_lidar_5.gif) |

*Real robot, RViz replays of the recorded runs, 4× speed. Green: reference; blue: LiDAR pose (real position of the
robot); orange: wheel odometry; red: LiDAR scan. Left, the controller follows the odometry, whose thin orange path
stays inside the green reference, while the robot (blue) is pushed away. Right, the controller follows the blue path
and the odometry drifts outwards: it absorbs the corrections of the slides.*

![Real robot, fan: real path and tracking error with the wheel odometry and with the LiDAR localization as feedback](documentation/real_fan_odom_vs_lidar.png)

Between 16 and 20 s the fan makes the robot slide by about 11 cm in both runs: the gap between the LiDAR pose and the
wheel odometry jumps by that amount. The wheels do not measure it.

- **Wheel odometry as feedback**: the controller does not see the slide. It reports 7 mm RMSE while the robot stays 5
  to 15 cm away from the reference for the rest of the lap (real RMSE 98 mm).
- **LiDAR localization as feedback**: each push is seen and corrected. After the three peaks (92, 52 and 49 mm) the
  error is back below 2 cm in 3.8, 2.7 and 0.8 s. The real RMSE is 25 mm, four times smaller.

| Run (2–68 s) | Feedback | Error seen by the controller (RMSE) | Real error: RMSE / mean / max | Time with a real error > 5 cm |
|---|---|---|---|---|
| `fan_odom_1` | wheel odometry | 7 mm | 98 / 90 / 149 mm | 77 % |
| `fan_lidar_5` | LiDAR localization | 25 mm (same pose) | 25 / 19 / 92 mm | 5 % |

Real errors are measured with the LiDAR pose (there is no exact pose on the real robot). Both runs had about 128
valid LiDAR points per scan (about 250 in a clear room), so the LiDAR pose was noisier than in `fan_lidar_4`. This
explains part of the agitation of ω with the LiDAR feedback.

The table stops at 68 s. At 69–71 s, in both runs, the fan stands right in front of the robot (13 cm from the
LiDAR). It turns the robot 26° clockwise in one second, against the command, and the IMU measures it: the fan
deflects the robot (17 cm in `fan_lidar_5`). Over the whole lap, the real RMSE is 95 mm with the odometry and 44 mm with the LiDAR.

## Repository Structure

```
Robust-Nonlinear-Control-of-a-Mobile-Robot/
├── documentation/               # Research notes (French): state of the art, modeling, strategies, test plan
├── src/tb3_robust_control/      # ROS 2 package
│   ├── tb3_robust_control/      # controllers, trajectories, ROS nodes, metrics, plotting
│   ├── launch/                  # simulation.launch.py, robot.launch.py (real robot)
│   ├── robot/                   # cmd_vel_watchdog.py, to run on the robot
│   ├── config/                  # controller gains, bridge, disturbance scenarios
│   ├── worlds/                  # Gazebo worlds: furnished room (2 m x 2 m robot area), empty
│   ├── rviz/                    # RViz view
│   └── test/                    # closed-loop unit tests (no ROS needed)
├── README.md
└── LICENSE
```

## Reference

```bibtex
@misc{Rehman2025,
  author        = {Rehman, Imtiaz Ur and Labbadi, Moussa and Abadi, Amine and Voon, Lew Lew Yan},
  title         = {Finite-Time Control Based on Differential Flatness for Wheeled Mobile Robots with Experimental Validation},
  year          = {2025},
  eprint        = {2512.20229},
  archivePrefix = {arXiv}
}
```

## License

Code released under the [MIT License](LICENSE). Cited papers remain the property of their authors and publishers
and are not redistributed in this repository.
