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

## Robot Model

The TurtleBot3 Burger is a differential-drive robot. Its Dynamixel motors are driven in **velocity mode** by the
OpenCR board (the Burger motors have no torque mode), so the robot receives velocity commands $`(v, \omega)`$ and
the controllers use its **kinematic** model; they use no mass or inertia model.

**Kinematics (unicycle).** Pose $`(x, y, \theta)`$, wheel speeds $`\omega_R, \omega_L`$, wheel radius $`r`$ = 33 mm,
track $`L`$ = 160 mm:

```math
\dot{x} = v\cos\theta, \qquad \dot{y} = v\sin\theta, \qquad \dot{\theta} = \omega, \qquad
v = \frac{r}{2}\,(\omega_R + \omega_L), \qquad \omega = \frac{r}{L}\,(\omega_R - \omega_L)
```

The wheel speed limit $`|\omega_{R,L}| \le \bar{\omega}_w`$ (61 rpm, OpenCR firmware) gives the diamond
$`|v| + \frac{L}{2}|\omega| \le r\,\bar{\omega}_w`$ = 0.211 m/s, in which all commands are saturated.

**From the kinematics to the flat model.** The position $`\Gamma = (x, y)`$ is a flat output: the reference trajectory
alone gives $`\theta = \operatorname{atan2}(\dot{y}, \dot{x})`$, $`v = \|\dot{\Gamma}\|`$ and
$`\omega = (\dot{x}\ddot{y} - \dot{y}\ddot{x}) / \|\dot{\Gamma}\|^2`$. The input $`\omega`$ does not appear in
$`\dot{\Gamma} = v\,[\cos\theta,\ \sin\theta]^\top`$; it appears in the second derivative, once $`v`$ is made a state
with the new input $`\dot{v}`$ (**dynamic extension**):

```math
\ddot{\Gamma} = \dot{v}\begin{bmatrix} \cos\theta \\ \sin\theta \end{bmatrix}
+ v\,\omega\begin{bmatrix} -\sin\theta \\ \cos\theta \end{bmatrix}
= \underbrace{\begin{bmatrix} \cos\theta & -v\sin\theta \\ \sin\theta & v\cos\theta \end{bmatrix}}_{N(\theta,\,v)}
\begin{bmatrix} \dot{v} \\ \omega \end{bmatrix}, \qquad \det N = v
```

$`N`$ can only be inverted when the robot moves: at $`v = 0`$, $`\omega`$ has no effect on $`\ddot{\Gamma}`$ (handled
with a damped inverse, see [Controller Used](#controller-used-inh_smc_tuned)). Wheel slip, wind, pushes and model or
actuator errors are gathered in an additive disturbance $`\varpi`$ on $`\ddot{\Gamma}`$ (next section).

**Actuation (identified, not used by the control law).** On the real robot a command acts about $`d_a`$ = 0.21 s
after it is sent, then the velocity follows it like a first-order lag ($`T`$ = 0.09 s), measured with
`identify_robot` ([Real Robot](#real-robot)). This model is used by the optional delay predictor and by the offline
check of the controllers, not by the control law. In Gazebo, the yaw rate of the Burger can only change at about
1.2 rad/s² because the wheels slip (`offline_sim.GAZEBO_ACTUATION`).

The torque-input (Lagrange) model and the velocity-input dynamic model of Martins et al. (2008) are given for
reference in [documentation/02_modelisation_turtlebot3.md](documentation/02_modelisation_turtlebot3.md) (French);
the controllers do not use them.

## Base Method: Rehman et al. (2025)

> I. U. Rehman, M. Labbadi, A. Abadi, L. L. Y. Voon, *Finite-Time Control Based on Differential Flatness for Wheeled
> Mobile Robots with Experimental Validation*, [arXiv:2512.20229](https://arxiv.org/abs/2512.20229), 2025.

**1. Flat model** ([Robot Model](#robot-model)). With flat outputs $`\Gamma = (x, y)`$ and the disturbance
$`\varpi`$, the unicycle with dynamic extension reads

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
| `tb3_robust_control/pose_fusion.py` | `AdaptiveSmoother` and `PoseEKF` (`lidar_fusion`, below); `ScanMatch` (quality of each scan) in `lidar_localization.py` |
| `tb3_robust_control/lidar_replay.py --fusions` | offline comparison of the fusions on a recorded run |
| `test/test_pose_fusion.py` | adaptive time constant, EKF without lag, correction spread and slide followed, poor scan trusted less, heading across ±π |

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

### Large slides: relocalization of the LiDAR pose

**Problem.** The scan matching starts each scan from the pose predicted by the wheel odometry and rejects a match
that moves this pose by more than 25 cm or 17° (false matches: legs near the LiDAR, a masked scan). A larger slide
(strong wind), or one accumulated while the scans were masked (blower nozzle against the LiDAR), was then never
corrected: the prediction of every later scan carries the slide, so every later scan was rejected, with no error
message. The LiDAR pose followed the wheel odometry for the rest of the run, off by the slide. With
`feedback:=lidar`, the controller saw no error and drove the real robot along the figure-eight shifted by the slide:
in Gazebo (40 N gust, 2.4 m slide), into the wall of the room, where it stayed blocked with its wheels turning. The
safety stops did not trigger: they use the same wrong pose.

**Changes** (`lidar_localization.py`, `lidar_pose_node.py`):

1. **Relocalization**: after 3 rejected scans in a row (0.6 s), the pose is searched within 0.6 m and 34° of the
   prediction: a grid of poses is scored by the fraction of scan points within 5 cm of the map, and the 5 best are
   refined by ICP. The best pose is kept only if its median residual is below 2 cm and no other pose of the search
   matches almost as many points (no ambiguity). A warning gives the correction:
   `LiDAR pose relocalized: correction of NN cm and NN deg`.
2. **Keyframes only from good matches**: a scan becomes part of the map only if 60 % of its points lie within 5 cm
   of it (0.62 to 0.75 at worst for the accepted scans of the recorded laps). A slide of 30 cm along the motion made
   the ICP converge halfway, inside the gate; stored in the map, this wrong pose kept the localization 15 cm off.
3. **Lost localization**: if no scan is matched for 3 s even so (`lost_timeout`), an error is logged
   (`LiDAR localization lost: ...`) and the LiDAR is withdrawn (below).

**Results.** On the recorded laps (`fan_lidar_3/4/5`, `fan_odom_1`, `push_lidar_2`) no scan is rejected during the
lap: the LiDAR pose is unchanged to the millimetre. To test large slides on real scans, the odometry of the recorded
laps was made to jump at 30 s (0.35 to 0.5 m, 0.4 to 0.55 rad, 7 jumps on 3 laps):

| 5 s after the jump, gap to the replay without the jump | Before | After |
|---|---|---|
| Cases below 2 cm | 3 of 21 | 19 of 21 |
| Other cases | 6 to 51 cm (17 of the 18 above 17 cm) | 3 and 5 cm, below 2 cm 10 s after the jump |

Later in the lap the gap can grow to a few centimetres again, as after a 5 cm jump that the scan matching always
corrected: the local map depends on its history. One search takes up to 0.2 s, within the 0.2 s between two
scans. A slide beyond 0.6 m (the 40 N gust in Gazebo) is not found: the localization is reported lost and the robot
stops.

**Wheel slip and the consistency check.** The first real test of this version (blower, `feedback:=lidar`) still
stopped the robot, 8 s after the start, this time with a message:
`The LiDAR pose moved 74 % of the distance measured by the odometry`. Every scan had been matched. The pose had
been withdrawn by the check that compares the distances travelled according to the LiDAR and to the odometry,
written against a scale error (slam_toolbox shrank the path to 60 %). It judged the ratio of the distances
accumulated since the start, from 0.5 m on. When the blower holds the robot back, the wheels slip: the odometry
counts a distance the robot did not travel, and over a 2 s window the LiDAR pose moves down to 27 % of it
(`fan_lidar_5`). In the first metre of the run, one such gust was enough. Unlike a slip, a scale error shortens every
window. The pose was then withdrawn only when 3 windows of 2 s in a row (6 s) were all out of [0.8, 1.25], on the
same side. Per-window ratios of the 5 recorded laps:

| | Cumulative ratio from 0.5 m (first rule) | 3 windows in a row (second rule) |
|---|---|---|
| Recorded laps, as they are | never withdrawn | never withdrawn |
| Same laps, their 2 worst windows moved to the start | withdrawn on 2 of 5 | never withdrawn |
| Same laps, LiDAR ranges scaled by 0.6 or 0.7 | withdrawn after 6 s of motion | withdrawn after 6 s of motion |

A slip lasting 6 s or more (robot held back by the wind all that time) still cannot be told from a scale error, and
the final blower runs of 9 December 2026 had one each: the blower held the robot back for 6 s (27 to 58 % of the
odometry distance per window) and the LiDAR was withdrawn at 24 to 34 s. The slides that came later were no longer
corrected: in the filmed run (`fan_lidar_wind_versionfinale5`, withdrawn at 30.2 s) the real robot ended its lap
11 to 13 cm from its start (robot tracked in the video; 9 cm with the localization replayed offline on the scans),
while RViz, which then shows the odometry, put it back on its start. **The check now only logs a warning**
(`The LiDAR pose moved NN % of the distance measured by the odometry for 6 s: ... The LiDAR pose is kept.`, once per
episode) and the LiDAR pose stays in use; only a lost localization withdraws it. The known source of a scale error,
slam_toolbox, is no longer used; a wrong mounting or range scale is checked before the runs with `check_lidar_scale`,
and a warning that comes back all along a run without wind points to it.

**Withdrawn LiDAR: the robot keeps tracking.** A withdrawn LiDAR pose (lost localization) used to be no longer
published, and the
controller stopped the robot (`Safety stop: no odometry`): one strong gust ended the run. The published pose now
follows the wheel odometry from the last LiDAR pose (the world → odom correction is frozen) until the end of the
run. With `feedback:=lidar` the robot keeps tracking as with `feedback:=odom`: its slides are no longer corrected,
and after a lost localization (slide beyond 0.6 m) the figure-eight is shifted by that slide. The safety stops on
the tracking error and the robot area stay active, and `Safety stop: no odometry` now only means that the wheel
odometry no longer arrives (Wi-Fi). From the withdrawal on, the "true" pose of the CSV is this odometry.

### Adaptive smoothing and Kalman filter (`lidar_fusion`)

```bash
ros2 launch tb3_robust_control robot.launch.py measured_velocity:=false feedback:=lidar lidar_fusion:=ekf
```

Two other fusions of the odometry and the LiDAR pose can replace the fixed smoothing above
(`lidar_fusion:=smoother`, the default, validated on the real robot). They are in `pose_fusion.py`.

- **`adaptive`**: the time constant is set at each scan from the expected error of the scan matching, the median
  residual $`r`$ over the square root of the matched points $`n`$:
  $`\tau = \tau_0\,\sigma/\sigma_{ref}`$ with $`\sigma = r/\sqrt{n}`$, between 0.25 and 1.5 s. The reference
  $`\sigma_{ref}`$ = 0.70 mm is the median of `fan_lidar_4`, the real run made with $`\tau_0`$ = 0.5 s. With fewer
  or worse matched points, the filter is slower.
- **`ekf`**: extended Kalman filter on the pose $`X = (x, y, \theta)`$ with its covariance $`P`$, in two steps
  described below.

**EKF prediction** at each odometry message, with the increment $`u_k = o_{k-1}^{-1} \oplus o_k`$ (wheel distance
along the IMU heading):

```math
\hat{X}^{-}_k = \hat{X}_{k-1} \oplus u_k, \qquad P^{-}_k = F_k P_{k-1} F_k^\top + G_k Q_k G_k^\top
```

The noise $`Q_k`$ grows with the distance travelled (5 % along and across the motion), with the rotation (2 %)
and with time (slides that the wheels do not see: 3 mm/√s).

**EKF correction** at each accepted scan, with the LiDAR pose $`Z_k`$:

```math
\begin{aligned}
K_k &= P^{-}_k \left(P^{-}_k + R_k\right)^{-1} \\
\hat{X}_k &= \hat{X}^{-}_k + K_k\left(Z_k - \hat{X}^{-}_k\right) \\
P_k &= (I - K_k)\, P^{-}_k\, (I - K_k)^\top + K_k R_k K_k^\top
\end{aligned}
```

$`R_k`$ = (3 mm, 3 mm, 0.002 rad)², multiplied by $`(0.85/f_{in})^2`$ when a fraction $`f_{in}`$ below 0.85 of the
points matches. The weight of the LiDAR therefore grows when the robot moves and drops at rest or with a poor
scan. Each correction is applied over 0.2 s, so that it does not jump. The covariance is published with the pose
on `/lidar/odom`.

**What the recorded runs show.** At rest, the corrections of the scan matching are 2 mm and 0.06° per scan: this
is the noise of the LiDAR pose. It is the same with 103, 129 or 259 points per scan. Within a run, the scans with
a larger residual or fewer matched points do not have larger corrections. When the robot moves, the odometry adds
4 to 7 % of the distance along the motion (the wheels measure 50 cm for 47 cm) and 0.8 mm per scan across it,
always to the same side. The LiDAR mounted 2.5° off would give this lateral drift (`check_lidar_scale`).

**Offline comparison on the recorded runs** (`lidar_replay <bag> --fusions`): the pose sent to the controller is
rebuilt at each odometry message.
- *Agitation*: motion that the fusion adds to the odometry at each message, across the robot and in heading (99 %
  below). The controller turns to follow it.
- *Gap*: RMS distance to the odometry corrected by the LiDAR corrections averaged over ±0.5 s around each time (a
  non-causal reference, the best estimate without a ground truth).

| Recorded run (points per scan) | raw LiDAR pose | `smoother` 0.5 s | `adaptive` | `ekf` |
|---|---|---|---|---|
| `bag_nominal_1` (259): agitation across / heading, gap | – | 0.56 mm / 0.41 mrad, 3.9 mm | 0.56 mm / 0.43 mrad, 4.3 mm | 0.57 mm / 0.35 mrad, 4.0 mm |
| `fan_lidar_3` (103) | 9.9 mm / 4.8 mrad, 5.2 mm | 1.16 mm / 0.54 mrad, 5.8 mm | 0.84 mm / 0.41 mrad, 7.8 mm | 1.17 mm / 0.46 mrad, 6.1 mm |
| `fan_lidar_5` (129) | 8.9 mm / 6.2 mrad, 5.7 mm | 1.29 mm / 0.94 mrad, 8.6 mm | 1.16 mm / 0.96 mrad, 9.8 mm | 1.30 mm / 0.86 mrad, 9.0 mm |
| `fan_odom_1` (127) | 9.2 mm / 5.8 mrad, 5.5 mm | 1.36 mm / 0.76 mrad, 8.6 mm | 1.00 mm / 0.66 mrad, 10.3 mm | 1.41 mm / 0.57 mrad, 9.1 mm |

All three fusions divide the agitation of the raw pose by about 7. The adaptive smoothing chose a longer time
constant on these runs (0.64 to 1.02 s on average), so it is calmer but later. A fixed time constant equal to that
average gives nearly the same result (for example `fan_lidar_3`: 0.84 mm and 7.8 mm adaptive, 0.85 mm and 7.7 mm
with a fixed 0.9 s). Following the scan quality brings nothing more, which matches the noise measured above. The EKF
behaves like the fixed smoothing, with 9 to 25 % less heading agitation and a gap larger by 3 to 6 %.

**Closed loop in Gazebo** (ground truth), 20 N gust at t = 70 s, one run per fusion:

```bash
ros2 launch tb3_robust_control simulation.launch.py controller:=inh_smc_tuned feedback:=lidar \
  scenario:=wind_gust duration:=100 lidar_fusion:=ekf
```

| Fusion | RMSE before the gust (5–70 s) | RMSE, whole run | Back below 1 cm, after the gust starts | Largest error of the fused pose | Mean \|dω/dt\| before the gust |
|---|---|---|---|---|---|
| `smoother` 0.5 s (default) | 8.9 mm | 52.5 mm | 10.6 s | 156 mm | 0.111 rad/s² |
| `smoother` 0.25 s | 6.3 mm | 47.5 mm | 6.6 s | 98 mm | 0.150 rad/s² |
| `adaptive` | 4.9 mm | 52.5 mm | 6.7 s | 119 mm | 0.140 rad/s² |
| `ekf` | 5.4 mm | 52.5 mm | 6.8 s | 156 mm | 0.122 rad/s² |

In Gazebo the two new fusions track better than the fixed 0.5 s smoothing (about 5 mm instead of 9 mm before the
gust) and come back about 4 s sooner after it. A fixed 0.25 s smoothing does about as well but agitates ω the most.
The EKF gives the best compromise: 5.4 mm with 10 % more agitation. During the 2 s gust itself, every fusion lags
the real slide by 10 to 16 cm: the LiDAR sees the slide, but each correction is spread out. These are single runs.

**Conclusion.** The default stays `smoother` 0.5 s, validated on the real robot. On the recorded real runs the EKF
gives the same pose with a slightly calmer heading, and in Gazebo it tracks better: `lidar_fusion:=ekf` is the one
to try next on the real robot (same leaf-blower run as `fan_lidar_5`). The adaptive smoothing is not worth it: on the real
robot, the quality of a scan does not predict the noise of its LiDAR pose.

### Real-robot comparison: leaf blower with the wheel odometry vs the LiDAR localization

```bash
# controller on the wheel odometry; the LiDAR localization only measures the real position
ros2 launch tb3_robust_control robot.launch.py measured_velocity:=false lidar:=true record:=true \
  run_name:=odom_only
# controller on the LiDAR localization
ros2 launch tb3_robust_control robot.launch.py measured_velocity:=false feedback:=lidar record:=true \
  run_name:=fan_lidar_wind_versionfinale5
```

Two runs of 9 December 2026 (CSV, JSON and bag in `results/`). A person blows on the robot with a cordless leaf
blower, moving around it. The blower makes the robot slide by up to 20 cm and turns it by up to 53°, against the
command. Only the pose used by the controller changes. Under each heading, the curves of the run: path, position,
heading and x/y errors measured with the LiDAR pose, and the velocity commands against the reference.

> **Correction (found after the runs).** In both runs the consistency check of the time withdrew the LiDAR pose
> when the blower held the robot back for 6 s: at 34.0 s in `odom_only`, at 30.2 s in
> `fan_lidar_wind_versionfinale5` (the check now only warns, see "Wheel slip and the consistency check"). From then
> on, the "LiDAR pose" of the CSV and of the curves below is the wheel odometry from the last LiDAR pose: it no
> longer shows the slides, and in the LiDAR run the controller was driven by it. The real errors of the table below
> come from the LiDAR localization replayed offline on the scans of the bag, without the withdrawal. On the filmed
> run this replay follows the robot tracked in the video within 10 mm (median).

**Feedback: wheel odometry (`odom_only`)**

![Real robot, leaf blower with the wheel odometry as feedback: path, errors and velocity commands](documentation/real_odom_only_results.png)

*The gap between the LiDAR pose (blue) and the wheel odometry (orange) is the slide caused by the blower: 21 cm at
20 s. The controller never sees it. From 34.0 s the blue curve is the odometry (LiDAR withdrawn, gap frozen at 7 cm);
replayed offline, the localization puts the real robot 32 cm from its start at the end of the lap. It only sees the rotations, measured by the
IMU that gives the heading of the odometry: +45° at 12 s and −52° at 54 s, both against the ω command. Each one takes
the robot away from the reference, as the controller sees it too (up to 30 cm at 57 s). From 68 s the controller
drives backwards to get back to the reference (v < 0).*

**Feedback: LiDAR localization (`fan_lidar_wind_versionfinale5`)**

![Real robot, leaf blower with the LiDAR localization as feedback: path, errors and velocity commands](documentation/real_fan_lidar_wind_versionfinale5_results.png)

*From 6 s the robot slides by 20 cm (gap to the wheel odometry) and turns by 53°: peak of 219 mm at 9.4 s, back
below 2 cm 6.3 s later, corrected with the LiDAR. At 24–28 s the blower holds the robot back: the wheels turn, the
robot hardly moves (27 to 58 % of the odometry distance per 2 s window), and the LiDAR pose is withdrawn at 30.2 s.
From then on the blue curve is the wheel odometry from the last LiDAR pose (constant gap to the orange curve), and
the controller is driven by it: the slide back at 27–30 s, the 43° turn at 39 s and the later gusts are no longer
corrected. The error below 2 cm after 48 s is the error of the odometry; replayed offline, the localization puts the
real error up to 35 cm after 30 s and the robot 9 cm from its start at the end (video: 11 to 13 cm).*

![Real robot, leaf blower: real path and tracking error with the wheel odometry and with the LiDAR localization as feedback](documentation/real_odom_only_vs_lidar_vf5.png)

*Curves after 34.0 s (`odom_only`) and 30.2 s (LiDAR run): wheel odometry, not the real position (LiDAR withdrawn).*

- **Wheel odometry as feedback**: the slides are never seen. The real error stays above 5 cm for 86 % of the lap
  (real RMSE 247 mm, up to 49 cm), and the robot ends the lap 32 cm from its start.
- **LiDAR localization as feedback, until 30.2 s**: the first slide (20 cm and 53°) is seen and corrected, back
  below 2 cm in 6.3 s. After the withdrawal the robot is driven by the odometry like in `odom_only`: real error up to
  35 cm, and the robot ends the lap 11 to 13 cm from its start (video) while RViz shows it back on it.

| Run (2–75 s) | Feedback | Error seen by the controller (RMSE) | Real error: RMSE / mean / max | Time with a real error > 5 cm | Real distance to the start at the end |
|---|---|---|---|---|---|
| `odom_only` | wheel odometry | 108 mm | 247 / 214 / 489 mm | 86 % | 32 cm |
| `fan_lidar_wind_versionfinale5` | LiDAR until 30.2 s, then odometry | 84 mm | 141 / 111 / 346 mm | 67 % | 9 cm (video: 11–13 cm) |

Real errors: the LiDAR localization replayed offline on the scans of each bag (every scan matched, none rejected),
as there is no exact pose on the real robot; both runs had about 270 valid LiDAR points per scan. The blower is
held by hand, so the gusts are not the same in the two runs. These two runs do not show what the LiDAR feedback does
over a whole lap: they must be redone with the current version, which keeps the LiDAR pose.

#### Filmed run: `fan_lidar_wind_versionfinale5`

The LiDAR run above was filmed. Below, the video (left) is synchronized with an RViz replay of the data recorded
during the run (right: real LiDAR scans and robot transforms from the bag, with the reference and the paths of the
run). The clock at the top right is the run time. 4× speed
([real-time video with sound](documentation/real_fan_lidar_wind_versionfinale5_video.mp4)). RViz: green: reference;
blue: LiDAR pose (real position of the robot, used by the controller); orange: wheel odometry alone (not used); red:
LiDAR scan (the blower appears in it when it comes close).

![Real robot, leaf blower with the LiDAR localization as feedback: video and synchronized RViz replay](documentation/real_fan_lidar_wind_versionfinale5_video.gif)

*The blower episodes of the curves above: the slide and the 53° turn from 6 s, corrected with the LiDAR; the
blower holding the robot back at 24–28 s; the 43° turn at 39 s. From 30.2 s (LiDAR withdrawn) the blue path is the
wheel odometry from the last LiDAR pose: it comes back on the green reference while the filmed robot does not, and
it ends on the start while the robot stops 11 to 13 cm away from it (compare the start and the end of the video).*

**How the videos are synchronized.** The phone videos carry no usable timestamp. The robot is tracked in the video
(dark blob; the motion of the camera is compensated with ORB features and a homography of the floor), and its start
and its stop are matched with the wheel odometry of the bag: the robot starts moving 0.14 s after the first command
and stops at t = 75.3 s. The start and the stop give the same offset within 0.02 s. The video of the next section is
synchronized the same way; in both, the blower or the foot appears at the same time in the two panels.

### Real-robot example: pushes with the foot, LiDAR localization as feedback

```bash
ros2 launch tb3_robust_control robot.launch.py measured_velocity:=false feedback:=lidar record:=true \
  run_name:=push_lidar_2
```

The robot tracks the figure-eight with `inh_smc_tuned` and the LiDAR localization as feedback (smoothed over
0.5 s, the default `lidar_fusion:=smoother`). During the lap a person pushes it with the foot five times, from
different sides: short pushes of about half a second that make it slide by 4 to 6 cm. The wheels do not measure
such a slide; the LiDAR does.

![Real robot, pushes with the foot and LiDAR feedback: video and synchronized RViz replay](documentation/real_push_lidar_2_video.gif)

*4× speed ([real-time video with sound](documentation/real_push_lidar_2_video.mp4)), synchronized as above. RViz:
green: reference; blue: LiDAR pose used by the controller; orange: wheel odometry alone (not used), which drifts away
from the real path at each slide; red: LiDAR scan, where the legs and the foot appear when they come close.*

**How the pushes are found.** The video shows each contact. In the recorded bag (`record:=true`), each push is a
jump of the gap between the LiDAR pose and the wheel odometry: the slide the wheels do not measure. The LiDAR also
sees the foot 20 to 25 cm away, and the IMU measures a rotation that the command did not ask for.

| Push | Time | Side of the foot | Slide seen by the LiDAR | Error at the push → peak | Back below 2 cm |
|---|---|---|---|---|---|
| 1 | 3.7–4.1 s | right | 6 cm | 7 → 28 mm | 2.2 s after the push |
| 2 | 18.6–19.4 s | left | 5–6 cm | 8 → 26 mm | 1.1 s after the push |
| 3 | 35.9–36.6 s | rear right | 5 cm | 31 → 18 mm: the push brings the robot back toward the reference | at 36.6 s, then 20 to 27 mm until 40 s |
| 4 | 53.9–54.5 s | front | 5–6 cm | 11 → 55 mm | not yet: 28 mm when push 5 comes, 3 s later |
| 5 | 57.7–58.1 s | right | 4 cm | 28 → 40 mm | 2.1 s after the push (60.2 s) |

![Real robot, pushes with the foot and LiDAR feedback: path and tracking error](documentation/real_push_lidar_2.png)

*Left: real path (LiDAR pose), wheel odometry and reference; circles: start of each push. Right: tracking error;
grey bands: pushes; hatched: legs near the LiDAR before push 3, without contact.*

- **Each push is seen and corrected.** The error peaks 0.6 to 1.3 s after the foot leaves (pushes 1, 2, 4 and 5):
  the smoothing shows a slide about 0.3 s late, and the robot responds about 0.25 s after a command. The error is
  then back below 2 cm 1.1 to 2.2 s after the push, except after push 4 (largest error, 55 mm), which push 5
  interrupts.
- **Legs near the LiDAR are a disturbance too.** Before push 3 (33.2–35.8 s), the video shows the person walking up
  to the robot without touching it. Yet the LiDAR pose moves about 5 cm away from the odometry and the error seen
  by the controller rises from 11 to 41 mm: the legs move 50 cm from the LiDAR, and their points pull the scan
  matching. Over this interval the filmed robot follows the odometry more closely than the LiDAR pose: this "slide"
  is an error of the localization, which the controller followed. The scan matching has no protection against
  moving objects; people should stay away from the robot during a LiDAR run.
- **Away from the pushes the error stays at 15 mm on average** (RMSE 16 mm), with peaks of 29 and 34 mm in the turns
  of the two loops of the figure-eight (16 s and 65 s). Pushes 1 and 2 therefore hardly stand out from the normal
  tracking; pushes 4 and 5 do.
- **The wheel odometry misses the slides.** The odometry drifts up to 16 cm away from the real path (at 27 s,
  slides and its own drift together). It is not used here. With the odometry as feedback, the robot would have stayed
  off the reference after each slide, as in `odom_only` above. Pushes with the foot cannot be repeated exactly, so
  no odometry run was made for this comparison.

| Run (2–75 s) | Feedback | RMSE | Mean | Max | Time with an error > 5 cm | Safety stop |
|---|---|---|---|---|---|---|
| `push_lidar_2` | LiDAR localization (smoothed) | 19.5 mm | 16.7 mm | 55 mm | 1.6 % | none |

Errors are measured with the LiDAR pose, which is also the pose used by the controller (there is no exact pose on
the real robot). The scans had about 158 valid points each (about 250 in a clear room).

**All the curves of the run** (same panels as for the leaf blower runs above):

![Real robot, pushes with the foot and LiDAR feedback: path, errors and velocity commands](documentation/real_push_lidar_2_results.png)

*Each push turns the robot by 9 to 20° (heading error), and the ω command moves 0.22 to 0.29 rad/s away from the
reference to turn it back. Hatched: the legs near the LiDAR before push 3.*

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
├── results/                     # real-robot runs: CSV and JSON logs, recorded bags (record:=true)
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
