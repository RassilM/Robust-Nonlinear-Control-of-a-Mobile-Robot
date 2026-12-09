"""Trajectory tracking on the real TurtleBot3 (no Gazebo).

On the robot (Raspberry Pi), start the TurtleBot3 driver and the velocity watchdog first:
    ros2 launch turtlebot3_bringup robot.launch.py
    python3 cmd_vel_watchdog.py      # stops the robot if the Wi-Fi drops
Then on the PC (same ROS_DOMAIN_ID, same network):
    ros2 launch tb3_robust_control robot.launch.py controller:=inh_smc_tuned

The reference starts where the robot stands when this launch starts (its first odometry pose
is the start of the reference), so the robot needs a free circle of about 1 m around it for
the figure-eight. The run stops by itself when the tracking error exceeds `max_error` or when
the robot leaves the robot area, or when the odometry is lost for 0.5 s (Wi-Fi); Ctrl+C stops
the robot at any time. With safety:=false none of these stops the run: without odometry the robot
is held still until it comes back.
Only software disturbances can be injected (actuator, sensor): the scenarios with a force
(`wind.*`) need Gazebo; push the robot by hand or use a fan instead. The wheel odometry and the
IMU do not see the robot slide. With `lidar:=true`, lidar_pose_node matches every LiDAR scan
with the previous ones, starting from the odometry: this pose is logged as the true pose
(x_true, ...), so pushes and wind are measured; with `feedback:=lidar` the controller also uses
it, so it can correct them.

Run `ros2 launch tb3_robust_control robot.launch.py --show-args` for all arguments.
"""

import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from datetime import datetime

from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch_ros.actions import Node
from tb3_robust_control.pose_fusion import FUSIONS
from tb3_robust_control.trajectories import make_trajectory
import yaml

ARGUMENTS = [
    ('controller', 'inh_smc_tuned', 'inh_smc_tuned (fast return after a disturbance) | inh_smc '
     '(Rehman et al. 2025, paper gains) | fbsmc | kanayama'),
    ('trajectory', 'figure8', 'figure8 | circle | lissajous'),
    ('scenario', 'nominal', 'software disturbances only: nominal | actuator_disturbance | '
     'sensor_noise | model_mismatch | path to a YAML file'),
    ('duration', '75.0', 'tracking duration [s] (one figure-eight lap = 75 s)'),
    ('nu_max', '', 'inh_smc*: bound on the correction of the controller [m/s^2], which limits the '
     'yaw rate used to come back after a disturbance (default: config/controllers.yaml, 0.03 for '
     'inh_smc_tuned, none for inh_smc; 0 = no bound)'),
    ('measured_velocity', 'true', 'flatness controllers (inh_smc*, fbsmc): use the velocity measured '
     'by the odometry (true) or the commanded one (false, better when the odometry is noisy)'),
    ('lidar', 'false', 'LiDAR localization (scan matching): pose that sees the robot slide, logged '
     'as the true pose'),
    ('lidar_yaw', '0.0', 'extra yaw of the LiDAR on the robot [rad] if it is mounted rotated '
     '(measured with check_lidar_scale)'),
    ('lidar_smoothing', '0.5', 'time constant [s] smoothing the jumps of the LiDAR pose at each '
     'scan (0 = none; raw jumps make the robot oscillate with feedback:=lidar)'),
    ('lidar_fusion', 'smoother', 'fusion of the odometry and the LiDAR pose: smoother (fixed '
     'lidar_smoothing) | adaptive (time constant following the quality of each scan) | ekf '
     '(Kalman filter odometry + IMU + LiDAR)'),
    ('feedback', 'odom', 'pose used by the controller: odom (wheels + IMU) | lidar (LiDAR '
     'localization, implies lidar:=true)'),
    ('predictor', 'false', 'delay predictor: control the pose the robot will have when the '
     'command acts (the real robot responds about 0.24 s after a command), not the measured one'),
    ('predictor_delay', '0.24', 'delay predictor: total delay command -> measured pose [s] '
     '(identify_robot)'),
    ('max_error', '0.3', 'safety: stop when the measured tracking error exceeds this value [m]'),
    ('zone_margin', '0.2', 'safety: stop when the robot leaves the robot area by more than this [m]'),
    ('safety', 'true', 'false: no safety stop (tracking error, robot area, lost odometry); without '
     'odometry for 0.5 s the robot is held still until it comes back. Ctrl+C and the watchdog on '
     'the robot remain'),
    ('watchdog', 'true', 'send the commands through the watchdog running on the robot '
     '(/cmd_vel_watchdog); false = directly on /cmd_vel as TwistStamped (Jazzy driver only, no '
     'protection against Wi-Fi loss)'),
    ('record', 'false', 'record /scan, /odom, /imu, /tf, /tf_static and the commands in a rosbag '
     '(<log_dir>/<run_name>_<date>_bag), e.g. to tune the LiDAR SLAM offline'),
    ('rviz', 'true', 'start RViz'),
    ('plot', 'false', 'open result curves and save a PNG when tracking finishes'),
    ('log_dir', '~/rnc_results', 'directory of the CSV/JSON run logs'),
    ('run_name', '', 'file name of the run logs (default: <date>_<controller>_<trajectory>_<scenario>)'),
    ('params_file', '', 'controller parameters (default: config/controllers.yaml)'),
]


def launch_setup(context):
    arg = {name: context.launch_configurations[name] for name, _, _ in ARGUMENTS}
    pkg = get_package_share_directory('tb3_robust_control')

    scenario = arg['scenario']
    scenario_file = scenario if scenario.endswith('.yaml') else os.path.join(
        pkg, 'config', 'scenarios', scenario + '.yaml')
    if not os.path.isfile(scenario_file):
        raise RuntimeError(f"scenario '{scenario}' not found")
    with open(scenario_file) as f:
        disturbances = (yaml.safe_load(f) or {}).get('disturbance_injector', {}).get(
            'ros__parameters', {}) or {}
    if disturbances.get('wind.enabled', False):
        raise RuntimeError(f"scenario '{scenario}' applies a force (wind.*), which only exists in "
                           'Gazebo. On the real robot, push it or use a fan.')
    scenario_name = os.path.splitext(os.path.basename(scenario_file))[0]

    params_file = arg['params_file'] or os.path.join(pkg, 'config', 'controllers.yaml')
    with open(params_file) as f:
        cfg = yaml.safe_load(f)['tracking_controller']['ros__parameters']
    zone = cfg.get('zone', {})
    traj = make_trajectory(arg['trajectory'], center_x=zone.get('center_x', 0.0),
                           center_y=zone.get('center_y', 0.0),
                           **cfg.get('trajectory_params', {}).get(arg['trajectory'], {}))
    xs, ys, yaws = traj.start_pose()
    radius = max(math.hypot(r.x - xs, r.y - ys) for r in
                 (traj.sample(traj.period * k / 400) for k in range(400)))

    # Commands go through the watchdog running on the robot, which converts them to the type of
    # the TurtleBot3 driver (Twist on Humble, TwistStamped on Jazzy)
    cmd_out = '/cmd_vel_watchdog' if arg['watchdog'].lower() == 'true' else '/cmd_vel'
    overrides = {}
    if arg['controller'] in ('inh_smc', 'inh_smc_tuned', 'fbsmc'):
        overrides[f"gains.{arg['controller']}.use_measured_velocity"] = \
            arg['measured_velocity'].lower() == 'true'
    if arg['nu_max'] and arg['controller'] in ('inh_smc', 'inh_smc_tuned'):
        overrides[f"gains.{arg['controller']}.nu_max"] = float(arg['nu_max'])
    if arg['feedback'] not in ('odom', 'lidar'):
        raise RuntimeError("feedback must be 'odom' or 'lidar'")
    if arg['lidar_fusion'] not in FUSIONS:
        raise RuntimeError(f"lidar_fusion must be one of {', '.join(FUSIONS)}")
    lidar = arg['lidar'].lower() == 'true' or arg['feedback'] == 'lidar'
    safety = arg['safety'].lower() == 'true'
    spawn = {'spawn_x': xs, 'spawn_y': ys, 'spawn_yaw': yaws}
    actions = [
        LogInfo(msg=(f"[tb3_robust_control] REAL ROBOT: controller={arg['controller']} "
                     f"trajectory={arg['trajectory']} scenario={scenario_name} "
                     f"duration={arg['duration']} s feedback={arg['feedback']} lidar={lidar} "
                     + (f"lidar_fusion={arg['lidar_fusion']} " if lidar else '') +
                     f"predictor={arg['predictor']}"
                     + (f" nu_max={arg['nu_max']}" if arg['nu_max'] else '') + '. '
                     + ('' if safety else 'SAFETY STOPS OFF (safety:=false): keep a hand on '
                        'Ctrl+C. ') +
                     'The reference starts at the current pose of the robot and stays within '
                     f'{radius:.2f} m of it. Ctrl+C stops the robot.')),
        Node(package='tb3_robust_control', executable='disturbance_node', output='screen',
             parameters=[scenario_file, {
                 'use_sim_time': False, 'cmd_out_topic': cmd_out,
                 'feedback': arg['feedback'],
                 'anchor_odom': True,
                 # with the LiDAR, world -> odom comes from lidar_pose_node
                 'publish_world_tf': not lidar, **spawn}]),
        Node(package='tb3_robust_control', executable='controller_node', output='screen',
             parameters=[params_file, {
                 'use_sim_time': False,
                 'applied_cmd_topic': cmd_out,   # nothing on the PC subscribes to /cmd_vel
                 # no motion capture on the real robot: the LiDAR pose is logged as the true pose
                 'ground_truth_topic': '/lidar/odom',
                 'controller': arg['controller'],
                 'trajectory': arg['trajectory'],
                 'duration': float(arg['duration']),
                 'scenario': scenario_name,
                 'start_delay': 4.0 if lidar else 3.0,
                 'publish_robot_tf': False,    # base_footprint is placed by the robot driver
                 'log_dir': arg['log_dir'],
                 'run_name': arg['run_name'],
                 'plot_results': arg['plot'].lower() == 'true',
                 'safety.max_error': float(arg['max_error']) if safety else 0.0,
                 'safety.zone_margin': float(arg['zone_margin']) if safety else -1.0,
                 'safety.odom_timeout': 0.5,
                 'safety.no_odometry': 'stop' if safety else 'wait',
                 'predictor.delay': float(arg['predictor_delay'])
                 if arg['predictor'].lower() == 'true' else 0.0,
                 **overrides,
             }]),
    ]
    if lidar:
        actions.append(Node(package='tb3_robust_control', executable='lidar_pose_node',
                            output='screen',
                            parameters=[{**spawn, 'lidar_yaw': float(arg['lidar_yaw']),
                                         'smoothing': float(arg['lidar_smoothing']),
                                         'fusion': arg['lidar_fusion']}]))
    if arg['record'].lower() == 'true':
        bag = os.path.join(os.path.expanduser(arg['log_dir']),
                           f"{arg['run_name'] or 'run'}_{datetime.now().strftime('%Y%m%d_%H%M%S')}_bag")
        actions += [
            LogInfo(msg=f'[tb3_robust_control] recording {bag}'),
            ExecuteProcess(cmd=['ros2', 'bag', 'record', '-o', bag, '/scan', '/odom', '/imu',
                                '/tf', '/tf_static', '/joint_states', cmd_out], output='log'),
        ]
    if arg['rviz'].lower() == 'true':
        actions.append(Node(package='rviz2', executable='rviz2', output='log',
                            arguments=['-d', os.path.join(pkg, 'rviz', 'tracking.rviz')]))
    return actions


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(name, default_value=default, description=desc)
         for name, default, desc in ARGUMENTS] + [OpaqueFunction(function=launch_setup)])
