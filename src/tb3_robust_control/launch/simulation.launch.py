"""Trajectory tracking simulation: Gazebo + TurtleBot3 Burger + controller + disturbances.

Example:
    ros2 launch tb3_robust_control simulation.launch.py controller:=inh_smc \
        trajectory:=figure8 scenario:=wind_gust world:=room

Run `ros2 launch tb3_robust_control simulation.launch.py --show-args` for all arguments.
"""

import atexit
import math
import os
import re
import shutil
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            ExecuteProcess, IncludeLaunchDescription, LogInfo, OpaqueFunction,
                            RegisterEventHandler, SetEnvironmentVariable, Shutdown)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from tb3_robust_control.simulation_session import SimulationSession
from tb3_robust_control.trajectories import make_trajectory
import yaml

ARGUMENTS = [
    ('controller', 'inh_smc', 'inh_smc (Rehman et al. 2025, paper gains) | inh_smc_tuned (fast return '
     'after a disturbance) | fbsmc | kanayama'),
    ('trajectory', 'figure8', 'figure8 | circle | lissajous'),
    ('world', 'room', 'room (furnished bedroom with a free 2 m x 2 m robot area) | empty | path to an SDF '
     'world named rnc_world'),
    ('scenario', 'nominal', 'name of a file in config/scenarios (without .yaml) or a path to a YAML file'),
    ('duration', '180.0', 'tracking duration [s]'),
    ('gui', 'true', 'start the Gazebo GUI'),
    ('nvidia_gpu', 'auto', 'render the Gazebo GUI and RViz on the NVIDIA GPU of hybrid laptops (PRIME '
     'offload): auto (if nvidia-smi is found) | true | false'),
    ('rviz', 'true', 'start RViz'),
    ('plot', 'false', 'open result curves and save a PNG when tracking finishes'),
    ('x0', '0.0', 'initial x offset of the robot from the start of the reference [m]'),
    ('y0', '0.0', 'initial y offset of the robot from the start of the reference [m]'),
    ('yaw0', '0.0', 'initial heading offset of the robot from the reference heading [rad]'),
    ('feedback', 'ground_truth', 'pose used by the controller: ground_truth (motion-capture-like) '
     '| odom (wheel odometry, drifts like on the real robot) | lidar (LiDAR scan matching, as on '
     'the real robot with feedback:=lidar)'),
    ('lidar_keyframes', '10', 'feedback:=lidar: number of keyframes of the local map'),
    ('lidar_smoothing', '0.5', 'feedback:=lidar: time constant [s] smoothing the jumps of the '
     'LiDAR pose at each scan (0 = none)'),
    ('lidar_fusion', 'smoother', 'feedback:=lidar: fusion of the odometry and the LiDAR pose: '
     'smoother (fixed lidar_smoothing) | adaptive (time constant following the quality of each '
     'scan) | ekf (Kalman filter odometry + IMU + LiDAR)'),
    ('wheel_friction', '1.0', 'wheel/floor friction coefficient (lower = more slip)'),
    ('saturation', 'diamond', 'diamond (wheel-speed limits) | box (as in the paper) | none'),
    ('log_dir', '~/rnc_results', 'directory of the CSV/JSON run logs'),
    ('run_name', '', 'file name of the run logs (default: <date>_<controller>_<trajectory>_<scenario>)'),
    ('auto_shutdown', 'false', 'stop everything at the end of the run (batch experiments)'),
    ('params_file', '', 'controller parameters (default: config/controllers.yaml)'),
    ('predictor', 'false', 'delay predictor: control the pose the robot will have when the '
     'command acts (useful with a delayed actuation, e.g. scenario:=real_robot_delay)'),
    ('predictor_delay', '0.21', 'delay predictor: delay of the commands [s] (no measurement delay '
     'in Gazebo)'),
]

CASTER_FRICTION = """
          <friction><ode><mu>0.01</mu><mu2>0.01</mu2></ode></friction>"""

GROUND_TRUTH_PLUGIN = """
    <plugin filename="gz-sim-odometry-publisher-system"
            name="gz::sim::systems::OdometryPublisher">
      <odom_frame>world</odom_frame>
      <robot_base_frame>base_footprint</robot_base_frame>
      <odom_topic>/ground_truth/odom</odom_topic>
      <tf_topic>/ground_truth/tf</tf_topic>
      <odom_publish_frequency>50</odom_publish_frequency>
      <dimensions>2</dimensions>
    </plugin>
"""


def robot_sdf(tb3_share: str, wheel_friction: float) -> str:
    """Prepare the Burger model with wheel friction and ground-truth odometry.

    The caster rolls with near-zero friction.
    """
    with open(os.path.join(tb3_share, 'models', 'turtlebot3_burger', 'model.sdf')) as f:
        sdf = f.read()
    sdf = re.sub(r'<mu>[^<]*</mu>', f'<mu>{wheel_friction}</mu>', sdf)
    sdf = re.sub(r'<mu2>[^<]*</mu2>', f'<mu2>{wheel_friction}</mu2>', sdf)
    caster = sdf.index('caster_back_link')
    surface = sdf.index('<surface>', caster) + len('<surface>')
    sdf = sdf[:surface] + CASTER_FRICTION + sdf[surface:]
    end = sdf.rindex('</model>')
    sdf = sdf[:end] + GROUND_TRUTH_PLUGIN + sdf[end:]
    path = os.path.join(tempfile.gettempdir(), f'tb3_robust_control_burger_{os.getpid()}.sdf')
    with open(path, 'w') as f:
        f.write(sdf)
    return path


def gpu_environment(mode: str) -> dict:
    """Select PRIME render offload on hybrid laptops.

    Rendering on the integrated GPU slows the simulation down (real-time factor ~0.3 instead of 1).
    """
    if mode == 'false' or (mode == 'auto' and shutil.which('nvidia-smi') is None):
        return {}
    return {'__NV_PRIME_RENDER_OFFLOAD': '1', '__GLX_VENDOR_LIBRARY_NAME': 'nvidia'}


def camera_command(cx: float, cy: float, env: dict) -> ExecuteProcess:
    """Move the Gazebo camera above the south-west corner of the robot area.

    Retry until the GUI is ready.
    """
    x, y, z = cx - 2.0, cy - 3.0, 4.5
    yaw = math.atan2(cy - y, cx - x)
    pitch = math.atan2(z, math.hypot(cx - x, cy - y))
    qw, qx = math.cos(yaw / 2) * math.cos(pitch / 2), -math.sin(yaw / 2) * math.sin(pitch / 2)
    qy, qz = math.cos(yaw / 2) * math.sin(pitch / 2), math.sin(yaw / 2) * math.cos(pitch / 2)
    req = (f'pose: {{position: {{x: {x}, y: {y}, z: {z}}}, '
           f'orientation: {{x: {qx:.5f}, y: {qy:.5f}, z: {qz:.5f}, w: {qw:.5f}}}}}')
    script = ('for i in $(seq 1 60); do gz service -s /gui/move_to/pose --reqtype gz.msgs.GUICamera '
              f"--reptype gz.msgs.Boolean --timeout 2000 --req '{req}' | grep -q 'data: true' "
              '&& exit 0; sleep 1; done')
    return ExecuteProcess(cmd=['bash', '-c', script], additional_env=env, output='log')


def reference_start_pose(params_file: str, trajectory: str):
    """Start pose of the reference, computed like the controller node does."""
    with open(params_file) as f:
        cfg = yaml.safe_load(f)['tracking_controller']['ros__parameters']
    zone = cfg.get('zone', {})
    params = cfg.get('trajectory_params', {}).get(trajectory, {})
    return make_trajectory(trajectory, center_x=zone.get('center_x', 0.0),
                           center_y=zone.get('center_y', 0.0), **params).start_pose()


def launch_setup(context):
    arg = {name: context.launch_configurations[name] for name, _, _ in ARGUMENTS}
    pkg = get_package_share_directory('tb3_robust_control')
    tb3 = get_package_share_directory('turtlebot3_gazebo')
    ros_gz_sim = get_package_share_directory('ros_gz_sim')
    use_gui = arg['gui'].lower() == 'true'

    scenario = arg['scenario']
    scenario_file = scenario if scenario.endswith('.yaml') else os.path.join(
        pkg, 'config', 'scenarios', scenario + '.yaml')
    if not os.path.isfile(scenario_file):
        available = sorted(f[:-5] for f in os.listdir(os.path.join(pkg, 'config', 'scenarios')))
        raise RuntimeError(f"scenario '{scenario}' not found. Available: {available}")
    scenario_name = os.path.splitext(os.path.basename(scenario_file))[0]
    params_file = arg['params_file'] or os.path.join(pkg, 'config', 'controllers.yaml')
    world = arg['world'] if arg['world'].endswith('.sdf') else os.path.join(
        pkg, 'worlds', arg['world'] + '.sdf')
    if not os.path.isfile(world):
        raise RuntimeError(f"world '{arg['world']}' not found (use room, empty or a .sdf path)")
    # The robot is spawned at the start pose of the reference (plus an optional offset)
    xs, ys, yaws = reference_start_pose(params_file, arg['trajectory'])
    x0, y0 = xs + float(arg['x0']), ys + float(arg['y0'])
    yaw0 = math.atan2(math.sin(yaws + float(arg['yaw0'])), math.cos(yaws + float(arg['yaw0'])))

    session = SimulationSession()
    atexit.register(session.close)

    actions = [
        SetEnvironmentVariable('GZ_PARTITION', session.partition),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(tb3, 'models')),
        # Gazebo transport on the loopback interface: the simulation keeps running if the
        # network (Wi-Fi) drops
        SetEnvironmentVariable('GZ_IP', '127.0.0.1'),
        # Gazebo server run as a ROS node: it stops cleanly with the launch
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(ros_gz_sim, 'launch', 'gz_server.launch.py')),
            launch_arguments={'world_sdf_file': world, 'verbosity_level': '2'}.items()),
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-world', 'rnc_world', '-name', 'burger',
                        '-file', robot_sdf(tb3, float(arg['wheel_friction'])),
                        '-x', str(x0), '-y', str(y0), '-z', '0.01', '-Y', str(yaw0)]),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             parameters=[{'config_file': os.path.join(pkg, 'config', 'bridge.yaml')}]),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'use_sim_time': True, 'robot_description': open(
                 os.path.join(tb3, 'urdf', 'turtlebot3_burger.urdf')).read()}]),
        # The wheel odometry frame starts at the spawn pose of the robot
        Node(package='tf2_ros', executable='static_transform_publisher',
             parameters=[{'use_sim_time': True}],
             arguments=['--x', str(x0), '--y', str(y0), '--yaw', str(yaw0),
                        '--frame-id', 'world', '--child-frame-id', 'odom']),
        Node(package='tb3_robust_control', executable='disturbance_node', output='screen',
             parameters=[scenario_file, {'use_sim_time': True, 'feedback': arg['feedback'],
                                         'spawn_x': x0, 'spawn_y': y0, 'spawn_yaw': yaw0}]),
    ]
    if arg['feedback'] == 'lidar':
        # Same LiDAR localization as on the real robot, from the simulated LDS-01 (/scan) and
        # the wheel odometry; RViz keeps showing the robot at its true pose.
        actions.append(Node(package='tb3_robust_control', executable='lidar_pose_node',
                            output='screen',
                            parameters=[{'use_sim_time': True, 'publish_tf': False,
                                         'imu_odometry': True,   # heading from the IMU
                                         'keyframes': int(arg['lidar_keyframes']),
                                         'smoothing': float(arg['lidar_smoothing']),
                                         'fusion': arg['lidar_fusion'],
                                         'spawn_x': x0, 'spawn_y': y0, 'spawn_yaw': yaw0}]))
    controller = Node(
        package='tb3_robust_control', executable='controller_node', output='screen',
        parameters=[params_file, {
            'use_sim_time': True,
            'controller': arg['controller'],
            'trajectory': arg['trajectory'],
            'duration': float(arg['duration']),
            'scenario': scenario_name,
            'saturation': arg['saturation'],
            'log_dir': arg['log_dir'],
            'run_name': arg['run_name'],
            'auto_shutdown': arg['auto_shutdown'].lower() == 'true',
            'plot_results': arg['plot'].lower() == 'true',
            'predictor.delay': float(arg['predictor_delay'])
            if arg['predictor'].lower() == 'true' else 0.0,
            'predictor.measurement_delay': 0.0,
        }])
    actions.append(controller)
    gpu_env = gpu_environment(arg['nvidia_gpu'])
    if use_gui:
        # Started without an intermediate shell so that it closes with the launch
        actions.append(ExecuteProcess(cmd=['gz', 'sim', '-g', '-v1'], output='log',
                                      additional_env=gpu_env))
        with open(params_file) as f:
            zone = yaml.safe_load(f)['tracking_controller']['ros__parameters'].get('zone', {})
        actions.append(camera_command(zone.get('center_x', 0.0), zone.get('center_y', 0.0), gpu_env))
    if arg['rviz'].lower() == 'true':
        actions.append(Node(package='rviz2', executable='rviz2', output='log',
                            arguments=['-d', os.path.join(pkg, 'rviz', 'tracking.rviz')],
                            parameters=[{'use_sim_time': True}], additional_env=gpu_env))
    if arg['auto_shutdown'].lower() == 'true':
        actions.append(RegisterEventHandler(OnProcessExit(
            target_action=controller, on_exit=[Shutdown(reason='tracking run finished')])))
    actions.append(LogInfo(msg=(
        f"[tb3_robust_control] world={os.path.basename(world)} controller={arg['controller']} "
        f"trajectory={arg['trajectory']} "
        f"scenario={scenario_name} feedback={arg['feedback']} duration={arg['duration']} s")))
    actions.append(LogInfo(msg=(f'[tb3_robust_control] ROS_DOMAIN_ID={session.domain} '
                                f'GZ_PARTITION={session.partition}')))
    return actions


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(name, default_value=default, description=desc)
         for name, default, desc in ARGUMENTS] + [OpaqueFunction(function=launch_setup)])
