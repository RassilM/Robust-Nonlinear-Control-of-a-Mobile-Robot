"""Trajectory tracking simulation: Gazebo + TurtleBot3 Burger + controller + disturbances.

Example:
    ros2 launch tb3_robust_control simulation.launch.py controller:=inh_smc \
        trajectory:=figure8 scenario:=wind_gust

Run `ros2 launch tb3_robust_control simulation.launch.py --show-args` for all arguments.
"""

import os
import re
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            ExecuteProcess, IncludeLaunchDescription, LogInfo, OpaqueFunction,
                            RegisterEventHandler, SetEnvironmentVariable, Shutdown)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

ARGUMENTS = [
    ('controller', 'inh_smc', 'inh_smc (Rehman et al. 2025) | fbsmc | kanayama'),
    ('trajectory', 'figure8', 'figure8 | circle | lissajous'),
    ('scenario', 'nominal', 'name of a file in config/scenarios (without .yaml) or a path to a YAML file'),
    ('duration', '180.0', 'tracking duration [s]'),
    ('gui', 'true', 'start the Gazebo GUI'),
    ('rviz', 'true', 'start RViz'),
    ('x0', '0.0', 'initial x of the robot [m] (the reference starts at the origin)'),
    ('y0', '0.0', 'initial y of the robot [m]'),
    ('yaw0', '0.0', 'initial heading of the robot [rad] (the reference starts with heading 0)'),
    ('feedback', 'ground_truth', 'pose used by the controller: ground_truth (motion-capture-like) '
     '| odom (wheel odometry, drifts like on the real robot)'),
    ('wheel_friction', '1.0', 'wheel/floor friction coefficient (lower = more slip)'),
    ('saturation', 'diamond', 'diamond (wheel-speed limits) | box (as in the paper) | none'),
    ('log_dir', '~/rnc_results', 'directory of the CSV/JSON run logs'),
    ('run_name', '', 'file name of the run logs (default: <date>_<controller>_<trajectory>_<scenario>)'),
    ('auto_shutdown', 'false', 'stop everything at the end of the run (batch experiments)'),
    ('params_file', '', 'controller parameters (default: config/controllers.yaml)'),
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
    """Copy of the official Burger model with: wheel friction set to `wheel_friction`,
    a quasi frictionless caster (rolling ball) and a ground-truth odometry plugin."""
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


def launch_setup(context):
    arg = {name: context.launch_configurations[name] for name, _, _ in ARGUMENTS}
    pkg = get_package_share_directory('tb3_robust_control')
    tb3 = get_package_share_directory('turtlebot3_gazebo')
    ros_gz_sim = get_package_share_directory('ros_gz_sim')
    use_gui = arg['gui'].lower() == 'true'
    x0, y0, yaw0 = float(arg['x0']), float(arg['y0']), float(arg['yaw0'])

    scenario = arg['scenario']
    scenario_file = scenario if scenario.endswith('.yaml') else os.path.join(
        pkg, 'config', 'scenarios', scenario + '.yaml')
    if not os.path.isfile(scenario_file):
        available = sorted(f[:-5] for f in os.listdir(os.path.join(pkg, 'config', 'scenarios')))
        raise RuntimeError(f"scenario '{scenario}' not found. Available: {available}")
    scenario_name = os.path.splitext(os.path.basename(scenario_file))[0]
    params_file = arg['params_file'] or os.path.join(pkg, 'config', 'controllers.yaml')
    world = os.path.join(pkg, 'worlds', 'rnc_world.sdf')

    actions = [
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
        }])
    actions.append(controller)
    if use_gui:
        # Started without an intermediate shell so that it closes with the launch
        actions.append(ExecuteProcess(cmd=['gz', 'sim', '-g', '-v1'], output='log'))
    if arg['rviz'].lower() == 'true':
        actions.append(Node(package='rviz2', executable='rviz2', output='log',
                            arguments=['-d', os.path.join(pkg, 'rviz', 'tracking.rviz')],
                            parameters=[{'use_sim_time': True}]))
    if arg['auto_shutdown'].lower() == 'true':
        actions.append(RegisterEventHandler(OnProcessExit(
            target_action=controller, on_exit=[Shutdown(reason='tracking run finished')])))
    actions.append(LogInfo(msg=(
        f"[tb3_robust_control] controller={arg['controller']} trajectory={arg['trajectory']} "
        f"scenario={scenario_name} feedback={arg['feedback']} duration={arg['duration']} s")))
    return actions


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(name, default_value=default, description=desc)
         for name, default, desc in ARGUMENTS] + [OpaqueFunction(function=launch_setup)])
