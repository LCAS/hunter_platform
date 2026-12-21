"""Spawn the Hunter platform into Gazebo Sim (Harmonic) and wire it to ROS 2.

navstack_bringup's robot_sim.launch.py includes this file with the site world,
the robot description (robot_configurations) and the start pose. In the JABAS
deployment Gazebo runs in its own container, so by default this launch does
not start a Gazebo server: it waits for the world, applies the robot's physics
settings, spawns the robot and starts the ROS side (robot_state_publisher,
ros_gz_bridge, the GNSS covariance relay, the ros2_control controller
spawners and, if the robot has OAK-D W cameras, their bridge and point cloud
node).

The gz_ros2_control plugin, and with it the controller_manager, runs inside
the Gazebo process. It reads the controller YAML named by
sim_controllers_file, so that file must be readable by Gazebo as well:
/robot_configs/ros_params/controllers.yaml is mounted in both containers.
"""

import os
import tempfile
import xml.etree.ElementTree as ET

import yaml

from ament_index_python.packages import (
    get_package_prefix,
    get_package_share_directory,
)
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

PACKAGE = 'hunter_pltf_gazebo'
GZ_MSG_TYPES = {
    'Image': 'gz.msgs.Image',
    'CameraInfo': 'gz.msgs.CameraInfo',
    'Imu': 'gz.msgs.IMU',
}


def _load_physics_config(path):
    """Read the optional Gazebo physics override of this robot."""
    if not os.path.isfile(path):
        return None
    with open(path, encoding='utf-8') as config_file:
        physics = (yaml.safe_load(config_file) or {}).get('physics')
    if not isinstance(physics, dict):
        raise RuntimeError(f'{path}: physics must be a mapping')
    for field in ('max_step_size', 'real_time_update_rate', 'real_time_factor'):
        if field not in physics:
            raise RuntimeError(f'{path}: missing physics field: {field}')
        physics[field] = float(physics[field])
        if physics[field] <= 0.0:
            raise RuntimeError(f'{path}: {field} must be positive')
    gravity = physics.get('gravity', [0.0, 0.0, -9.8])
    if not isinstance(gravity, list) or len(gravity) != 3:
        raise RuntimeError(f'{path}: gravity must contain three values')
    physics['gravity'] = [float(value) for value in gravity]
    return physics


def _oakd_camera_bridges(robot_description):
    """Return the ros_gz_bridge entries of each OAK-D W camera of the description."""
    # robot_configurations' oakd_w.urdf.xacro gives camera <name> the Gazebo
    # sensors <name>_rgbd, <name>_imu and, with its stereo pair, <name>_left and
    # <name>_right. The ROS topics take the depthai-ros names. Every entry is
    # lazy: the bridge subscribes to Gazebo only while a ROS node subscribes,
    # and Gazebo renders a camera only while it has subscribers, so a camera
    # nobody uses costs nothing. Gazebo's own RGB-D cloud is not bridged: it is
    # labelled with the optical frame but written x-forward, so
    # oakd_depth_to_points.py makes <name>/points from the depth image instead.
    sensors = {}
    for sensor in ET.fromstring(robot_description).iter('sensor'):
        topic = (sensor.findtext('topic') or '').strip()
        if topic:
            sensors[sensor.get('name')] = (sensor.get('type'), topic)

    def bridge(ros_topic, gz_topic, msg_type):
        return {
            'ros_topic_name': ros_topic,
            'gz_topic_name': gz_topic,
            'ros_type_name': f'sensor_msgs/msg/{msg_type}',
            'gz_type_name': GZ_MSG_TYPES[msg_type],
            'direction': 'GZ_TO_ROS',
            'lazy': True,
        }

    cameras = {}
    for sensor_name, (sensor_type, topic) in sensors.items():
        if sensor_type != 'rgbd_camera' or not sensor_name.endswith('_rgbd'):
            continue
        name = sensor_name[:-len('_rgbd')]
        bridges = [
            bridge(f'{name}/rgb/image_raw', f'{topic}/image', 'Image'),
            bridge(f'{name}/rgb/camera_info', f'{topic}/camera_info', 'CameraInfo'),
            # Depth aligned to the colour camera, 32FC1 in metres.
            bridge(f'{name}/stereo/image_raw', f'{topic}/depth_image', 'Image'),
            bridge(f'{name}/stereo/camera_info', f'{topic}/camera_info', 'CameraInfo'),
        ]
        for side in ('left', 'right'):
            sensor_type, image_topic = sensors.get(f'{name}_{side}', (None, ''))
            if sensor_type == 'camera':
                # Gazebo publishes a camera's info next to its image.
                info_topic = image_topic.rsplit('/', 1)[0] + '/camera_info'
                bridges.append(bridge(f'{name}/{side}/image_raw', image_topic, 'Image'))
                bridges.append(bridge(f'{name}/{side}/camera_info', info_topic, 'CameraInfo'))
        sensor_type, imu_topic = sensors.get(f'{name}_imu', (None, ''))
        if sensor_type == 'imu':
            bridges.append(bridge(f'{name}/imu/data', imu_topic, 'Imu'))
        cameras[name] = bridges
    return cameras


def _drive_controller_name(controllers_file):
    """Return the name of the one drive controller the controller YAML defines.

    The drive spawner requests this name, so it always matches the file that
    gz_ros2_control loads, whether that is sim_controllers_file or the
    hunter_description fallback. The drive controller is every controller of
    controller_manager.ros__parameters except the joint state broadcaster.
    """
    with open(controllers_file, encoding='utf-8') as config_file:
        config = yaml.safe_load(config_file) or {}
    manager = (config.get('controller_manager') or {}).get('ros__parameters') or {}
    drive = sorted(
        name for name, value in manager.items()
        if isinstance(value, dict) and 'type' in value
        and value['type'] != 'joint_state_broadcaster/JointStateBroadcaster'
    )
    if len(drive) != 1:
        raise RuntimeError(
            f'{controllers_file}: expected exactly one drive controller (besides '
            'joint_state_broadcaster) in controller_manager.ros__parameters, '
            f'found {drive or "none"}')
    return drive[0]


def _robot_state_publisher(context, controllers):
    """Expand the description with a controller file Gazebo can read.

    Stores the drive controller of that file in controllers['drive'] for the
    drive spawner.
    """
    controllers_file = LaunchConfiguration('sim_controllers_file').perform(context)
    actions = []
    if not os.path.isfile(controllers_file):
        fallback = os.path.join(
            get_package_share_directory('hunter_description'),
            'config',
            'ackermann_like_controller.yaml',
        )
        actions.append(LogInfo(msg=(
            f'[{PACKAGE}] WARNING: controller file {controllers_file} does not '
            f'exist; using {fallback}, which only a Gazebo started from this '
            'workspace can read.'
        )))
        controllers_file = fallback

    if LaunchConfiguration('use_ros2_control').perform(context).lower() == 'true':
        controllers['drive'] = _drive_controller_name(controllers_file)
        actions.append(LogInfo(msg=(
            f"[{PACKAGE}] Drive controller: {controllers['drive']} ({controllers_file})")))

    robot_description = Command([
        FindExecutable(name='xacro'),
        ' ',
        LaunchConfiguration('robot_xacro_file'),
        ' is_sim:=true',
        f' sim_controllers_file:={controllers_file}',
    ]).perform(context)
    actions.append(Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[
            {'robot_description': ParameterValue(robot_description, value_type=str)},
            {'use_sim_time': ParameterValue(
                LaunchConfiguration('use_sim_time'), value_type=bool)},
        ],
        output='screen',
    ))

    # Optional OAK-D W cameras: none, and no camera topics, unless the
    # description has them.
    cameras = _oakd_camera_bridges(robot_description)
    if cameras:
        bridge_config = os.path.join(
            tempfile.mkdtemp(prefix='hunter_oakd_'), 'oakd_gz_bridge.yaml')
        with open(bridge_config, 'w', encoding='utf-8') as config_file:
            yaml.safe_dump(
                [entry for bridges in cameras.values() for entry in bridges],
                config_file, sort_keys=False)
        actions.append(Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='oakd_gz_bridge',
            arguments=['--ros-args', '-p', f'config_file:={bridge_config}'],
            output='screen',
        ))
        # It stamps each cloud with its depth image's stamp, so it needs no
        # /clock.
        actions.append(Node(
            package=PACKAGE,
            executable='oakd_depth_to_points.py',
            name='oakd_depth_to_points',
            parameters=[{'cameras': list(cameras)}],
            output='screen',
        ))
    return actions


def generate_launch_description():
    world_name = os.environ.get('GZ_WORLD', 'default')
    robot_name = os.environ.get('ROBOT_NAME', 'hunter')
    gazebo_share = get_package_share_directory(PACKAGE)
    gazebo_scripts = os.path.join(get_package_prefix(PACKAGE), 'lib', PACKAGE)

    physics_config_path = os.path.join(
        os.environ.get('CONFIG_DIR_OVERRIDE', ''), 'gz', 'sim_physics.yaml')
    physics_config = _load_physics_config(physics_config_path)

    use_sim_time = LaunchConfiguration('use_sim_time')
    x_pose = LaunchConfiguration('x_pose')
    y_pose = LaunchConfiguration('y_pose')
    z_pose = LaunchConfiguration('z_pose')
    yaw = LaunchConfiguration('yaw')
    world_path = LaunchConfiguration('world_path')
    gazebo_verbose = LaunchConfiguration('gazebo_verbose')
    with_gui = LaunchConfiguration('with_gui')
    with_gz_server = LaunchConfiguration('with_gz_server')
    use_ros2_control = LaunchConfiguration('use_ros2_control')

    gz_sim_launch = os.path.join(
        get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')

    # Standalone development only: the deployment runs Gazebo elsewhere.
    gazebo_server = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_sim_launch),
        launch_arguments={
            'gz_args': ['-s -r -v ', gazebo_verbose, ' ', world_path],
        }.items(),
        condition=IfCondition(with_gz_server),
    )
    gazebo_gui = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_sim_launch),
        launch_arguments={'gz_args': ['-g -v ', gazebo_verbose]}.items(),
        condition=IfCondition(PythonExpression([
            "'", with_gui, "' == 'true' and '", with_gz_server, "' == 'true'",
        ])),
    )

    wait_for_gazebo = ExecuteProcess(
        cmd=[
            'bash', '-c',
            f"until gz service -l 2>/dev/null | grep -q '/world/{world_name}/create'; do "
            f"echo '[wait_for_gz] Waiting for Gazebo world \"{world_name}\"...'; sleep 1; done; "
            "echo '[wait_for_gz] Gazebo is ready.'",
        ],
        output='screen',
        name='wait_for_gz',
    )

    if physics_config:
        gravity = physics_config['gravity']
        physics_request = (
            'type: ODE enable_physics: true '
            f"real_time_factor: {physics_config['real_time_factor']} "
            f"real_time_update_rate: {physics_config['real_time_update_rate']} "
            f"max_step_size: {physics_config['max_step_size']} "
            f'gravity: {{x: {gravity[0]} y: {gravity[1]} z: {gravity[2]}}}'
        )
        set_sim_physics = ExecuteProcess(
            cmd=[
                'gz', 'service', '-s', f'/world/{world_name}/set_physics/blocking',
                '--reqtype', 'gz.msgs.Physics', '--reptype', 'gz.msgs.Boolean',
                '--timeout', '5000', '--req', physics_request,
            ],
            output='screen',
            name='set_sim_physics',
        )
    else:
        set_sim_physics = ExecuteProcess(
            cmd=['true'], output='screen', name='set_sim_physics')

    # A model of the same name left by an earlier run would make the spawn fail.
    delete_stale_entity = ExecuteProcess(
        cmd=[
            'gz', 'service', '-s', f'/world/{world_name}/remove/blocking',
            '--reqtype', 'gz.msgs.Entity', '--reptype', 'gz.msgs.Boolean',
            '--timeout', '5000', '--req', f'name: "{robot_name}" type: MODEL',
        ],
        output='screen',
        name='delete_stale_robot_entity',
    )
    # Gazebo Harmonic can keep the sensor publishers of a removed model; a
    # respawn would then publish every IMU sample twice.
    sensor_topic_guard = ExecuteProcess(
        cmd=[os.path.join(gazebo_scripts, 'gz_sensor_topic_guard.sh'), '/front_lidar/imu'],
        output='screen',
        name='verify_no_stale_sensor_publishers',
    )

    spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-world', world_name,
            '-topic', 'robot_description',
            '-name', robot_name,
            '-x', x_pose, '-y', y_pose, '-z', z_pose,
            '-R', '0.0', '-P', '0.0', '-Y', yaw,
        ],
        output='screen',
    )

    def remove_stale_if_physics_applied(event, _context):
        if event.returncode == 0:
            return [delete_stale_entity]
        reason = f'Failed to apply Gazebo physics from {physics_config_path}.'
        return [LogInfo(msg=f'ERROR: {reason}'), EmitEvent(event=Shutdown(reason=reason))]

    def spawn_if_sensor_topics_are_clean(event, _context):
        if event.returncode == 0:
            return [spawn_entity]
        reason = ('Gazebo retained stale sensor publishers; restart Gazebo before '
                  'respawning the Hunter.')
        return [LogInfo(msg=f'ERROR: {reason}'), EmitEvent(event=Shutdown(reason=reason))]

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '--ros-args', '-p',
            f"config_file:={os.path.join(gazebo_share, 'config', 'gz_bridge.yaml')}",
        ],
        output='screen',
    )

    # The bridged GNSS fix and heading carry no covariance (and the heading no
    # noise); this node adds both and publishes the real receiver's topics.
    gnss_covariance = Node(
        package=PACKAGE,
        executable='gnss_sim_covariance.py',
        name='gnss_sim_covariance',
        output='screen',
    )

    # The controller_manager only exists once the robot is in the world.
    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager-timeout', '120'],
        condition=IfCondition(use_ros2_control),
        output='screen',
    )
    # The drive controller's name comes from the controller YAML that
    # _robot_state_publisher chose, so the spawner cannot ask for a controller
    # the loaded file does not define.
    controllers = {}

    def drive_controller_spawner_node(_context):
        return [Node(
            package='controller_manager',
            executable='spawner',
            arguments=[controllers['drive'], '--controller-manager-timeout', '120'],
            output='screen',
        )]

    drive_controller_spawner = OpaqueFunction(
        function=drive_controller_spawner_node,
        condition=IfCondition(use_ros2_control),
    )

    cleanup_guard = ExecuteProcess(
        cmd=[os.path.join(gazebo_scripts, 'gz_entity_cleanup_guard.sh'), world_name, robot_name],
        output='screen',
        name='gz_entity_cleanup_guard',
    )
    delete_entity_on_shutdown = ExecuteProcess(
        cmd=[
            'gz', 'service', '-s', f'/world/{world_name}/remove',
            '--reqtype', 'gz.msgs.Entity', '--reptype', 'gz.msgs.Boolean',
            '--timeout', '3000', '--req', f'name: "{robot_name}" type: MODEL',
        ],
        output='screen',
    )

    default_xacro = os.path.join(
        get_package_share_directory('hunter_pltf_description'),
        'description', 'hunter_pltf.urdf.xacro')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('x_pose', default_value='0.0'),
        DeclareLaunchArgument('y_pose', default_value='0.0'),
        DeclareLaunchArgument(
            'z_pose', default_value='0.05',
            description='Spawn height of base_link (ground contact point) above the ground'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument(
            'world_path',
            default_value=os.path.join(gazebo_share, 'worlds', 'empty_world.world'),
            description='World loaded when with_gz_server is true'),
        DeclareLaunchArgument('gazebo_verbose', default_value='4'),
        DeclareLaunchArgument('with_gui', default_value='false'),
        DeclareLaunchArgument(
            'with_gz_server', default_value='false',
            description='Start a Gazebo server here (standalone development)'),
        DeclareLaunchArgument('use_ros2_control', default_value='true'),
        DeclareLaunchArgument(
            'sim_controllers_file',
            default_value='/robot_configs/ros_params/controllers.yaml',
            description='Controller YAML for gz_ros2_control, as seen by the Gazebo process'),
        DeclareLaunchArgument('robot_xacro_file', default_value=default_xacro),

        OpaqueFunction(function=_robot_state_publisher, args=[controllers]),
        gazebo_server,
        gazebo_gui,
        wait_for_gazebo,
        RegisterEventHandler(OnProcessExit(
            target_action=wait_for_gazebo, on_exit=[set_sim_physics])),
        RegisterEventHandler(OnProcessExit(
            target_action=set_sim_physics, on_exit=remove_stale_if_physics_applied)),
        RegisterEventHandler(OnProcessExit(
            target_action=delete_stale_entity, on_exit=[sensor_topic_guard])),
        RegisterEventHandler(OnProcessExit(
            target_action=sensor_topic_guard, on_exit=spawn_if_sensor_topics_are_clean)),
        RegisterEventHandler(OnProcessExit(
            target_action=spawn_entity, on_exit=[joint_state_broadcaster_spawner])),
        RegisterEventHandler(OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[drive_controller_spawner])),
        bridge,
        gnss_covariance,
        cleanup_guard,
        RegisterEventHandler(OnShutdown(on_shutdown=[delete_entity_on_shutdown])),
    ])
