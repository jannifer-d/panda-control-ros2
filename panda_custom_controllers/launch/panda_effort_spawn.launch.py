from pathlib import Path

from ament_index_python.packages import (
    get_package_share_directory,
    get_package_prefix,
)

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    RegisterEventHandler,
    TimerAction,
)
from launch.events import Shutdown
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import (
    PythonLaunchDescriptionSource,
)
from launch.substitutions import Command, LaunchConfiguration

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    package_name = 'panda_custom_controllers'

    package_share = Path(
        get_package_share_directory(package_name)
    )

    ros_gz_share = Path(
        get_package_share_directory('ros_gz_sim')
    )

    xacro_file = (
        package_share / 'description' /
        'panda_effort_test.urdf.xacro'
    )

    default_controllers_file = (
        package_share / 'config' /
        'panda_effort_controllers.yaml'
    )

    controllers_file_arg = DeclareLaunchArgument(
        'controllers_file',
        default_value=str(default_controllers_file),
        description='Controller YAML configuration file',
    )

    controllers_file = LaunchConfiguration(
        'controllers_file'
    )

    panda_gz_args_arg = DeclareLaunchArgument(
        'panda_gz_args',
        default_value='-s -r -v 3',
        description='Panda Gazebo execution arguments',
    )

    gz_prefix = Path(
        get_package_prefix('gz_sim_vendor')
    )

    world_candidates = sorted(
        gz_prefix.glob(
            'opt/gz_sim_vendor/share/gz/gz-sim*/worlds/empty.sdf'
        )
    )

    if not world_candidates:
        raise RuntimeError(
            'Could not locate Gazebo empty.sdf'
        )

    world_file = world_candidates[0]

    robot_description = ParameterValue(
        Command([
            'xacro ',
            str(xacro_file),
            ' controllers_file:=',
            controllers_file,
        ]),
        value_type=str,
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(ros_gz_share / 'launch/gz_sim.launch.py')
        ),
        launch_arguments={
            'gz_args': [
                LaunchConfiguration('panda_gz_args'),
                ' ',
                str(world_file),
            ],
            'on_exit_shutdown': 'true',
        }.items(),
    )

    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'
        ],
        output='screen',
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True,
        }],
        output='screen',
    )

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic', 'robot_description',
            '-name', 'panda',
            '-z', '0.0',
        ],
        output='screen',
    )

    joint_state_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager', '/controller_manager',
            '--controller-manager-timeout', '120',
            '--switch-timeout', '60',
            '--service-call-timeout', '90',
        ],
        output='screen',
    )

    effort_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'panda_effort_controller',
            '--controller-manager', '/controller_manager',
            '--controller-manager-timeout', '120',
            '--switch-timeout', '60',
            '--service-call-timeout', '90',
            '--inactive',
        ],
        output='screen',
    )

    def after_robot_spawn(event, context):
        if context.is_shutdown:
            return []

        if event.returncode == 0:
            return [joint_state_spawner]

        return [
            EmitEvent(
                event=Shutdown(
                    reason='Robot entity creation failed'
                )
            )
        ]

    def after_joint_state_spawner(event, context):
        if context.is_shutdown:
            return []

        if event.returncode == 0:
            return [effort_controller_spawner]

        return [
            EmitEvent(
                event=Shutdown(
                    reason='Joint state broadcaster spawner failed'
                )
            )
        ]

    def after_effort_controller_spawner(event, context):
        if context.is_shutdown:
            return []

        if event.returncode != 0:
            return [
                EmitEvent(
                    event=Shutdown(
                        reason='Effort controller spawner failed'
                    )
                )
            ]

        return []

    start_joint_state_spawner = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_robot,
            on_exit=after_robot_spawn,
        )
    )

    start_effort_controller_spawner = RegisterEventHandler(
        OnProcessExit(
            target_action=joint_state_spawner,
            on_exit=after_joint_state_spawner,
        )
    )

    monitor_effort_controller_spawner = RegisterEventHandler(
        OnProcessExit(
            target_action=effort_controller_spawner,
            on_exit=after_effort_controller_spawner,
        )
    )

    return LaunchDescription([
        controllers_file_arg,
        panda_gz_args_arg,

        start_joint_state_spawner,
        start_effort_controller_spawner,
        monitor_effort_controller_spawner,

        gazebo,
        clock_bridge,
        robot_state_publisher,

        TimerAction(
            period=5.0,
            actions=[spawn_robot],
        ),
    ])
