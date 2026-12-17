import re
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _launch_joy_node(context, *args, **kwargs):
    joy_dev = LaunchConfiguration('joy_dev').perform(context).strip()
    m = re.match(r'^/dev/input/js(\d+)$', joy_dev)
    if m:
        device_id = int(m.group(1))
    else:
        device_id = 0
        print(f"[go2_teleop.launch] Warning: joy_dev='{joy_dev}' does not match /dev/input/jsN; using device_id=0")
    return [
        Node(
            package='joy',
            executable='joy_node',
            name='joy_node',
            parameters=[{
                'device_id': device_id,
                'device_name': '',
                'deadzone': 0.05,
                'autorepeat_rate': 20.0,
            }],
            output='screen',
        )
    ]


def generate_launch_description():
    declared_args = [
        DeclareLaunchArgument(
            'joy_dev',
            default_value='/dev/input/js0',
            description='Joystick device path'
        ),
        DeclareLaunchArgument(
            'gui',
            default_value='true',
            description='Whether to launch Gazebo GUI'
        ),
        DeclareLaunchArgument(
            'rviz',
            default_value='false',
            description='Whether to launch RViz'
        ),
        DeclareLaunchArgument(
            'robot_name',
            default_value='robot_1',
            description='Namespace for the Go2 robot'
        ),
        DeclareLaunchArgument(
            'world',
            default_value='clean_world.sdf',
            description='World SDF file name'
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation clock'
        ),
        DeclareLaunchArgument(
            'init_pose',
            default_value='-x 0.0 -y 0.0 -z 0.4',
            description='Initial spawn pose for Go2 (Z >= 0.35m to prevent ground clipping)'
        ),
        DeclareLaunchArgument(
            'enable_teleop_twist_joy',
            default_value='false',
            description='Also launch teleop_twist_joy (off by default because teleop_mapper already maps /joy)'
        ),
    ]

    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')
    robot_name = LaunchConfiguration('robot_name')
    world = LaunchConfiguration('world')
    use_sim_time = LaunchConfiguration('use_sim_time')
    init_pose = LaunchConfiguration('init_pose')
    enable_teleop_twist_joy = LaunchConfiguration('enable_teleop_twist_joy')

    go2_sim_pkg = FindPackageShare('go2_sim')
    config_filepath = PathJoinSubstitution([
        go2_sim_pkg, 'config', 'ps4_go2.config.yaml'
    ])

    # 1. Joy Node (maps joy_dev /dev/input/jsN to ROS 2 Jazzy device_id=N)
    joy_node = OpaqueFunction(function=_launch_joy_node)

    # 2. Optional Teleop Twist Joy Node (Jazzy executable name is 'teleop_node')
    teleop_twist_joy_node = Node(
        package='teleop_twist_joy',
        executable='teleop_node',
        name='teleop_twist_joy_node',
        parameters=[config_filepath, {'use_sim_time': use_sim_time}],
        remappings=[('cmd_vel', '/cmd_vel')],
        condition=IfCondition(enable_teleop_twist_joy),
        output='screen',
    )

    # 3. Clean Simulation + Quad-SDK Control Stack + Teleop Mapper
    clean_sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([go2_sim_pkg, 'launch', 'go2_clean.launch.py'])
        ),
        launch_arguments={
            'gui': gui,
            'rviz': rviz,
            'robot_name': robot_name,
            'world': world,
            'use_sim_time': use_sim_time,
            'init_pose': init_pose,
        }.items(),
    )

    return LaunchDescription(declared_args + [
        joy_node,
        teleop_twist_joy_node,
        clean_sim_launch,
    ])
