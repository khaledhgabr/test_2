#!/usr/bin/env python3
# Copyright 2025 Leo Sand Sim
#
# Licensed under the MIT License

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, ExecuteProcess
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
import xacro
from launch.actions import SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch.substitutions import TextSubstitution

def generate_launch_description():
    # Package directories
    leo_sand_sim_dir = get_package_share_directory('leo_sand_gazebo')
    leo_description_dir = get_package_share_directory('leo_description')
    ros_gz_sim_dir = get_package_share_directory('ros_gz_sim')
    
    # World file
    world_file = PathJoinSubstitution([
        leo_sand_sim_dir,
        'worlds',
        'leo_sand.sdf'
    ])

    gui_config = PathJoinSubstitution([
        leo_sand_sim_dir,
        'gui',
        'mesh_tracks_gui.config'
    ])
    
    # Leo URDF with namespace support
    robot_description_file = os.path.join(
        leo_description_dir,
        'urdf',
        'leo_sim.urdf.xacro'
    )
    
    # Launch arguments
    use_gui_arg = DeclareLaunchArgument(
        'use_gui',
        default_value='true',
        description='Start Gazebo GUI'
    )
    
    physics_engine_arg = DeclareLaunchArgument(
        'physics',
        default_value='gz-physics-dartsim-plugin',
        choices=[
            'gz-physics-dartsim-plugin',
            'gz-physics-bullet-plugin',
            'gz-physics-ode-plugin'
        ],
        description='Physics engine plugin to use'
    )
    
    robot_ns_arg = DeclareLaunchArgument(
        'robot_ns',
        default_value='',
        description='Robot namespace'
    )
    
    spawn_x_arg = DeclareLaunchArgument(
        'spawn_x',
        default_value='0.0',
        description='Spawn X coordinate'
    )
    
    spawn_y_arg = DeclareLaunchArgument(
        'spawn_y',
        default_value='0.0',
        description='Spawn Y coordinate'
    )
    
    spawn_z_arg = DeclareLaunchArgument(
        'spawn_z',
        default_value='5.0',
        description='Spawn Z coordinate'
    )
    physics = LaunchConfiguration('physics')
    set_phys_env = [
        # New variable used by Gazebo Sim
        SetEnvironmentVariable(name='GZ_SIM_PHYSICS_ENGINE', value=physics),
        # Legacy name still honored in some paths
        SetEnvironmentVariable(name='IGN_GAZEBO_PHYSICS_ENGINE', value=physics),
    ]


    # Process URDF with xacro
    robot_ns = LaunchConfiguration('robot_ns')
    robot_description = xacro.process_file(
        robot_description_file,
        mappings={'robot_ns': ''}  # Default empty namespace
    ).toxml()
    
    # Gazebo simulation
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                ros_gz_sim_dir,
                'launch',
                'gz_sim.launch.py'
            ])
        ),
        launch_arguments={
            'gz_args': [
                TextSubstitution(text='-r -v 4 --physics-engine '),
                physics,
                TextSubstitution(text=' '),
                world_file,
                TextSubstitution(text=' --gui-config '),
                gui_config,
            ],
            'on_exit_shutdown': 'true'
        }.items()
    )
    
    # Robot state publisher
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        namespace=robot_ns,
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'robot_description': robot_description
        }]
    )
    
    # Spawn robot
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_leo_rover',
        output='screen',
        arguments=[
            '-topic', '/robot_description',
            '-name', 'leo_rover',
            '-x', LaunchConfiguration('spawn_x'),
            '-y', LaunchConfiguration('spawn_y'),
            '-z', LaunchConfiguration('spawn_z'),
            '-allow_renaming', 'false'
        ]
    )
    
    # ROS-Gazebo bridge
    bridge_config = PathJoinSubstitution([
        leo_sand_sim_dir,
        'config',
        'ros_gz_bridge.yaml'
    ])
    
    ros_gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        output='screen',
        parameters=[{
            'config_file': bridge_config,
            'use_sim_time': True
        }]
    )
    
    # Image bridge for camera
    image_bridge = Node(
        package='ros_gz_image',
        executable='image_bridge',
        name='image_bridge',
        output='screen',
        arguments=['/camera/image_raw'],
        parameters=[{'use_sim_time': True}]
    )
    
    # Teleop test node
    teleop_test = Node(
        package='leo_sand_gazebo',
        executable='teleop_test.py',
        name='teleop_test',
        output='screen',
        condition=IfCondition(LaunchConfiguration('run_teleop', default='false'))
    )
    
    return LaunchDescription([
        use_gui_arg,
        physics_engine_arg,
        robot_ns_arg,
        spawn_x_arg,
        spawn_y_arg,
        spawn_z_arg,
        *set_phys_env,
        gz_sim,
        robot_state_publisher,
        spawn_robot,
        ros_gz_bridge,
        image_bridge,
        teleop_test,

    ])
