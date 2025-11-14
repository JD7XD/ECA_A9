from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.actions import IncludeLaunchDescription
import os
import xacro

def generate_launch_description():
    pkg_share = FindPackageShare('eca_a9_description').find('eca_a9_description')
    xacro_file = os.path.join(pkg_share, 'robots', 'eca_a9_default.urdf.xacro')
    world_file = os.path.join(pkg_share, 'worlds', 'ocean_waves.world')

    return LaunchDescription([
        DeclareLaunchArgument('robot_name', default_value='eca_sub', description='Robot name prefix'),
        DeclareLaunchArgument('pub_tf', default_value='true', description='Whether to publish TF'),
        DeclareLaunchArgument('tf_freq', default_value='100.0', description='TF broadcast frequency'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([FindPackageShare('gazebo_ros'), 'launch', 'gazebo.launch.py'])
            ),
            launch_arguments={'verbose': 'true', 'world': world_file}.items()
        ),

        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            name='joint_state_publisher',
            output='screen'
        ),

        OpaqueFunction(
            function=lambda context: [
                Node(
                    package='robot_state_publisher',
                    executable='robot_state_publisher',
                    name='robot_state_publisher',
                    output='screen',
                    parameters=[{
                        'use_sim_time': True,
                        'frame_prefix': '',
                        'publish_frequency': LaunchConfiguration('tf_freq'),
                        'robot_description': xacro.process_file(
                            xacro_file,
                            mappings={
                                'pub_tf': LaunchConfiguration('pub_tf').perform(context),
                                'robot_name': LaunchConfiguration('robot_name').perform(context)
                            }
                        ).toxml()
                    }]
                ),
                Node(
                    package='gazebo_ros',
                    executable='spawn_entity.py',
                    arguments=[
                        '-entity', LaunchConfiguration('robot_name').perform(context),
                        '-topic', 'robot_description',
                        '-x', '0.0',
                        '-y', '0.0',
                        '-z', '-30.0'
                    ],
                    output='screen'
                )
            ]
        )
    ])
