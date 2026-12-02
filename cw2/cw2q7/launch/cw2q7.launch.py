import os
import xacro
from xml.etree import ElementTree as ET
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


############################################################################
# BEGIN STUDENT CODE: open_launch



def generate_launch_description():
    use_rviz_arg = DeclareLaunchArgument(
        'rviz',
        default_value='true',
        description='Launch RViz alongside simulation',
    )
    rviz_enabled = LaunchConfiguration('rviz')
    run_node_arg = DeclareLaunchArgument('run_node', default_value='true')

    cw2q7_pkg = FindPackageShare('cw2q7')
    iiwa_pkg = FindPackageShare('iiwa_ros2_gazebo')

    world_file = PathJoinSubstitution([iiwa_pkg, 'worlds', 'iiwa.world'])
    controllers_file = PathJoinSubstitution([iiwa_pkg, 'config', 'iiwa_controller.yaml'])
    rviz_config = PathJoinSubstitution([cw2q7_pkg, 'config', 'iiwa14.rviz'])

    xml = xacro.process_file(os.path.join(get_package_share_directory('cw2q7'),
                                         'urdf', 'iiwa_cw2.xacro')).toxml()
    robot_description = {'robot_description': ET.tostring(ET.fromstring(xml), encoding='unicode')}

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [PathJoinSubstitution([FindPackageShare('gazebo_ros'), 'launch', 'gazebo.launch.py'])]
        ),
        launch_arguments={
            'world': world_file,
            'gui': 'false',
            'headless': 'true',
        }.items(),
    )

    state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[robot_description, {'use_sim_time': True}],
        output='screen',
    )

    joint_state_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager', '--controller-manager-timeout', '120'],
        output='screen',
    )

    arm_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['iiwa_controller', '--controller-manager', '/controller_manager', '--controller-manager-timeout', '120'],
        output='screen',
    )

    spawn_robot = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-topic', 'robot_description', '-entity', 'iiwa'],
        output='screen',
    )

    static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_transform_publisher',
        arguments=['0', '0', '0', '0', '0', '0', '1', 'map', 'world'],
        parameters=[{'use_sim_time': True}],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
        output='screen',
        condition=IfCondition(rviz_enabled),
    )

    cw2q7_node = Node(
        package='cw2q7',
        executable='cw2q7',
        name='cw2q7',
        condition=IfCondition(LaunchConfiguration('run_node')),
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'command_topic': '/iiwa_controller/joint_trajectory',
            'bag_topic': '/iiwa/EffortJointInterface_trajectory_controller/command',
            'joint_state_topic': '/joint_states'
        }],
    )

    delayed_cw2q7 = TimerAction(period=8.0, actions=[cw2q7_node])

    return LaunchDescription([
        use_rviz_arg,
        run_node_arg,
        gazebo,
        state_publisher,
        joint_state_spawner,
        arm_controller_spawner,
        spawn_robot,
        static_tf,
        rviz,
        delayed_cw2q7,
    ])



# END STUDENT CODE: open_launch
############################################################################
