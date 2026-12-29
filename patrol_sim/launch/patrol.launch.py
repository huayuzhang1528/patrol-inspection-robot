"""Start the building, the robot and the patrol.

navigation:=direct  the controller of this project, straight lines between checkpoints
navigation:=nav2    map, AMCL and the Nav2 planner, which goes around obstacles

board:=simulated    a program stands in for the climate sensor
board:=stm32        readings come from the STM32 on the network
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, EmitEvent,
                            ExecuteProcess, OpaqueFunction, RegisterEventHandler, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SHARE = get_package_share_directory('patrol_sim')
NAV2_NODES = [
    # package, executable, name
    ('nav2_map_server', 'map_server', 'map_server'),
    ('nav2_amcl', 'amcl', 'amcl'),
    ('nav2_planner', 'planner_server', 'planner_server'),
    ('nav2_controller', 'controller_server', 'controller_server'),
    ('nav2_behaviors', 'behavior_server', 'behavior_server'),
    ('nav2_bt_navigator', 'bt_navigator', 'bt_navigator'),
]


def static_frame(child, x, z):
    return Node(package='tf2_ros', executable='static_transform_publisher',
                name=f'{child}_publisher',
                arguments=['--x', str(x), '--z', str(z),
                           '--frame-id', 'base_link', '--child-frame-id', child])


def simulation(world, headless):
    options = ['-s', '--headless-rendering'] if headless else []
    return [
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(SHARE, 'models')),
        ExecuteProcess(cmd=['gz', 'sim', '-r', *options, os.path.join(SHARE, 'worlds', world + '.sdf')],
                       output='log', on_exit=EmitEvent(event=Shutdown(reason='Gazebo closed'))),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             parameters=[{'config_file': os.path.join(SHARE, 'config', 'bridge.yaml')}]),
        # The poses of the sensors in models/patrol_robot/model.sdf.
        static_frame('lidar_link', 0.0, 0.24),
        static_frame('camera_link', 0.16, 0.2),
    ]


def nav2():
    params = os.path.join(SHARE, 'config', 'nav2.yaml')
    building = {'yaml_filename': os.path.join(SHARE, 'maps', 'building.yaml')}
    nodes = [Node(package=package, executable=executable, name=name, output='screen',
                  parameters=[params] + ([building] if name == 'map_server' else []))
             for package, executable, name in NAV2_NODES]
    manager = Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                   name='lifecycle_manager', output='screen',
                   parameters=[{'use_sim_time': True, 'autostart': True, 'bond_timeout': 20.0,
                                'node_names': [name for _, _, name in NAV2_NODES]}])
    # A node that answers before discovery is complete loses its answer, and the manager then
    # waits for it forever. A few seconds are enough for the nodes to find each other.
    return [*nodes, TimerAction(period=3.0, actions=[manager])]


def climate(patrol, board, port):
    # Not on simulated time: board and computer agree on the system time.
    ports = {'use_sim_time': False, 'sensor_port': port, 'time_port': port + 1}
    names = ['climate_receiver'] + (['simulated_board'] if board == 'simulated' else [])
    return [Node(package='climate_sensor', executable=name, output='screen',
                 parameters=[patrol, ports]) for name in names]


def setup(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    use_nav2 = value('navigation') == 'nav2'
    patrol = os.path.join(SHARE, 'config', 'patrol.yaml')
    mission = Node(package='patrol_inspection', executable='mission_node', output='screen',
                   parameters=[patrol, {'goal_frame': 'map' if use_nav2 else 'odom',
                                        'report_file': value('report_file'),
                                        'autostart': value('autostart') == 'true',
                                        'exit_when_done': value('exit_when_done') == 'true'}])
    driver = nav2() if use_nav2 else [
        Node(package='patrol_inspection', executable='controller_node', output='screen',
             parameters=[patrol])]
    return [
        *simulation(value('world'), value('headless') == 'true'),
        *driver,
        *climate(patrol, value('board'), int(value('sensor_port'))),
        mission,
        RegisterEventHandler(OnProcessExit(
            target_action=mission, on_exit=[EmitEvent(event=Shutdown(reason='patrol over'))])),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='normal',
                              choices=['normal', 'hall_blocked', 'doors_changed']),
        DeclareLaunchArgument('navigation', default_value='nav2', choices=['direct', 'nav2']),
        DeclareLaunchArgument('board', default_value='simulated', choices=['simulated', 'stm32']),
        DeclareLaunchArgument('sensor_port', default_value='9870',
                              description='UDP port for the readings, the next one is for the time'),
        DeclareLaunchArgument('headless', default_value='false', choices=['true', 'false'],
                              description='Run Gazebo without a window'),
        DeclareLaunchArgument('autostart', default_value='true', choices=['true', 'false'],
                              description='false waits for the set_patrol_active service'),
        DeclareLaunchArgument('exit_when_done', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('report_file', default_value='', description='CSV of the findings'),
        OpaqueFunction(function=setup),
    ])
