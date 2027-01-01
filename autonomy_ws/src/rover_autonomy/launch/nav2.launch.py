"""
Minimal Nav2 stack (no AMCL / map_server: slam_toolbox provides map + map->odom).
Usually started by autonomy.launch.py, which passes a distro-corrected params_file.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue

LIFECYCLE_NODES = [
    'controller_server',
    'smoother_server',
    'planner_server',
    'behavior_server',
    'bt_navigator',
    'waypoint_follower',
    'velocity_smoother',
]


# (package, executable, component plugin, remappings) of each server
SERVERS = [
    ('nav2_controller', 'controller_server', 'nav2_controller::ControllerServer', 'to_smoother'),
    ('nav2_smoother', 'smoother_server', 'nav2_smoother::SmootherServer', None),
    ('nav2_planner', 'planner_server', 'nav2_planner::PlannerServer', None),
    ('nav2_behaviors', 'behavior_server', 'behavior_server::BehaviorServer', 'to_smoother'),
    ('nav2_bt_navigator', 'bt_navigator', 'nav2_bt_navigator::BtNavigator', None),
    ('nav2_waypoint_follower', 'waypoint_follower', 'nav2_waypoint_follower::WaypointFollower', None),
    ('nav2_velocity_smoother', 'velocity_smoother', 'nav2_velocity_smoother::VelocitySmoother', 'smoother'),
]


def launch_setup(context):
    params = LaunchConfiguration('params_file')
    sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    # controller -> cmd_vel_nav -> velocity_smoother -> cmd_vel -> esp32_bridge
    remaps = {'to_smoother': [('cmd_vel', 'cmd_vel_nav')],
              'smoother': [('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel')],
              None: []}
    manager = {'use_sim_time': sim_time,
               'autostart': True,
               'bond_timeout': 10.0,   # Pi 4 can be slow to bring nodes up
               'node_names': LIFECYCLE_NODES}
    if LaunchConfiguration('use_composition').perform(context).lower() == 'true':
        # One process for all servers (the Nav2 way on small computers): one DDS
        # participant instead of eight. As separate processes, the idle servers alone
        # took a Pi 4 core's worth (sim with Pi-sized CPU caps, 2027-01-01).
        nodes = [ComposableNode(package=pkg, plugin=plugin, name=name, parameters=[params],
                                remappings=remaps[remap])
                 for pkg, name, plugin, remap in SERVERS]
        nodes.append(ComposableNode(package='nav2_lifecycle_manager',
                                    plugin='nav2_lifecycle_manager::LifecycleManager',
                                    name='lifecycle_manager_navigation', parameters=[manager]))
        return [ComposableNodeContainer(name='nav2_container', namespace='',
                                        package='rclcpp_components',
                                        executable='component_container_isolated',
                                        parameters=[params, {'autostart': True}],
                                        composable_node_descriptions=nodes, output='screen')]
    out = [Node(package=pkg, executable=name, name=name, output='screen', parameters=[params],
                remappings=remaps[remap]) for pkg, name, plugin, remap in SERVERS]
    out.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                    name='lifecycle_manager_navigation', output='screen', parameters=[manager]))
    return out


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('params_file'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('use_composition', default_value='true',
                              description='all Nav2 servers in one process (false: one each)'),
        OpaqueFunction(function=launch_setup),
    ])
