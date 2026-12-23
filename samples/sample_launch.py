from launch import LaunchDescription
from launch.actions import RegisterEventHandler, TimerAction
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition


def generate_launch_description():
    map_server = LifecycleNode(package='nav2_map_server', executable='map_server',
                               name='map_server', namespace='')
    amcl = LifecycleNode(package='nav2_amcl', executable='amcl',
                         name='amcl', namespace='')
    bt_navigator = Node(package='nav2_bt_navigator', executable='bt_navigator',
                        name='bt_navigator')
    manager = Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        parameters=[{'autostart': True,
                     'node_names': ['map_server', 'amcl', 'bt_navigator']}])

    # Correct: waits for amcl to report active.
    initial_pose = RegisterEventHandler(OnStateTransition(
        target_lifecycle_node=amcl, goal_state='active',
        entities=[Node(package='demo', executable='initial_pose')]))

    # Fragile: a fixed delay does not wait for bt_navigator.
    goal_sender = TimerAction(
        period=2.0, actions=[Node(package='demo', executable='goal_sender')])

    # Wrong: the dashboard starts 5 s before what it needs.
    dashboard = Node(package='demo', executable='dashboard')
    monitor = TimerAction(
        period=5.0, actions=[Node(package='demo', executable='fleet_monitor')])

    return LaunchDescription([
        map_server, amcl, bt_navigator, manager,
        initial_pose, goal_sender, dashboard, monitor,
    ])
