import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node


def generate_launch_description():
    eval_dir = get_package_share_directory('stl_monitor')
    driver_dir = get_package_share_directory('stl_monitor')

    waypoints_BSsquare_CCW_yaml = os.path.join(driver_dir, 'waypoints', 'waypoints_BSsquare_CCW.yaml')
    formulas_yaml = os.path.join(eval_dir, 'formulas', 'robu_formulas.yaml')
    formulas_stl = os.path.join(eval_dir, 'formulas', 'robu_formulas.stl')  

    # 1. Turtlesim
    turtlesim_node = Node(
        package='turtlesim',
        executable='turtlesim_node',
        name='turtlesim',
        output='screen',
    )

    # 2. Spawn turtle2 after 1 second so turtlesim's /spawn service is ready
    spawn_turtle2 = TimerAction(
        period=1.0,
        actions=[
            ExecuteProcess(
                cmd=[
                    'ros2', 'service', 'call', '/spawn', 'turtlesim/srv/Spawn',
                    "{x: 1.5, y: 1.5, theta: 0.0, name: 'turtle2'}"
                ],
                output='screen',
            )
        ],
    )

    # 3. Robustness Driver
    driver_turtle1 = Node(
        package='stl_monitor',
        executable='robustness_driver',
        name='robu_driver_turtle1',
        parameters=[
            {'outer_formula_name': 'outer_bounds',
            'inner_formula_name': 'inner_bounds',
            'direction': 'CCW',
            'threshold': 1.0,
            'turn_angle_deg': 35.0,
            'step_distance': .75,
            'forward_speed': 3.0,
            'turn_speed': 2.0},
        ],
        output='screen',
    )
    
    # 3. Odom Driver (For Boundary)
    driver_turtle2 = Node(
        package='stl_monitor',
        executable='odom_driver',
        name='odom_driver_turtle2',
        parameters=[
            waypoints_BSsquare_CCW_yaml,
            {'speed_multiplier': 2.5},
        ],
        remappings=[
            ('/turtle1/pose', '/turtle2/pose'),
            ('/turtle1/cmd_vel', '/turtle2/cmd_vel'),
            ('/turtle1/speed_scale', '/turtle2/speed_scale'),
            ('/turtle1/avoid_offset', f'/turtle2/avoid_offset'),
        ],
        output='screen',
    )

    # 4. Turtlesim Adapters (bridging each turtle to its own STL input topic)
    adapter_turtle1 = Node(
        package='stl_monitor',
        executable='turtlesim_adapter',
        name='adapter_turtle1',
        remappings=[
            ('/stl_input', '/turtle1/stl_input'),
        ],
        output='screen',
    )

    adapter_turtle2 = Node(
        package='stl_monitor',
        executable='turtlesim_adapter',
        name='adapter_turtle2',
        remappings=[
            ('/turtle1/pose', '/turtle2/pose'),
            ('/stl_input', '/turtle2/stl_input'),
        ],
        output='screen',
    )

    # 5. STL Monitor
    stl_monitor = Node(
        package='stl_monitor',
        executable='generic_stl_monitor',
        name='stl_monitor_node',
        parameters=[
            formulas_yaml,
            {'formula_file': formulas_stl},
        ],
        output='screen',
    )

    return LaunchDescription([
        turtlesim_node,
        spawn_turtle2,
        driver_turtle1,
        driver_turtle2,
        adapter_turtle1,
        adapter_turtle2,
        stl_monitor,
    ])