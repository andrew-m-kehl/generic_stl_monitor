import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    eval_dir = get_package_share_directory('stl_monitor')
    driver_dir = get_package_share_directory('stl_monitor')

    waypoints_yaml = os.path.join(driver_dir, 'waypoints', 'waypoints_Bsquare_CCW.yaml')
    formulas_yaml = os.path.join(eval_dir, 'formulas', '1t_formulas.yaml')
    formulas_stl = os.path.join(eval_dir, 'formulas', '1t_formulas.stl')
    
    return LaunchDescription([
        
        # 1. Turtlesim
        Node(
        package='turtlesim',
        executable='turtlesim_node',
        name='turtlesim',
        output='screen',
        ),

        # 2. Auto-Driver
        Node(
            package='stl_monitor',
            executable='odom_driver',
            name='odom_driver_turtle1',
            parameters=[
                waypoints_yaml,
                {'speed_multiplier': 2.0},
            ],
            output='screen',
        ),
        
        # 3. Manual-Driver
        Node(
            package='stl_monitor', 
            executable='manual_driver',
            name='manual_driver',
            output='screen',
            prefix=['gnome-terminal -- '] 
        ),
        
        # 4. Turtlesim Adapters
        Node(
        package='stl_monitor',
        executable='turtlesim_adapter',
        name='adapter_turtle1',
        remappings=[
            ('/stl_input', '/turtle1/stl_input'),
        ],
        output='screen',
        ),
        
        # 5. STL Monitor
        Node(
            package='stl_monitor',
            executable='generic_stl_monitor',
            name='stl_monitor_node',
            parameters=[formulas_yaml, {'formula_file': formulas_stl}],
            output='screen'
        ),

        # 6. Event Listener
        Node(
            package='stl_monitor',
            executable='event_listener',
            name='event_listener',
            parameters=[{
                'metrics_topic': '/stl_metrics',
                'verdicts_topic': '/stl_verdicts',
                'phi_names': ['is_moving', 'in_zone','is_fast_enough', 'all_nodes'],
            }],
            output='screen'
        ),
        
        # 7. Real-Time Plotter
        Node(
            package='stl_monitor',
            executable='stl_plotter',
            name='stl_plotter',
            parameters=[{'metrics_topic': '/stl_verdicts',
                         'phi_names': ['is_moving', 'in_zone','is_fast_enough', 'all_nodes'],
            }],
            remappings=[('/stl_metrics', '/stl_verdicts')],
            output='screen'
        ),
    ])