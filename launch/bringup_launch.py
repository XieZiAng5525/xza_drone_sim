import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    rviz_config_path = os.path.expanduser('~') + '/drone_sim_ws/config/drone.rviz'
    
    # 声明统一的实验选择参数，默认为 1
    exp_mode_arg = DeclareLaunchArgument(
        'exp',
        default_value='1',
        description='Experiment Section Mode (1 to 5)'
    )
    
    current_exp = LaunchConfiguration('exp')

    return LaunchDescription([
        exp_mode_arg,

        Node(package='drone_dynamics', executable='quadrotor_dynamics_node', name='quadrotor_dynamics', output='screen'),
        Node(package='drone_controller', executable='position_controller_node', name='position_controller', output='screen'),
        
        # 将统一参数直接喂给规划大脑和地图服务器
        Node(
            package='drone_planner', executable='square_mission_node', name='square_mission', 
            parameters=[{'exp_mode': current_exp}], output='screen'
        ),
        Node(
            package='drone_map', executable='map_server_node', name='map_server', 
            parameters=[{'exp_mode': current_exp}], output='screen'
        ),
        
        Node(package='rviz2', executable='rviz2', name='rviz2', arguments=['-d', rviz_config_path], output='screen')
    ])
