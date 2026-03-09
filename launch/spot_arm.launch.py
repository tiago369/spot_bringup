import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    spot_bringup_dir = get_package_share_directory('spot_bringup')
    spot_ros2_control_dir = get_package_share_directory('spot_ros2_control')

    config_file_path = os.path.join(spot_bringup_dir, 'config', 'arm_config.yaml')

    launch_moveit_arg = DeclareLaunchArgument(
        'launch_moveit',
        default_value='true',
        description='Launch MoveIt2 for arm control'
    )

    ros2_control_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(spot_ros2_control_dir, 'launch', 'spot_ros2_control.launch.py')
        ),
        launch_arguments={'config_file': config_file_path}.items()
    )

    moveit_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(spot_ros2_control_dir, 'launch', 'spot_moveit.launch.py')
        ),
        launch_arguments={'config_file': config_file_path}.items(),
        condition=IfCondition(LaunchConfiguration('launch_moveit'))
    )

    return LaunchDescription([
        launch_moveit_arg,
        ros2_control_launch,
        moveit_launch,
    ])