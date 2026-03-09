import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from ament_index_python.packages import get_package_share_directory
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    spot_driver_dir = get_package_share_directory('spot_driver')
    spot_bringup_dir = get_package_share_directory('spot_bringup')

    config_file_path = os.path.join(spot_bringup_dir, 'config', 'spot_config.yaml')

    launch_talker_arg = DeclareLaunchArgument(
        'launch_talker',
        default_value='True',
        description='Whether to launch the point cloud merger and encoder nodes'
    )

    launch_arm_arg = DeclareLaunchArgument(
        'launch_arm',
        default_value='True',
        description='Whether to launch the point cloud merger and encoder nodes'
    )

    launch_arguments = {
        'config_file': config_file_path,
        'launch_image_publishers': 'True',
        'publish_point_clouds': 'True',
        'uncompress_images': 'True',
        'publish_compressed_images': 'True',
        'stitch_front_images': 'True'
    }

    spot_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(spot_driver_dir, 'launch', 'spot_driver.launch.py')),
        launch_arguments=launch_arguments.items()
    )

    talker_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(spot_bringup_dir, 'launch', 'spot_pcl_talker.launch.py')
            ),
        condition=IfCondition(LaunchConfiguration('launch_talker'))
    )

    arm_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(spot_bringup_dir, 'launch', 'spot_arm.launch.py')
            ),
        condition=IfCondition(LaunchConfiguration('launch_arm'))
    )

    return LaunchDescription([
        launch_talker_arg,
        launch_arm_arg,
        spot_launch,
        talker_launch,
        arm_launch
    ])