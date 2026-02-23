from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    pcl_merger_node = Node(
        package = 'pcl_ros',
        executable = 'pointcloud_concatenate_data_synchronizer',
        name = 'pointcloud_concatenate_data_synchronizer',
        output = 'screen',
        parameters = [{
            'input_topics': [
                '/spot/depth/frontleft/points',
                '/spot/depth/frontright/points',
                '/spot/depth/left/points',
                '/spot/depth/right/points',
                '/spot/depth/back/points',
                '/spot/depth/hand/points'
            ],
            'output_frame': 'body',
            'aproximate_sync': True,
            'queue_size': 10,
        }],
        remappings = [
            ('output', '/spot/pointcloud/merged')
        ]
    )

    pcl_merged_encoder_node = Node(
        package = 'point_cloud_transport',
        executable = 'republish',
        name = 'republish_spot_merged_encoder',
        output = 'screen',
        arguments = ['draco'],
        remmappings = [
            ('in', '/spot/pointcloud/merged'),
            ('out/draco', '/spot/pointcloud/merged/compressed')
        ]
    )

    pcl_hand_encoder_node = Node(
        package = 'point_cloud_transport',
        executable = 'republish',
        name = 'republish_spot_encoder',
        output = 'screen',
        arguments = ['draco'],
        remmappings = [
            ('in', '/spot/depth/hand/points'),
            ('out/draco', '/spot/pointcloud/hand/compressed')
        ]
    )

    return LaunchDescription([
        pcl_merger_node,
        pcl_merged_encoder_node,
        pcl_hand_encoder_node
    ])