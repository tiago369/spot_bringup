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
                '/depth_registered/back/points',
                '/depth_registered/frontleft/points',
                '/depth_registered/frontright/points',
                '/depth_registered/hand/points',
                '/depth_registered/left/points',
                '/depth_registered/right/points'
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
            ('in', '/depth_registered/hand/points'),
            ('out/draco', '/spot/pointcloud/hand/compressed')
        ]
    )

    return LaunchDescription([
        pcl_merger_node,
        pcl_merged_encoder_node,
        pcl_hand_encoder_node
    ])