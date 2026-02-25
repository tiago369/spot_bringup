from launch_ros.actions import Node
from launch import LaunchDescription


def generate_launch_description():

    pcl_merged_decoder_node = Node(
        package = 'point_cloud_transport',
        executable = 'republish',
        name = 'republish_spot_merged_decoder',
        output = 'screen',
        parameters = [{
            'in_transport': 'draco',
            'out_transport': 'raw',
        }],
        remappings = [
            ('in/draco', '/spot/pointcloud/merged/compressed'),
            ('out', '/spot/pointcloud/merged/uncompressed')
        ]
    )

    pcl_hand_decoder_node = Node(
        package = 'point_cloud_transport',
        executable = 'republish',
        name = 'republish_spot_hand_decoder',
        output = 'screen',
        parameters = [{
            'in_transport': 'draco',
            'out_transport': 'raw',
        }],
        remappings = [
            ('in/draco', '/spot/pointcloud/hand/compressed'),
            ('out', '/spot/pointcloud/hand/uncompressed')
        ]
    )

    return LaunchDescription([
        pcl_merged_decoder_node,
        pcl_hand_decoder_node
    ])