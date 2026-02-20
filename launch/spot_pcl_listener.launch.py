
from xml.dom import Node


def generate_launch_description():

    pcl_decoder_node = Node(
        package = 'point_cloud_transport',
        executable = 'republish',
        name = 'republish_spot_decoder',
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