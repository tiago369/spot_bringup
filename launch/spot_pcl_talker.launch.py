from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    pcl_merger_node = Node(
        package='spot_bringup',
        executable='pointcloud_merger_node',
        name='pointcloud_merger',
        output='screen',
        parameters=[{
            # Adicione ou remova tópicos conforme necessário
            'input_topics': [
            '/depth_registered/back/points',
            '/depth_registered/frontleft/points',
            '/depth_registered/frontright/points',
            '/depth_registered/hand/points',
            '/depth_registered/left/points',
            '/depth_registered/right/points',
            ],
            'output_frame': 'body',
            'output_topic': '/spot/pointcloud/merged',
            'publish_rate': 6.0,
            'max_age_sec': 1.0,
        }],
        )

    pcl_merged_encoder_node = Node(
        package = 'point_cloud_transport',
        executable = 'republish',
        name = 'republish_spot_merged_encoder',
        output = 'screen',
        # point_cloud_transport's republish (Humble) reads the transports
        # from parameters, not positional args: with arguments=['draco']
        # out_transport stays empty and it republishes raw on /out.
        parameters = [{
            'in_transport': 'raw',
            'out_transport': 'draco',
        }],
        remappings = [
            ('in', '/spot/pointcloud/merged'),
            ('out/draco', '/spot/pointcloud/merged/compressed')
        ]
    )

    pcl_hand_encoder_node = Node(
        package = 'point_cloud_transport',
        executable = 'republish',
        name = 'republish_spot_encoder',
        output = 'screen',
        # point_cloud_transport's republish (Humble) reads the transports
        # from parameters, not positional args: with arguments=['draco']
        # out_transport stays empty and it republishes raw on /out.
        parameters = [{
            'in_transport': 'raw',
            'out_transport': 'draco',
        }],
        remappings = [
            ('in', '/depth_registered/hand/points'),
            ('out/draco', '/spot/pointcloud/hand/compressed')
        ]
    )

    return LaunchDescription([
        pcl_merger_node,
        pcl_merged_encoder_node,
        pcl_hand_encoder_node
    ])