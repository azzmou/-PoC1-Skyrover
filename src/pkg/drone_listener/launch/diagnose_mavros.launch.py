from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        SetEnvironmentVariable('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp'),
        SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '0'),
        SetEnvironmentVariable('FASTDDS_SHM_TRANSPORT_DISABLE', '1'),
        # "Cancella" discovery server
        SetEnvironmentVariable('ROS_DISCOVERY_SERVER', ''),

        Node(
            package='drone_listener',
            executable='drone_info_listener',
            name='drone_info_listener',
            output='screen',
            arguments=['--ros-args', '--log-level', 'info'],
            parameters=[{
                'pose_topic': '/mavros/local_position/pose',
                'imu_topic':  '/mavros/imu/data',
                'battery_topic': '/mavros/battery',
            }],
        ),
    ])
