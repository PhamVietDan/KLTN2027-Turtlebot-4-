"""Định vị robot thật bằng LiDAR và hiển thị trên RViz (không điều khiển robot).

    ros2 launch fms_digital_twin localization.launch.py robots:=robot1
    ros2 launch fms_digital_twin localization.launch.py robots:=robot1,robot2,robot3
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory('fms_digital_twin'))
    cfg = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument('robots', default_value='robot1', description='vd robot1,robot2,robot3'),
        DeclareLaunchArgument('map', default_value='warehouse_11x8.json',
                              description='Bản đồ lưới có file .real.yaml đi kèm'),
        DeclareLaunchArgument('waypoints', default_value='',
                              description='File waypoint (waypoints/*.yaml); có thì dùng thay cho map:='),
        DeclareLaunchArgument('hethong_path', default_value='', description='Thư mục HETHONG (trống: tự tìm)'),
        DeclareLaunchArgument('publish_tf', default_value='true',
                              description='Phát TF map->odom lên /<robot>/tf, thay AMCL'),
        DeclareLaunchArgument('rviz', default_value='true', description='Mở RViz'),
        DeclareLaunchArgument('view', default_value='localization', description='Khung nhìn RViz: localization | warehouse2'),
        SetEnvironmentVariable('CYCLONEDDS_URI', f"file://{share / 'config' / 'cyclonedds_multi.xml'}"),
        Node(package='fms_digital_twin', executable='localizer', namespace='fms', name='localizer', output='screen',
             parameters=[{'robots': ParameterValue(cfg('robots'), value_type=str), 'map': cfg('map'),
                          'waypoints': ParameterValue(cfg('waypoints'), value_type=str),
                          'hethong_path': ParameterValue(cfg('hethong_path'), value_type=str),
                          'publish_tf': ParameterValue(cfg('publish_tf'), value_type=bool)}]),
        # Mọi dữ liệu hiển thị đã ở frame "map"; TF này chỉ để RViz biết frame đó tồn tại
        Node(package='tf2_ros', executable='static_transform_publisher', namespace='fms', name='map_frame',
             remappings=[('/tf_static', '/fms/tf_static')],
             arguments=['--frame-id', 'map', '--child-frame-id', 'fms_map']),
        Node(package='rviz2', executable='rviz2', namespace='fms', name='rviz', output='log',
             arguments=['-d', [str(share / 'rviz') + '/', cfg('view'), '.rviz']],
             remappings=[('/tf', '/fms/tf'), ('/tf_static', '/fms/tf_static')],
             condition=IfCondition(cfg('rviz'))),
    ])
