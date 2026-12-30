"""Digital Twin FMS — Gazebo Harmonic + đội robot vi sai kiểu TurtleBot 4 + FMS HETHONG + dashboard web.

    ros2 launch fms_digital_twin digital_twin.launch.py                      # Gazebo, bản đồ Macdinh, 5 xe
    ros2 launch fms_digital_twin digital_twin.launch.py robot_count:=3
    ros2 launch fms_digital_twin digital_twin.launch.py sim:=kinematic       # không cần Gazebo
    ros2 launch fms_digital_twin digital_twin.launch.py map:=map13x13.json algorithm:=ca_hungarian
    ros2 launch fms_digital_twin digital_twin.launch.py sim:=real map:=warehouse2_11x8.json robots:=robot1,robot2   # TurtleBot 4 thật

Dashboard: http://localhost:8080
"""
import json
import math
import os
from pathlib import Path

from launch import LaunchDescription
from ament_index_python.packages import get_package_share_directory
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from fms_digital_twin import twin_config as tc
from fms_digital_twin.world_gen import write_world

ARGS = {
    'sim': ('gazebo', 'gazebo | kinematic (không cần Gazebo, robot mô hình lý tưởng) | real (TurtleBot 4 thật)'),
    'map': ('Macdinh.json', 'Tên file trong HETHONG/map hoặc đường dẫn tuyệt đối'),
    'robot_count': ('5', 'Số robot (lấy theo start_poses của bản đồ, tối đa 8)'),
    'cell_m': ('0.5', 'Kích thước 1 ô lưới trong Gazebo (m). Robot Ø0.34 m nên cần >= 0.45'),
    'algorithm': ('ca_pso', 'ca_pso | ca_pso_distance | ca_hungarian | a_pso'),
    'http_port': ('8080', 'Cổng web dashboard'),
    'hethong_path': ('', 'Đường dẫn thư mục HETHONG (để trống: tự tìm)'),
    'lidar': ('true', 'Gắn LiDAR 2D (/tbN/scan) cho robot'),
    'gui': ('true', 'Mở giao diện Gazebo'),
    'autostart': ('false', 'Tự bấm Khởi động sau khi robot online'),
    'linear_speed': ('', 'Tốc độ tiến tối đa (m/s); trống = 0.25, robot thật 0.15'),
    'angular_speed': ('', 'Tốc độ quay (rad/s); trống = 1.5708, robot thật 0.5'),
    'robots': ('robot1', 'Chỉ sim:=real: các robot thật sẽ chạy, vd robot1,robot2,robot3'),
    'localization': ('global', 'Chỉ sim:=real: global (tự tìm vị trí trên cả bản đồ, robot đứng đâu cũng được) | '
                               'amcl (robot phải ở sẵn ô xuất phát) | false (đã chạy localization.launch.py riêng)'),
    'set_initial_pose': ('true', 'Chỉ localization:=amcl: tự báo AMCL rằng robot đang ở ô xuất phát'),
    'rviz': ('false', 'Chỉ localization:=global: mở thêm RViz'),
}


def _setup(context):
    get = lambda k: LaunchConfiguration(k).perform(context)
    sim = get('sim')
    het = tc.find_hethong(get('hethong_path') or None)
    map_path = tc.resolve_map(het, get('map'))
    data = tc.load_map(map_path)
    if sim == 'real':
        return _setup_real(get, het, map_path, data)
    if sim not in ('gazebo', 'kinematic'):
        raise ValueError(f'sim:={sim} không hợp lệ (gazebo | kinematic | real)')
    robots = tc.robot_list(data, int(get('robot_count')))
    cell = float(get('cell_m'))
    axes = tc.load_axes(map_path, data, cell)
    if sim == 'gazebo' and axes[0] != [i * cell for i in range(len(axes[0]))]:
        raise ValueError(f'{map_path.name} có cột/hàng không đều, chỉ chạy được với sim:=real hoặc sim:=kinematic')
    lidar = get('lidar').lower() == 'true'
    speed = float(get('linear_speed') or 0.25)
    ang = float(get('angular_speed') or 1.5708)

    actions = [LogInfo(msg=f'[digital_twin] HETHONG={het}  map={map_path.name}  robots='
                           + ', '.join(f"{r['name']}->/{r['ns']}" for r in robots))]
    mode = 'kinematic' if sim == 'kinematic' else 'gazebo'
    if mode == 'gazebo':
        world = write_world(data, robots, cell,
                            Path.home() / '.ros' / 'fms_digital_twin' / f'{map_path.stem}_{len(robots)}.sdf', lidar)
        gz_args = ['-r', str(world)] + ([] if get('gui').lower() == 'true' else ['-s'])
        actions.append(ExecuteProcess(cmd=['gz', 'sim', *gz_args], output='screen',
                                      additional_env={'GZ_SIM_RESOURCE_PATH': os.environ.get('GZ_SIM_RESOURCE_PATH', '')}))
        bridge = ['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']
        for r in robots:
            ns = r['ns']
            bridge += [f'/{ns}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
                       f'/{ns}/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry']
            if lidar:
                bridge.append(f'/{ns}/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan')
        actions.append(Node(package='ros_gz_bridge', executable='parameter_bridge', name='gz_bridge',
                            arguments=bridge, output='screen'))

    for r in robots:
        actions.append(Node(package='fms_digital_twin', executable='agv_controller', namespace=r['ns'],
                            name='agv_controller', output='screen',
                            parameters=[{'mode': mode, 'cell_m': cell, 'start_x': r['x'], 'start_y': r['y'],
                                         'start_heading': 'NESW'.index(r['heading']), 'linear_speed': speed,
                                         'col_x': axes[0], 'row_y': axes[1], 'angular_speed': ang}]))
    actions.append(Node(package='fms_digital_twin', executable='fms_server', name='fms_server', output='screen',
                        parameters=[{'hethong_path': str(het), 'map': str(map_path), 'robot_count': len(robots),
                                     'cell_m': cell, 'algorithm': get('algorithm'),
                                     'http_port': int(get('http_port')), 'linear_speed': speed,
                                     'angular_speed': ang, 'autostart': get('autostart').lower() == 'true'}]))
    return actions


def _setup_real(get, het, map_path, data):
    real = tc.load_real(map_path, het)
    ns_map = tc.real_ns_map(real, get('robots'))
    robots = tc.robot_list(data, len(ns_map), ns_map)
    axes = tc.load_axes(map_path, data, float(real['cell_m']))
    cell = float(real['cell_m'])               # kích thước ô lấy từ .real.yaml, bỏ qua cell_m:=
    speed = float(get('linear_speed') or 0.15)
    ang = float(get('angular_speed') or 0.5)
    share = Path(get_package_share_directory('fms_digital_twin'))

    actions = [
        LogInfo(msg=f'[digital_twin] ROBOT THẬT  map={map_path.name}  ô={cell} m  '
                    + ', '.join(f'{n}->/{ns}' for n, ns in ns_map.items())),
        # Mặc định CycloneDDS không đủ chỉ số participant cho AMCL của nhiều robot
        SetEnvironmentVariable('CYCLONEDDS_URI', f"file://{share / 'config' / 'cyclonedds_multi.xml'}")]
    if get('autostart').lower() == 'true':
        actions.append(LogInfo(msg='[digital_twin] sim:=real bỏ qua autostart, hãy bấm "Khởi động" trên dashboard'))
    loc = {'true': 'amcl'}.get(get('localization').lower(), get('localization').lower())
    if loc not in ('global', 'amcl', 'false'):
        raise ValueError(f'localization:={loc} không hợp lệ (global | amcl | false)')
    if loc == 'global':
        view = tc.rviz_view(share, real['scan_map'])
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch' / 'localization.launch.py')),
            launch_arguments={'robots': ','.join(ns_map.values()), 'map': str(map_path), 'hethong_path': str(het),
                              'waypoints': '', 'publish_tf': 'true', 'rviz': get('rviz'), 'view': view}.items()))
    for r in robots:
        ns = ns_map[r['name']]
        if loc == 'amcl':
            # Zenoh bridge đôi khi làm mất khớp tĩnh này, AMCL không chạy được nếu thiếu
            actions.append(Node(package='tf2_ros', executable='static_transform_publisher', name=f'{ns}_lidar_tf',
                                namespace='fms', remappings=[('/tf_static', f'/{ns}/tf_static')],
                                arguments=['--x', '-0.040', '--z', '0.193', '--yaw', '1.5707963',
                                           '--frame-id', 'base_link', '--child-frame-id', 'rplidar_link']))
            actions.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(Path(get_package_share_directory('turtlebot4_navigation'))
                                                  / 'launch' / 'localization.launch.py')),
                # autostart: phải ghi rõ, nếu không giá trị autostart=false của launch này lọt vào Nav2
                launch_arguments={'namespace': f'/{ns}', 'map': real['scan_map'], 'autostart': 'true',
                                  'params': str(share / 'config' / 'amcl_real.yaml')}.items()))
        actions.append(Node(package='fms_digital_twin', executable='agv_real', namespace=r['ns'],
                            name='agv_controller', output='screen',
                            remappings=[('/tf', f'/{ns}/tf'), ('/tf_static', f'/{ns}/tf_static')],
                            parameters=[{'mode': 'real', 'robot_ns': ns, 'cell_m': cell,
                                         'start_x': r['x'], 'start_y': r['y'],
                                         'start_heading': 'NESW'.index(r['heading']),
                                         'linear_speed': speed, 'linear_accel': 0.3, 'angular_speed': ang,
                                         'origin_x': float(real['origin_x']), 'origin_y': float(real['origin_y']),
                                         'origin_yaw': float(real['yaw_rad']), 'scan_map': real['scan_map'],
                                         'col_x': axes[0], 'row_y': axes[1],
                                         'lidar_correction': tc.lidar_correction(share / 'config', ns, real['scan_map']),
                                         'stop_distance': float(real.get('stop_distance_m', 0.36)),
                                         'set_initial_pose': loc == 'amcl' and get('set_initial_pose').lower() == 'true'}]))
    actions.append(Node(package='fms_digital_twin', executable='fms_server', name='fms_server', output='screen',
                        parameters=[{'hethong_path': str(het), 'map': str(map_path), 'robot_count': len(robots),
                                     'ns_map': json.dumps(ns_map), 'cell_m': cell, 'algorithm': get('algorithm'),
                                     'http_port': int(get('http_port')), 'linear_speed': speed,
                                     'linear_accel': 0.3, 'angular_speed': ang, 'autostart': False}]))
    return actions


def generate_launch_description():
    decl = [DeclareLaunchArgument(k, default_value=v, description=d) for k, (v, d) in ARGS.items()]
    return LaunchDescription(decl + [OpaqueFunction(function=_setup)])
