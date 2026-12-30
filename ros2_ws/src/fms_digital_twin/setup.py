from glob import glob
from setuptools import setup

package_name = 'fms_digital_twin'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/web', glob('web/*')),
        ('share/' + package_name + '/config', glob('config/*')),
        ('share/' + package_name + '/rviz', glob('rviz/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='student',
    maintainer_email='student@example.com',
    description='Digital twin FMS (HETHONG) tren ROS 2 + Gazebo voi robot vi sai kieu TurtleBot 4',
    license='MIT',
    entry_points={
        'console_scripts': [
            'fms_server = fms_digital_twin.fms_server:main',
            'agv_controller = fms_digital_twin.agv_controller:main',
            'agv_real = fms_digital_twin.agv_real:main',
            'localizer = fms_digital_twin.localizer:main',
            'panel = fms_digital_twin.panel:main',
            'world_gen = fms_digital_twin.world_gen:main',
        ],
    },
)
