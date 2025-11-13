from glob import glob
from setuptools import setup

package_name = 'drone_listener'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@todo.todo',
    description='Simple MAVROS pose listener',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'rover_follow_drone = drone_listener.rover_follow_drone:main',
            'drone_follow_cmdvel = drone_listener.drone_follow_cmdvel:main',
            'drone_to_rover_goal = drone_listener.drone_to_rover_goal:main',
            'drone_info_listener = drone_listener.drone_info_listener:main',
            'drone_subscriber = drone_listener.drone_subscriber:main',
        ],
    },
)
