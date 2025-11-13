from setuptools import setup, find_packages

package_name = 'rover_rl_navigation'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(include=[package_name, package_name + '.*']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=[
        'setuptools',
        'gymnasium',
        'numpy',
        'stable-baselines3',
        'torch',
    ],
    zip_safe=True,
    maintainer='Azzeddine',
    maintainer_email='azzmou31@gmail.com',
    description='RL Navigation package for ROS2 rover',
    license='MIT',
    entry_points={
        'console_scripts': [
            'train_rl = rover_rl_navigation.train_rl:main',
        ],
    },
)
