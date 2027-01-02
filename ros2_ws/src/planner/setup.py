from setuptools import setup

package_name = 'planner'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Maintainer',
    maintainer_email='maintainer@example.com',
    description='ROS2 planner service package for UAV trajectories',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
    'planner_server_node = planner.planner_server_node:main',
        ],
    },
)
