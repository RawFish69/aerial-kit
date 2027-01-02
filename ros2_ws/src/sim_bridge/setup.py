from setuptools import setup

package_name = 'sim_bridge'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools', 'numpy'],
    zip_safe=True,
    maintainer='Maintainer',
    maintainer_email='maintainer@example.com',
    description='Simulation backend adapters for MuJoCo and fast sim',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'fastsim_backend_adapter_node = sim_bridge.fastsim_backend_adapter_node:main',
            'fixedwing_backend_adapter_node = sim_bridge.fixedwing_backend_adapter_node:main',
            'multirotor_backend_adapter_node = sim_bridge.multirotor_backend_adapter_node:main',
            'swarm_backend_adapter_node = sim_bridge.swarm_backend_adapter_node:main',
            'swarm_formation_node = sim_bridge.swarm_formation_node:main',
        ],
    },
)
