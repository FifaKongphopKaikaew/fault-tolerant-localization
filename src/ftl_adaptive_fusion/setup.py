from setuptools import find_packages, setup

package_name = 'ftl_adaptive_fusion'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='FTL project',
    maintainer_email='todo@example.com',
    description='Adaptive fusion: sensor gate, state machine, speed limit, map->odom keeper.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'fusion_gate = ftl_adaptive_fusion.gate_node:main',
            'supervisor = ftl_adaptive_fusion.supervisor_node:main',
            'map_odom_keeper = ftl_adaptive_fusion.map_odom_keeper_node:main',
        ],
    },
)
