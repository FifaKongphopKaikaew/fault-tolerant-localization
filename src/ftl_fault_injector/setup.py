from setuptools import find_packages, setup

package_name = 'ftl_fault_injector'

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
    description='Scripted sensor fault injection for odometry, IMU and LiDAR.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'fault_injector = ftl_fault_injector.fault_injector_node:main',
        ],
    },
)
