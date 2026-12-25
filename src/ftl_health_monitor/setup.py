from setuptools import find_packages, setup

package_name = 'ftl_health_monitor'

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
    description='Per-sensor health monitoring published on /diagnostics.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'health_monitor = ftl_health_monitor.health_monitor_node:main',
        ],
    },
)
