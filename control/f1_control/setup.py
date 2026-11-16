from glob import glob

from setuptools import find_packages, setup

package_name = 'f1_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='2026 AI Boot Camp',
    maintainer_email='2026-ai-boot-camp@example.com',
    description='Control: raceline and lane Pure Pursuit followers',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'raceline_follow_node = f1_control.raceline_follow_node:main',
            'lane_follow_node = f1_control.lane_follow_node:main',
        ],
    },
)
