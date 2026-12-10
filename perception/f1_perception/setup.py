from glob import glob

from setuptools import find_packages, setup

package_name = 'f1_perception'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml') + glob('config/*.npz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='2026 AI Boot Camp',
    maintainer_email='2026-ai-boot-camp@example.com',
    description='Perception: yellow-tape lane center from the camera',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'lane_detection_node = f1_perception.lane_detection_node:main',
            'train_tape = f1_perception.train_tape:main',
            'check_mask = f1_perception.check_mask:main',
            'sim_camera_node = f1_perception.sim_camera_node:main',
            'lane_obstacle_node = f1_perception.lane_obstacle_node:main',
        ],
    },
)
