from setuptools import find_packages, setup

package_name = 'f1_localization'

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
    maintainer='2026 AI Boot Camp',
    maintainer_email='2026-ai-boot-camp@example.com',
    description='VESC odometry with separate left/right steering gains (vesc_odom_node)',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'vesc_odom_node = f1_localization.vesc_odom_node:main',
        ],
    },
)
