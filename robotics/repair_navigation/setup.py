from glob import glob

from setuptools import find_packages, setup

package_name = 'repair_navigation'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/repair_navigation/params/multi_robot', glob('params/multi_robot/*.yaml')),
        ('share/repair_navigation/behavior_trees', glob('behavior_trees/*.xml')),
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/params', [f for f in glob('params/*') if not __import__('os').path.isdir(f)]),
        ('share/' + package_name + '/maps', glob('maps/*.yaml') + glob('maps/*.pgm')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='B2',
    maintainer_email='team@example.com',
    description='주행 서버',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'move_to_server = repair_navigation.move_to_server:main',
            'encounter_coordinator = repair_navigation.encounter_coordinator:main',
            'ground_truth_localization = repair_navigation.ground_truth_localization:main',
            'wheel_odometry = repair_navigation.wheel_odometry:main',
            'odom_compare = repair_navigation.tools.odom_compare:main',
            'fake_move_to_server = repair_navigation.fake_move_to_server:main',
        ],
    },
)
