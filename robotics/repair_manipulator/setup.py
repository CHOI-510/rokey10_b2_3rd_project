from glob import glob

from setuptools import find_packages, setup

package_name = 'repair_manipulator'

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
    maintainer='B2',
    maintainer_email='team@example.com',
    description='팔 서버',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'pick_place_server = repair_manipulator.pick_place_server:main',
            'fake_pick_place_server = repair_manipulator.fake_pick_place_server:main',
            'cooperative_bridge_server = repair_manipulator.cooperative_bridge_server:main',
            'manip_task_server = repair_manipulator.manip_task_server:main',
            'fake_manip_task_server = repair_manipulator.fake_manip_task_server:main',
        ],
    },
)
