from glob import glob
from setuptools import find_packages, setup

package_name = 'repair_equipment'
setup(
    name=package_name, version='0.1.0', packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='B2', maintainer_email='team@example.com',
    description='Optional simulation equipment scaffold', license='Apache-2.0',
    entry_points={'console_scripts': [
        'fake_equipment_server = repair_equipment.fake_equipment_server:main',
        'equipment_bridge_server = repair_equipment.equipment_bridge_server:main',
    ]},
)
