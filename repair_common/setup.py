from pathlib import Path

from setuptools import find_packages, setup

package_name = 'repair_common'
config_groups = {}
for config in sorted(Path('config').rglob('*.yaml')):
    config_groups.setdefault(config.parent.as_posix(), []).append(config.as_posix())


setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        *(('share/' + package_name + '/' + directory, files)
          for directory, files in config_groups.items()),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='B2',
    maintainer_email='team@example.com',
    description='공용 이름과 설정',
    license='Apache-2.0',
)
