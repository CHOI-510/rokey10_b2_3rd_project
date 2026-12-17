from setuptools import find_packages, setup

package_name = 'repair_vision'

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
    maintainer='B2',
    maintainer_email='team@example.com',
    description='비전 서버',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'detect_server = repair_vision.detect_server:main',
            'navigation_vision = repair_vision.navigation.node:main',
            'surveillance_vision = repair_vision.surveillance.node:main',
            'fake_detect_server = repair_vision.fake_detect_server:main',
        ],
    },
)
