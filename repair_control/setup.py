from setuptools import find_packages, setup

package_name = 'repair_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    zip_safe=True,
    maintainer='B2',
    maintainer_email='team@example.com',
    description='관제 노드',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'control_node = repair_control.control_node:main',
            'cli = repair_control.cli:main',
            'coop_recover = repair_control.coop_recover:main',
            'fake_cooperative_executor = repair_control.fake_cooperative_executor:main',
            'db_report = repair_database.db_report:main',
        ],
    },
)
