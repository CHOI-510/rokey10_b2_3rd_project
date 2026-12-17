from setuptools import find_packages, setup

package_name = 'repair_database'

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
    description='정비소 SQLite 영속화 및 리포트',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'db_report = repair_database.db_report:main',
        ],
    },
)
