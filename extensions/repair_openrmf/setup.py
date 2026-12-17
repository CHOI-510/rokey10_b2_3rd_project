from glob import glob
from setuptools import setup

setup(
    name='repair_openrmf', version='0.1.0', packages=['repair_openrmf'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/repair_openrmf']),
        ('share/repair_openrmf', ['package.xml', 'RMF_RUNBOOK.md']),
        ('share/repair_openrmf/config', glob('config/*.yaml')),
        ('share/repair_openrmf/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    entry_points={'console_scripts': [
        'control_node = repair_openrmf.control:main',
        'rmf_graph = repair_openrmf.rmf_graph:main',
    ]},
)
