import os
from glob import glob
from setuptools import setup

package_name = 'arcus_sysid'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        (os.path.join('share', package_name), ['package.xml', 'README.md']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'profiles'), glob('profiles/*.yaml')),
    ],
    install_requires=['setuptools', 'PyYAML'],
    zip_safe=True,
    author='ARCUS',
    maintainer='ARCUS',
    description='System identification commander: plays excitation profiles through arcus_master',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'sysid_commander = arcus_sysid.commander_node:main',
            'sysid_profile = arcus_sysid.profiles:main',
            'sysid_record = arcus_sysid.recorder:main',
        ],
    },
)
