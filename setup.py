# Copyright (c) 2026 Hayashi Masayuki
# SPDX-License-Identifier: BSD-3-Clause
from setuptools import find_packages, setup

package_name = 'range_guard'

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
    maintainer='Hayashi Masayuki',
    maintainer_email='uruchi884@users.noreply.github.com',
    description='Limit forward robot velocity using a range sensor and ROS 2 topics.',
    license='BSD-3-Clause',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'range_guard = range_guard.range_guard_node:main',
        ],
    },
)
