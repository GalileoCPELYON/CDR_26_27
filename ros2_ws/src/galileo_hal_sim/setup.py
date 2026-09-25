from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'galileo_hal_sim'

setup(
    name=package_name,
    version='0.2.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    package_data={'': ['py.typed']},
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Équipe Galileo',
    maintainer_email='maxime.barthomeuf@gmail.com',
    description='HAL simulation : pont Gazebo imitant le mouvement 3 temps.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'hal_sim = galileo_hal_sim.hal_sim_node:main',
            'cmd_watchdog = galileo_hal_sim.watchdog_node:main',
            'wait_ready = galileo_hal_sim.readiness_node:main',
            'start_cord = galileo_hal_sim.start_cord_node:main',
            'actuators = galileo_hal_sim.actuators_node:main',
        ],
    },
)
