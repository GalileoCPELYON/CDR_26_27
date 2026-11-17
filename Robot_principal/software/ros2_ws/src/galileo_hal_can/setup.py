import os

from setuptools import find_packages, setup

package_name = 'galileo_hal_can'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), ['config/hal_can.yaml']),
    ],
    package_data={'': ['py.typed']},
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Équipe Galileo',
    maintainer_email='maxime.barthomeuf@gmail.com',
    description=(
        'Backend CAN du HAL : la carte moteurs et la carte actionneurs '
        'à travers le catalogue CAN.'
    ),
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'hal_can = galileo_hal_can.hal_can_node:main',
            'actuators = galileo_hal_can.actuators_node:main',
        ],
    },
)
