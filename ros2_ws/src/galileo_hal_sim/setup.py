from setuptools import find_packages, setup

package_name = 'galileo_hal_sim'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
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
        ],
    },
)
