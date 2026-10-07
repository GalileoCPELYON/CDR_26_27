from setuptools import find_packages, setup

package_name = 'galileo_sim_operator'

setup(
    name=package_name,
    version='0.2.0',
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
    description='Simulation : les mains de l’opérateur (placement du robot dans Gazebo).',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'sim_operator = galileo_sim_operator.sim_operator_node:main',
        ],
    },
)
