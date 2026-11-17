from glob import glob
import os

from setuptools import find_packages, setup


package_name = 'galileo_config'

setup(
    name=package_name,
    version='0.2.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'schema'), glob('schema/*.json')),
    ],
    package_data={'': ['py.typed']},
    install_requires=['jsonschema', 'PyYAML', 'setuptools'],
    zip_safe=True,
    maintainer='Équipe Galileo',
    maintainer_email='maxime.barthomeuf@gmail.com',
    description='Versioned field and mechanical configuration for Galileo.',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
)
