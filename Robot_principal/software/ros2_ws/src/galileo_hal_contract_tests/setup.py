from setuptools import find_packages, setup


package_name = 'galileo_hal_contract_tests'

setup(
    name=package_name,
    version='0.2.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    package_data={'': ['py.typed']},
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Équipe Galileo',
    maintainer_email='maxime.barthomeuf@gmail.com',
    description='Reusable black-box contract tests for Galileo HAL backends.',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
)
