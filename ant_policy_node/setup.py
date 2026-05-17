from setuptools import find_packages, setup

package_name = 'ant_policy_node'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ant',
    maintainer_email='antaub11@gmail.com',
    description='ANT policy node for AIC competition',
    license='Apache-2.0',
    entry_points={},
)
