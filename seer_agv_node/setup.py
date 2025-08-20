from setuptools import find_packages, setup

package_name = 'seer_agv_node'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        # ROS 2 resource index
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        # package.xml
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='flexiv_intern',
    maintainer_email='guillaume.ahhot@gmail.com',
    description='Seer AGV ROS2 Node package',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # Python node executable
            'seer_agv_node = seer_agv_node.seer_agv_node:main',
        ],
    },
)

