"""Install the trajectory generator ROS package."""

from setuptools import find_packages, setup

package_name = 'trajectory_generator'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/config', ['config/example.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ubuntu',
    maintainer_email='litvinonikita4004@gmail.com',
    description='Piecewise-linear loading trajectories for the FSR stand',
    license='TODO: License declaration',
    extras_require={
        'test': ['pytest'],
    },
    entry_points={
        'console_scripts': [
            'trajectory_generator_node = '
            'trajectory_generator.ros.trajectory_generator_node:main'
        ],
    },
)
