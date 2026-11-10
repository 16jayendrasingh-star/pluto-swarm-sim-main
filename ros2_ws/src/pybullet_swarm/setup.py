from setuptools import find_packages, setup

package_name = 'pybullet_swarm'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/swarm.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='joker',
    maintainer_email='joker@todo.todo',
    description='PyBullet Drone Swarm simulation and ROS 2 control stack',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'sim_node = pybullet_swarm.sim_node:main',
            'tracker_node = pybullet_swarm.tracker_node:main',
            'planner_node = pybullet_swarm.planner_node:main',
            'run_swarm = pybullet_swarm.run_pybullet_swarm:run',
        ],
    },
)
