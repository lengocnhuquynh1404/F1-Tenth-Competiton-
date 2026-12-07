from setuptools import setup

package_name = 'controllers'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/four_cars.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='F1TENTH Student Team',
    maintainer_email='maintainer@example.com',
    description='F1TENTH controllers for static obstacle avoidance and multi-car overtaking.',
    license='MIT',
    entry_points={
        'console_scripts': [
            # Register ROS node entry points here when their implementations are ready.
            # 'ego_overtake_node = controllers.ego_overtake_node:main',
            # 'opponent_controller = controllers.opponent_controller:main',
            # 'race_monitor = controllers.race_monitor:main',
        ],
    },
)
