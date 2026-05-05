from setuptools import find_packages, setup

package_name = 'drone_explore'

setup(
    name=package_name,
    version='0.2.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/explore.launch.py']),
        ('share/' + package_name + '/config', ['config/explore_params.yaml']),
        ('share/' + package_name + '/web', ['web/index.html', 'web/app.js', 'web/style.css']),
    ],
    install_requires=['setuptools', 'numpy'],
    zip_safe=True,
    maintainer='dev',
    maintainer_email='dev@example.com',
    description='3D autonomous exploration system for UAVs',
    license='MIT',
    entry_points={
        'console_scripts': [
            'mapper_3d = drone_explore.nodes.mapper_node:main',
            'explorer = drone_explore.nodes.explorer_node:main',
            'planner_3d = drone_explore.nodes.planner_node:main',
            'flight_controller = drone_explore.nodes.flight_controller_node:main',
            'perception = drone_explore.nodes.perception_node:main',
            'visualizer = drone_explore.nodes.visualizer_node:main',
        ],
    },
)
