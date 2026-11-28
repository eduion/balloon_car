from setuptools import find_packages, setup

package_name = 'balloon_robot_pi'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='wilson',
    maintainer_email='wilson@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'camera_node = balloon_robot_pi.camera_node:main',
            'web_video_node = balloon_robot_pi.web_video_node:main',
            'arduino_bridge_node = balloon_robot_pi.arduino_bridge_node:main',
            'decision_node = balloon_robot_pi.decision_node:main',
        ],
    },
)
