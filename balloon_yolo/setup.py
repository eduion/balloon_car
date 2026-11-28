from setuptools import find_packages, setup

package_name = 'balloon_yolo'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (
            'share/' + package_name + '/models',
            ['models/balloon_yolov8n_best.pt']
        ),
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
            'yolo_node = balloon_yolo.yolo_node:main',
            'web_video_node = balloon_yolo.web_video_node:main',
        ],
    },
)
