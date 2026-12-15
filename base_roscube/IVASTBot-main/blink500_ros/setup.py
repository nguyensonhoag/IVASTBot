from setuptools import setup

package_name = 'blink500_ros'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='iVASTBot',
    maintainer_email='ngomanhduy098@gmail.com',
    description='ROS2 driver for Saramonic Blink500 B2+ USB wireless microphone',
    license='MIT',
    entry_points={
        'console_scripts': [
            'blink500_node = blink500_ros.blink500_node:main',
        ],
    },
)
