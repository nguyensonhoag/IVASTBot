from setuptools import setup
import os
from glob import glob

package_name = 'conversation_pipeline'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='iVASTBot',
    maintainer_email='ngomanhduy098@gmail.com',
    description='Orchestrator and launch files for the iVASTBot conversation pipeline',
    license='MIT',
    entry_points={
        'console_scripts': [
            'session_node = conversation_pipeline.session_node:main',
            'chatbot_ui = conversation_pipeline.chatbot_ui_node:main',
            'guide_node = conversation_pipeline.guide_node:main',
        ],
    },
)
