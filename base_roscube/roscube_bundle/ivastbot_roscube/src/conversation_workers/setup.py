import os
from glob import glob

from setuptools import setup

package_name = 'conversation_workers'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    # NOTE: 'vieneu' (VieNeu-TTS) is only needed by tts_worker, which runs on the
    # roscube. Declaring it as a hard dependency makes pkg_resources' strict
    # working-set check fail on the laptop (STT/LLM only, no vieneu installed) —
    # which crashes stt_worker once the CUDA torch path pulls in triton/setuptools.
    # Keep it out of install_requires; tts_worker imports it directly at runtime.
    install_requires=['setuptools', 'numpy', 'sounddevice'],
    zip_safe=True,
    maintainer='iVASTBot',
    maintainer_email='ngomanhduy098@gmail.com',
    description='Worker nodes (STT, TTS) for the iVASTBot conversation pipeline',
    license='MIT',
    entry_points={
        'console_scripts': [
            'stt_worker = conversation_workers.stt_worker_node:main',
            'tts_worker = conversation_workers.tts_worker_node:main',
        ],
    },
)
