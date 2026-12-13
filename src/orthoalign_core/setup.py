from setuptools import setup
from glob import glob

package_name = 'orthoalign_core'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Saad El Maatouqui',
    maintainer_email='todo@example.com',
    description='ORTHOALIGN AI ROS 2 nodes',
    license='TODO',
    entry_points={
        'console_scripts': [
            'camera_node = orthoalign_core.camera_node:main',
            'perception_node = orthoalign_core.perception_node:main',
            'alignment_node = orthoalign_core.alignment_node:main',
            'button_node = orthoalign_core.button_node:main',
            'panel_node = orthoalign_core.panel_node:main',
            'esp32_bridge_node = orthoalign_core.esp32_bridge_node:main',
            'sim_bridge_node = orthoalign_core.sim_bridge_node:main',
            'gateway = orthoalign_core.gateway:main',
            'mock_bridge_node = orthoalign_core.mock_bridge_node:main',
            'pipeline_node = orthoalign_core.pipeline_node:main',
        ],
    },
)
