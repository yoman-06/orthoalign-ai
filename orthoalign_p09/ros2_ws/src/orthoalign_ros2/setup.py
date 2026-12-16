from setuptools import setup
from glob import glob
name='orthoalign_ros2'
setup(name=name, version='1.0.0',packages=[name],
      data_files=[('share/ament_index/resource_index/packages',['resource/'+name]),
                  ('share/'+name,['package.xml']),
                  ('share/'+name+'/launch',glob('launch/*.launch.py')),
                  ('share/'+name+'/rviz',glob('rviz/*.rviz'))],
      install_requires=['setuptools'],zip_safe=False,
      maintainer='OrthoAlign',maintainer_email='maintainer@example.org',
      description='ROS 2 Humble pour le banc OrthoAlign P09',license='Proprietary',
      entry_points={'console_scripts':['orthoalign_'+n+'_node = '+name+'.'+n+':main'
                                      for n in ('vision','tf','esp32_bridge')]})
