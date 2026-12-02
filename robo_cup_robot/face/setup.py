from setuptools import find_packages, setup
from glob import glob
package_name='weiheng_face_bridge'
setup(name=package_name,version='1.3.2',packages=find_packages(exclude=['tests']),
      data_files=[('share/ament_index/resource_index/packages',['resource/'+package_name]),
                  ('share/'+package_name,['package.xml']),
                  ('share/'+package_name+'/assets',glob('assets/*.gif')),
                  ('share/'+package_name+'/launch',glob('launch/*.launch.py'))],
      install_requires=['setuptools'],zip_safe=True,maintainer='Wei Heng RoboCup Team',
      maintainer_email='robot-team@example.invalid',
      description='ROS2 selectable animated yellow face with Tk preview and task lifecycle idle',
      license='MIT',entry_points={'console_scripts':['face_display = weiheng_face_bridge.face_node:main']})
