from glob import glob

from setuptools import setup

name = 'm1_terrain_teleop_web'
setup(name=name, version='0.1.0', packages=[name],
      data_files=[('share/ament_index/resource_index/packages', ['resource/' + name]),
                  ('share/' + name, ['package.xml', 'requirements-teleop.txt']),
                  ('share/' + name + '/config', glob('config/*.yaml')),
                  ('share/' + name + '/launch', glob('launch/*.launch.py')),
                  ('share/' + name + '/static', glob('static/*'))],
      install_requires=['setuptools'], tests_require=['pytest'], zip_safe=True,
      maintainer='keeper', maintainer_email='keeper@example.com', license='Apache-2.0',
      description='Guarded navigation controls with one-way emergency stop',
      entry_points={'console_scripts': ['main = ' + name + '.main:main']})
