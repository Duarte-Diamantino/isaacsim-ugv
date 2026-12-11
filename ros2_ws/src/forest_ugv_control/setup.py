from setuptools import setup
setup(name='forest_ugv_control', version='0.1.0',
      packages=['forest_ugv_control'],
      data_files=[('share/ament_index/resource_index/packages', ['resource/forest_ugv_control']),
                  ('share/forest_ugv_control', ['package.xml'])],
      install_requires=['setuptools'], zip_safe=True,
      maintainer='UGV workspace', maintainer_email='user@example.com',
      description='UGV A012 joint commands', license='MIT',
      entry_points={'console_scripts': [
          'joint_command = forest_ugv_control.joint_command:main',
          'keyboard = forest_ugv_control.keyboard:main',
          'keyboard_controller = forest_ugv_control.keyboard_controller:main']})
