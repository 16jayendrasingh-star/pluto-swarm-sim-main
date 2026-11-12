from setuptools import setup
package_name='swarm_cascaded_controller'
setup(name=package_name,version='0.2.0',packages=[package_name, package_name+".baseline"],
      data_files=[('share/ament_index/resource_index/packages',['resource/'+package_name]),
                  ('share/'+package_name,['package.xml']),
                  ('share/'+package_name+'/launch',['launch/controller.launch.py']),
                  ('share/'+package_name+'/config',['config/controller.yaml'])],
      install_requires=['setuptools','numpy','scipy'],zip_safe=True,
      maintainer='Inter IIT Swarm Team',maintainer_email='swarm@example.invalid',
      description='Experimental test-only ROS 2 offboard cascaded controller with coupled safety',
      license='MIT',entry_points={'console_scripts':['controller_node = swarm_cascaded_controller.ros_node:main']})
