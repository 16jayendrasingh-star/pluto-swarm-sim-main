from setuptools import setup
from glob import glob
import os
package_name='swarm_integration'
setup(name=package_name,version='0.2.0',
      packages=['swarm_integration','swarm_planner','swarm_state_layer','swarm_simulation','swarm_mission'],
      data_files=[('share/ament_index/resource_index/packages',['resource/'+package_name]),
                  ('share/'+package_name,['package.xml']),
                  (os.path.join('share',package_name,'config'),glob('config/*.yaml')),
                  (os.path.join('share',package_name,'rviz'),glob('rviz/*.rviz')),
                  (os.path.join('share',package_name,'models'),glob('models/*.*')),
                  (os.path.join('share',package_name,'models','pluto_1_2'),glob('models/pluto_1_2/*.*')),
                  (os.path.join('share',package_name,'models','pluto_1_2','meshes'),glob('models/pluto_1_2/meshes/*')),
                  (os.path.join('share',package_name,'launch'),glob('launch/*.launch.py'))],
      package_data={'swarm_integration': ['dashboard_assets/*']},
      install_requires=['setuptools','numpy','scipy','pybullet'],zip_safe=True,
      maintainer='Inter IIT Swarm Team',maintainer_email='swarm@example.invalid',
      description='ROS2 integration and simulated sensor/plant sources, no hardware IO (legacy V3 + standalone v4 pipelines)',
      license='MIT',entry_points={'console_scripts':[
       'estimator_node = swarm_integration.estimator_node:main',
       'planner_node = swarm_integration.planner_node:main',
       'plant_node = swarm_integration.plant_node:main',
       'pybullet_plant_node = swarm_integration.pybullet_plant_node:main',
       'sdf_plant_node = swarm_integration.sdf_plant_node:main',
       'logger_node = swarm_integration.logger_node:main',
       'flight_dashboard = swarm_integration.dashboard:main',
       'metrics_node = swarm_integration.metrics_node:main',
       'offline_bench = swarm_integration.offline_bench:main',
       # ---- v4 standalone system as ROS 2 nodes ----
       'v4_plant_node = swarm_integration.v4_plant_node:main',
       'v4_rgbd_camera_node = swarm_integration.v4_rgbd_camera_node:main',
       'v4_perception_node = swarm_integration.v4_perception_node:main',
       'v4_executive_node = swarm_integration.v4_executive_node:main',
       'v4_supervisor_node = swarm_integration.v4_supervisor_node:main',
       'v4_path_viz_node = swarm_integration.v4_path_viz_node:main',
       'v4_standalone = swarm_integration.v4_standalone:main']})
