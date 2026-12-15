import os
from setuptools import find_packages, setup

setup(name="amrov_nav", version="0.1.0", packages=find_packages(exclude=["test"]),
      data_files=[("share/ament_index/resource_index/packages", ["resource/amrov_nav"]), ("share/amrov_nav", ["package.xml"]),
                  ("share/amrov_nav/launch", ["launch/amrov.launch.py"]),
                  ("share/amrov_nav/config", ["config/sim.yaml", "config/real.yaml", "config/slam.yaml", "config/sitl.parm", "config/heavy.parm", "config/ardusub_dvl.parm"]),
                  ("share/amrov_nav/stonefish", [f for f in ["stonefish/amrov_pool.scn", "stonefish/hull.obj", "stonefish/frame.stl", "stonefish/propeller.obj", "stonefish/amrov_heavy_pool.scn", "stonefish/hull_heavy.obj", "stonefish/marker.obj",
                                             "stonefish/heavy_body.stl", "stonefish/ping360.stl", "stonefish/dvl_a50.stl"] if os.path.exists(f)])],   # propeller.obj comes from tools/setup.sh
      install_requires=["setuptools"], zip_safe=True, maintainer="Ameed Nazhurudeen", maintainer_email="noreply@example.com",
      description="AMROV navigation", license="Proprietary",
      entry_points={"console_scripts": [f"{n} = amrov_nav.nodes.{n}:main" for n in
                    ("autopilot_link", "dvl_node", "ping360_node", "scan_node", "map3d_node", "mosaic_node", "sonar_pilot_node", "guidance_node", "camera_node", "sim_devices", "stonefish_bridge", "uuv_bridge")]})
