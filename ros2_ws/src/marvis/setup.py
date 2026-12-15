from glob import glob
from setuptools import find_packages, setup

setup(name="marvis", version="0.1.0", packages=find_packages(exclude=["test"]),
      data_files=[("share/ament_index/resource_index/packages", ["resource/marvis"]), ("share/marvis", ["package.xml"]),
                  ("share/marvis/launch", ["launch/marvis.launch.py"]), ("share/marvis/config", ["config/marvis.yaml"]),
                  ("share/marvis/web", sorted(glob("web/*.*"))), ("share/marvis/sim", ["sim/marvis_reef.world.in", "sim/truth.json"]),
                  ("share/marvis/sim/meshes", sorted(glob("sim/meshes/*.*"))), ("share/marvis/sim/urdf", sorted(glob("sim/urdf/*.*")))],
      install_requires=["setuptools"], zip_safe=True, maintainer="Ameed Nazhurudeen", maintainer_email="noreply@example.com",
      description="MARVIS coral reef survey", license="Proprietary",
      entry_points={"console_scripts": [f"{n} = marvis.nodes.{n}:main" for n in ("mission_node", "survey_node", "sim_bridge", "gui")]})
