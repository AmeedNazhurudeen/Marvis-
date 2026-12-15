from glob import glob
from setuptools import find_packages, setup

setup(name="amrov_gui", version="0.1.0", packages=find_packages(),
      data_files=[("share/ament_index/resource_index/packages", ["resource/amrov_gui"]), ("share/amrov_gui", ["package.xml"]), ("share/amrov_gui/web", sorted(glob("web/*.*")))],
      install_requires=["setuptools"], zip_safe=True, maintainer="Ameed Nazhurudeen", maintainer_email="noreply@example.com",
      description="AMROV operator screen", license="Proprietary", entry_points={"console_scripts": ["amrov_gui = amrov_gui.server:main"]})
