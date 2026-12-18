from setuptools import setup
setup(name="flux_cell", version="0.1.0", packages=["flux_cell"],
      data_files=[("share/ament_index/resource_index/packages", ["resource/flux_cell"]), ("share/flux_cell", ["package.xml"])],
      install_requires=["setuptools"], entry_points={"console_scripts": ["replay = flux_cell.replay:main"]})
