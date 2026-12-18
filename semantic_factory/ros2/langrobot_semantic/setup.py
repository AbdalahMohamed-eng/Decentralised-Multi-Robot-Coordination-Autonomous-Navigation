from setuptools import setup
package_name = "langrobot_semantic"
setup(
    name=package_name, version="0.1.0", packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", ["launch/semantic.launch.py"]),
        ("share/" + package_name + "/config", ["config/semantic.yaml"]),
    ],
    install_requires=["setuptools", "numpy"], zip_safe=True,
    entry_points={"console_scripts": [
        "detector_node = langrobot_semantic.detector_node:main",
        "association_node = langrobot_semantic.association_node:main",
        "map_recorder_node = langrobot_semantic.map_recorder_node:main",
    ]},
)
