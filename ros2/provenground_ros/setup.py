from glob import glob

from setuptools import setup

setup(
    name="provenground_ros", version="0.1.0", packages=["provenground_ros"],
    data_files=[("share/ament_index/resource_index/packages", ["resource/provenground_ros"]),
                ("share/provenground_ros", ["package.xml"]),
                ("share/provenground_ros/launch", glob("launch/*.py"))],
    install_requires=["setuptools"], license="MIT", maintainer="Aniruddha Navale",
    maintainer_email="aniruddha-navale@users.noreply.github.com",
    description="ROS 2 nodes and Gazebo scenes for Proven Ground",
    entry_points={"console_scripts": [f"{n} = provenground_ros.{n}:main" for n in
                                      ("gate_node", "motor_node", "rim_driver", "planner", "person", "judge")]},
)
