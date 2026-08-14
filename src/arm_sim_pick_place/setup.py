from glob import glob
from setuptools import find_packages, setup

package_name = "arm_sim_pick_place"

setup(
    name=package_name,
    version="1.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="TODO",
    maintainer_email="TODO@email.com",
    description=(
        "Bonus: Python (moveit_py) pick-and-place automation, object "
        "attach, and obstacle-aware planning for the arm_sim Task 3 "
        "MoveIt 2 demo."
    ),
    license="BSD",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "pick_place_node = arm_sim_pick_place.pick_place_node:main",
            "publish_scene_objects = arm_sim_pick_place.publish_scene_objects:main",
        ],
    },
)
