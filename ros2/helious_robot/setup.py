from setuptools import find_packages, setup

package_name = "helious_robot"

setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Jim Chen",
    maintainer_email="jimchen080117@gmail.com",
    description="ROS 2 motion and arm control for the Helious rover",
    license="TODO",
    entry_points={
        "console_scripts": [
            "motion_control = helious_robot.motion_control_node:main",
            "robot_arm = helious_robot.robot_arm_node:main",
        ],
    },
)
