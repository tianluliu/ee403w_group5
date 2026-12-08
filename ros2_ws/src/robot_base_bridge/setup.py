from setuptools import setup

package_name = "robot_base_bridge"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="LiDAR Robot Team",
    maintainer_email="team@example.invalid",
    description="Heartbeat and physical base nodes.",
    license="TODO: team to choose a license",
    entry_points={
        "console_scripts": [
            "physical_base_node = robot_base_bridge.physical_base_node:main",
            "manual_receiver = robot_base_bridge.manual_receiver:main",
            "physical_path_planner = robot_base_bridge.physical_path_planner:main",
            "physical_backup_node = robot_base_bridge.physical_backup_node:main",
            "physical_twist_governor = robot_base_bridge.physical_twist_governor:main",
            "heartbeat_node = robot_base_bridge.heartbeat_node:main",
        ],
    },
)
