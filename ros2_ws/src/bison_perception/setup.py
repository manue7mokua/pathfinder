from setuptools import find_packages, setup

package_name = "bison_perception"

setup(
    name=package_name,
    version="0.0.1",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/launch", ["launch/tof_planner.launch.py"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="natsuam",
    maintainer_email="natsuam@example.com",
    description="ToF-based occupancy grid + A* planner + RViz debug topics for Bison Vision.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "tof_planner_node = bison_perception.tof_planner_node:main",
        ],
    },
)
