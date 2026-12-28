from glob import glob

from setuptools import find_packages, setup

package_name = "my_py_pkg"

setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="jjaslow",
    maintainer_email="jason@jaslow.com",
    description="TODO: Package description",
    license="TODO: License declaration",
    extras_require={
        "test": [
            "pytest",
        ],
    },
    entry_points={
        "console_scripts": [
            "block_detector = my_py_pkg.block_detector:main",
            "distance_estimator = my_py_pkg.distance_estimator:main",
            "move_robot = my_py_pkg.move_robot:main",
            "arm_controller = my_py_pkg.arm_controller:main",
            "color_picker = my_py_pkg.color_picker:main",
        ],
    },
)
