from glob import glob
from setuptools import find_packages, setup


package_name = "aubo_student"

setup(
    name=package_name,
    version="0.1.0",

    packages=find_packages(
        include=["aubo_course", "aubo_course.*"]
    ),

    data_files=[
        (
            "share/ament_index/resource_index/packages",
            ["resource/" + package_name],
        ),
        (
            "share/" + package_name,
            ["package.xml"],
        ),
        (
            "share/" + package_name + "/launch",
            glob("launch/*.launch.py"),
        ),
        (
            "share/" + package_name + "/config",
            glob("config/*.yaml"),
        ),
    ],

    install_requires=["setuptools"],
    zip_safe=True,

    maintainer="Nguyễn Ngọc Tuấn Anh",
    maintainer_email="anh-nguyenngoctuan@users.noreply.github.com",

    description="Aubo i10 simulation integration",
    license="MIT",

    entry_points={
        "console_scripts": [
            "prepare_assets = aubo_course.assets:main",
            "check_fk = aubo_course.check_kinematics:main",
            "run_policy = aubo_course.policy_node:main",
            "gazebo_adapter = aubo_course.gazebo_adapter:main",
        ],
    },
)