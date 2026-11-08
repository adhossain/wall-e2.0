from setuptools import find_packages, setup

package_name = "walle_behaviors"

setup(
    name=package_name,
    version="3.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="adhossain",
    maintainer_email="adhossain@gmail.com",
    description="Wall-E behaviours, vision and scan filtering",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "behaviours = walle_behaviors.behaviours_node:main",
            "vision = walle_behaviors.vision_node:main",
            "scan_filter = walle_behaviors.scan_filter_node:main",
            "husky_track = walle_behaviors.husky_track_node:main",
        ],
    },
)
