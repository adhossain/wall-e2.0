from setuptools import find_packages, setup

package_name = "walle_tools"

setup(
    name=package_name,
    version="3.0.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="adhossain",
    maintainer_email="adhossain@gmail.com",
    description="Wall-E calibration tools",
    license="MIT",
    entry_points={
        "console_scripts": [
            "lidar_mask = walle_tools.lidar_mask:main",
            "cliff_cal = walle_tools.cliff_cal:main",
            "imu_level = walle_tools.imu_level:main",
            "sensor_watch = walle_tools.sensor_watch:main",
            "current_cal = walle_tools.current_cal:main",
            "charge_log = walle_tools.charge_log:main",
        ],
    },
)
