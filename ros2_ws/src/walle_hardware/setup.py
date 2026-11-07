from setuptools import find_packages, setup

package_name = "walle_hardware"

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
    description="Wall-E hardware nodes",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "base = walle_hardware.base_node:main",
            "imu = walle_hardware.imu_node:main",
            "power = walle_hardware.power_node:main",
            "sonar = walle_hardware.sonar_node:main",
            "esp32 = walle_hardware.esp32_node:main",
            "gimbal = walle_hardware.gimbal_node:main",
            "lidar = walle_hardware.lidar_node:main",
            "leds = walle_hardware.leds_node:main",
            "buzzer = walle_hardware.buzzer_node:main",
            "ir_remote = walle_hardware.ir_node:main",
            "oled = walle_hardware.oled_node:main",
            "steering_centre = walle_hardware.steering_centre:main",
        ],
    },
)
