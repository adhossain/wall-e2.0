from glob import glob

from setuptools import find_packages, setup

package_name = "walle_web"

setup(
    name=package_name,
    version="3.0.0",
    packages=find_packages(exclude=["test"]),
    package_data={package_name: ["ui/*.html"]},
    include_package_data=True,
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/ui", glob("walle_web/ui/*.html")),
    ],
    install_requires=["setuptools"],
    zip_safe=False,
    maintainer="adhossain",
    maintainer_email="adhossain@gmail.com",
    description="Wall-E web console bridge",
    license="MIT",
    entry_points={"console_scripts": ["web = walle_web.main:main"]},
)
