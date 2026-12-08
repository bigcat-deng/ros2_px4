from setuptools import find_packages, setup

package_name = "p2b_qr"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", ["config/known_targets.yaml"]),
        (
            "share/" + package_name + "/launch",
            [
                "launch/qr_recognize.launch.py",
                "launch/down_cam_bridge.launch.py",
            ],
        ),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="venue_map",
    maintainer_email="deng@local",
    description="P2b ground QR recognition (UC-07)",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "ground_qr_recognize = p2b_qr.node:main",
            "smoke_static_qr = p2b_qr.smoke_static:main",
        ],
    },
)
