from setuptools import setup

PACKAGE = "repair_navigation_vision"

setup(
    name=PACKAGE,
    version="0.1.0",
    packages=[PACKAGE],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{PACKAGE}"]),
        (f"share/{PACKAGE}", ["package.xml", "README.md"]),
        (f"share/{PACKAGE}/models", ["models/README.md"]),
    ],
    install_requires=["setuptools"],
    entry_points={
        "console_scripts": [
            "nav_camera_detector = repair_navigation_vision.nav_camera_detector:main",
        ],
    },
)
