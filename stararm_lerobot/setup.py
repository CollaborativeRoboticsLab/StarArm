from glob import glob

from setuptools import find_packages, setup


package_name = "stararm_lerobot"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/launch", glob("launch/*.launch.py")),
        (f"share/{package_name}/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools", "lerobot==0.4.1"],
    extras_require={"test": ["pytest"]},
    zip_safe=True,
    maintainer="StarArm Maintainers",
    maintainer_email="support@example.com",
    description="Observation-only LeRobot recording for StarArm teleoperation.",
    license="Apache-2.0",
    entry_points={"console_scripts": [
        "recorder = stararm_lerobot.recorder:main",
    ]},
)
