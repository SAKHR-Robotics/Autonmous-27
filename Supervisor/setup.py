from setuptools import setup

setup(
    name="rover_supervisor",
    version="0.1.0",
    packages=["rover_supervisor"],
    package_data={"rover_supervisor": ["boards.json"]},
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/rover_supervisor"]),
        ("share/rover_supervisor", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=False,
    maintainer="Saif",
    maintainer_email="saif@erc-rover.org",
    description="Rover observer and supervised Gazebo controller.",
    license="MIT",
    entry_points={"console_scripts": [
        "supervisor = rover_supervisor.node:main",
        "simulation_supervisor = rover_supervisor.simulation:main",
    ]},
)
