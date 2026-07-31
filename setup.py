    from setuptools import find_packages, setup

package_name = "occupant_sensor_pipeline"

setup(
    name=package_name,
    version="1.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        (
            "share/ament_index/resource_index/packages",
            ["resource/" + package_name],
        ),
        (
            "share/" + package_name,
            ["package.xml"],
        ),
    ],
    install_requires=["setuptools"],
    zip_safe=True,

    maintainer="Karan Patel",
    maintainer_email="karankadivar1804@gmail.com",

    description=(
        "ROS 2 multi-sensor pipeline for synchronizing Gemini camera "
        "images with HX711 load-cell measurements."
    ),

    license="Apache-2.0",

    tests_require=["pytest"],

    entry_points={
        "console_scripts": [
            (
                "live_gemini_camera_publisher = "
                "occupant_sensor_pipeline.live_gemini_camera_publisher:main"
            ),
            (
                "live_hx711_loadcell_publisher = "
                "occupant_sensor_pipeline.live_hx711_loadcell_publisher:main"
            ),
            (
                "sync_node = "
                "occupant_sensor_pipeline.sync_node:main"
            ),
            (
                "data_recorder_node = "
                "occupant_sensor_pipeline.data_recorder_node:main"
            ),
            (
               "share/" + package_name + "/launch",
                ["launch/occupant_pipeline.launch.py"],
            ),
            (
              "share/" + package_name + "/config",
              ["config/pipeline_params.yaml"],
            ),
        ],
    },
)