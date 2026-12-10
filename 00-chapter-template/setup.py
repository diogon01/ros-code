from glob import glob

from setuptools import setup

PACKAGE = "c00_chapter_template"

setup(
    name=PACKAGE,
    version="0.0.1",
    packages=[PACKAGE],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{PACKAGE}"]),
        (f"share/{PACKAGE}", ["package.xml"]),
        (f"share/{PACKAGE}/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Diogo Henrique Fragoso",
    description="Modelo de pacote de capítulo do livro de ROS.",
    license="MIT",
    # Padrão do `ros2 pkg create` no Lyrical: o colcon só usa pytest com extras_require.
    extras_require={"test": ["pytest"]},
    entry_points={"console_scripts": [f"hello = {PACKAGE}.hello_node:main"]},
)
