from glob import glob

from setuptools import setup

package_name = "medrob_lab_demos"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="P6 teaching staff",
    maintainer_email="noreply@example.com",
    description="Control the KUKA LBR iiwa 7 over lbr-stack: PyBullet-to-iiwa mirror, programs, Cartesian jog",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "sim_to_real_mirror = medrob_lab_demos.sim_to_real_mirror:main",
            "mirror_view = medrob_lab_demos.mirror_view:main",
            "mirror_test_driver = medrob_lab_demos.mirror_test_driver:main",
            "twin_program = medrob_lab_demos.twin_control:main",
            "cartesian_jog = medrob_lab_demos.cartesian_jog:main",
        ],
    },
)
