# Lo usa catkin (catkin_python_setup) para que los nodos puedan hacer
# `from motion_director import teleop_logic`. No ejecutar a mano.
from setuptools import setup
from catkin_pkg.python_setup import generate_distutils_setup

setup(**generate_distutils_setup(packages=["motion_director"], package_dir={"": "src"}))
