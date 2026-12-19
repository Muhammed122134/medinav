# catkin_python_setup() icin: src/medinav_navigation Python paketini kurar
from distutils.core import setup

from catkin_pkg.python_setup import generate_distutils_setup

setup(**generate_distutils_setup(packages=["medinav_navigation"], package_dir={"": "src"}))
