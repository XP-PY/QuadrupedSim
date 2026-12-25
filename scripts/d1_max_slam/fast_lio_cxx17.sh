#!/usr/bin/env bash
# FAST_LIO_LOCALIZATION2 appends -std=c++14 after the C++17 flag from ROS/PCL
# on some CMake versions. Keep upstream sources and build files untouched.
exec "$@" -std=c++17
