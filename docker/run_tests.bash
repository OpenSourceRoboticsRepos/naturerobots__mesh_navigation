#!/bin/bash
# Run the upstream gtests (mesh_map, mesh_layers) built with -DBUILD_TESTING=ON.
source /opt/ros/${ROS_DISTRO:-humble}/setup.bash
cd /ws
colcon test --packages-select mesh_map mesh_layers --event-handlers console_direct+ --ctest-args -E "lint|cppcheck|uncrustify|xmllint|copyright|flake8|pep257|cpplint"
colcon test-result --verbose
