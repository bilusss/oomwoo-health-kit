#!/bin/bash
# usage: full_tests.sh SRC_CHECKOUT PACKAGES...: build the whole checkout in a throwaway container and test the packages
src=$1; shift
docker run --rm -u "$(id -u):$(id -g)" -e HOME=/tmp -v "$src":/src:ro makerspet/oomwoo:jazzy-dev bash -c "
source /opt/ros/jazzy/setup.bash; source /ros_ws/install/setup.bash; mkdir -p /tmp/ws; cp -r /src/src /tmp/ws/; cd /tmp/ws
colcon build 2>&1 | tail -1; source install/setup.bash
colcon test --packages-select $* --event-handlers console_direct- 2>&1 | tail -2; colcon test-result --verbose | tail -${LINES_:-30}" 2>&1 | tail -n +2
