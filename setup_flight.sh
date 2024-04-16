#!/bin/bash

# Source the ROS2 environment
source /opt/ros/galactic/setup.bash

# Source the local environment
source install/local_setup.bash

# Export the Middleware to eProsima Fast SSD
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
