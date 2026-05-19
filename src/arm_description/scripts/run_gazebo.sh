#!/bin/bash
export LD_LIBRARY_PATH=/opt/ros/humble/lib:${LD_LIBRARY_PATH}
exec ign gazebo -r "$@"
