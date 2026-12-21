#!/bin/bash
set -e
prefix=/opt/ros/jazzy
g++ -O1 -std=c++17 -I$prefix/include/rtabmap-0.23 -I/usr/include/eigen3 -I/usr/include/opencv4 -I/usr/include/pcl-1.14 replay.cpp -L$prefix/lib/x86_64-linux-gnu -lrtabmap_core -lrtabmap_utilite -lopencv_core -lsqlite3 -o "$1"
