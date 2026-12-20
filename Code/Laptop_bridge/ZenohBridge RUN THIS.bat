@echo off
cd /d "%~dp0"
set ROS_DISTRO=jazzy
set ROS_DOMAIN_ID=0
set ROS_LOCALHOST_ONLY=0
zenoh-bridge-ros2dds.exe -l tcp/0.0.0.0:7447
pause