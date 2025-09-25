#!/bin/bash

sudo ip link set can0 down
sudo ip link set can0 type can bitrate 500000
sudo ip link set can0 up

ros2 run can_interface tamagawa_imu_conv
