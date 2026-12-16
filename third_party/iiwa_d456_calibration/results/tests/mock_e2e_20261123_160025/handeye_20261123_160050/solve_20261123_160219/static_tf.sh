#!/usr/bin/env bash
# publish the calibrated camera pose: lbr_link_0 -> camera_link
exec ros2 run tf2_ros static_transform_publisher --x 1.235794 --y 0.106207 --z 0.898095 --qx -0.48787003 --qy 0.02185183 --qz 0.87168609 --qw 0.04084971 --frame-id lbr_link_0 --child-frame-id camera_link
