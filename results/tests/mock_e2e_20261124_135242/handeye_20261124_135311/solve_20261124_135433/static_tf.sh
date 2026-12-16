#!/usr/bin/env bash
# publish the calibrated camera pose: lbr_link_0 -> camera_link
exec ros2 run tf2_ros static_transform_publisher --x 1.235760 --y 0.106252 --z 0.898143 --qx -0.48790285 --qy 0.02187135 --qz 0.87166818 --qw 0.04082928 --frame-id lbr_link_0 --child-frame-id camera_link
