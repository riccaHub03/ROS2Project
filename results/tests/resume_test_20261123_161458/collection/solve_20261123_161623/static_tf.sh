#!/usr/bin/env bash
# publish the calibrated camera pose: lbr_link_0 -> camera_link
exec ros2 run tf2_ros static_transform_publisher --x 1.235801 --y 0.106190 --z 0.898095 --qx -0.48786579 --qy 0.02185947 --qz 0.87168760 --qw 0.04086388 --frame-id lbr_link_0 --child-frame-id camera_link
