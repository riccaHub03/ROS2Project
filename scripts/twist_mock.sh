#!/usr/bin/env bash
# lbr-stack ros2_control with mock hardware that also has the FRI state interfaces, so that lbr-stack's
# twist_controller runs without a robot. Namespace /lbr like the real driver.
#   bash twist_mock.sh [domain]      (default ROS domain 79)
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/env.sh"     # same DDS profile as the other tools, or they do not see each other
export ROS_DOMAIN_ID=${1:-79}
CFG=$(ros2 pkg prefix lbr_description)/share/lbr_description/ros2_control/lbr_controllers.yaml
URDF="$MEDROB_KIT/config/iiwa7_mock_with_fri_state.urdf"
ros2 run controller_manager ros2_control_node --ros-args -r __ns:=/lbr --params-file "$CFG" \
  -p robot_description:="$(cat "$URDF")" &
CM=$!
sleep 3
ros2 run controller_manager spawner joint_state_broadcaster -c /lbr/controller_manager
ros2 run controller_manager spawner twist_controller -c /lbr/controller_manager \
  --param-file "$CFG" 2>&1 | tail -2
wait $CM
