// The ROS boundary: what comes in from ROS nodes outside the graph, and what goes out to them. Only ports and types:
// the topics and the service's name are the graph's (topics:, service:).
#include "fw/fw.hpp"
#include "fw/ros/msgs/geometry.hpp"
#include "fw/ros/msgs/std.hpp"

FW_REGISTER_ROS_INPUT(cmd_in, OUTPUTS(("cmd", fw::Twist)));             // teleop: /cmd_vel
FW_REGISTER_ROS_INPUT(estop_in, OUTPUTS(("stop", fw::Bool)));           // /estop: true stops the motors (latched)
