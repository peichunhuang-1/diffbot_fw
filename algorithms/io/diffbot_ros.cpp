// The ROS boundary: what comes in from ROS nodes outside the graph, and what goes out to them. Only ports and types:
// the topics are the graph's (topics:).
#include "fw/fw.hpp"
#include "fw/ros/msgs/geometry.hpp"
#include "fw/ros/msgs/nav.hpp"
#include "fw/ros/msgs/std.hpp"
#include "fw/ros/tf.hpp"

FW_REGISTER_ROS_INPUT(cmd_in, OUTPUTS(("cmd", fw::Twist)));             // teleop: /cmd_vel
FW_REGISTER_ROS_INPUT(goal_in, OUTPUTS(("goal", fw::PoseStamped)));     // RViz's 2D Goal Pose: /goal_pose
FW_REGISTER_ROS_INPUT(estop_in, OUTPUTS(("stop", fw::Bool)));           // /estop: true stops the motors (latched)
FW_REGISTER_ROS_OUTPUT(odom_out, INPUTS(("odom", fw::Odometry, trigger)));  // /odom
FW_REGISTER_TF_OUTPUT(odom_tf, INPUTS(("base", fw::TransformStamped, trigger)));  // odom -> base_link on /tf
