// The ROS boundary: what comes in from ROS nodes outside the graph, and what goes out to them. Only ports and types:
// the topics and the service's name are the graph's (topics:, service:).
#include <std_srvs/srv/trigger.hpp>

#include "fw/fw.hpp"
#include "fw/ros/msgs/geometry.hpp"
#include "fw/ros/msgs/nav.hpp"
#include "fw/ros/msgs/std.hpp"
#include "fw/ros/service.hpp"
#include "fw/ros/tf.hpp"

namespace {
// a request the graph did not answer (the odometry's box is down, or too slow): the reply ROS's client gets
void reset_failed(fw::CallStatus, const std::string& error, std_srvs::srv::Trigger::Response& r) {
    r.success = false;
    r.message = error;
}
}  // namespace

FW_REGISTER_ROS_INPUT(cmd_in, OUTPUTS(("cmd", fw::Twist)));             // teleop: /cmd_vel
FW_REGISTER_ROS_INPUT(goal_in, OUTPUTS(("goal", fw::PoseStamped)));     // RViz's 2D Goal Pose: /goal_pose
FW_REGISTER_ROS_INPUT(estop_in, OUTPUTS(("stop", fw::Bool)));           // /estop: true stops the motors (latched)
FW_REGISTER_ROS_OUTPUT(odom_out, INPUTS(("odom", fw::Odometry, trigger)));  // /odom
FW_REGISTER_TF_OUTPUT(odom_tf, INPUTS(("base", fw::TransformStamped, trigger)));  // odom -> base_link on /tf
FW_REGISTER_ROS_SERVICE_IN(odom_reset_in, std_srvs::srv::Trigger, &reset_failed);   // /reset_odom
