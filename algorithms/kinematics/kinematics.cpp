// kinematics: a velocity command (forward speed v in m/s, turn rate w in rad/s) to the two wheels' speed setpoints
// of a differential drive: left = (v - w*track/2) / r, right = (v + w*track/2) / r. When either would be faster
// than the motors' top speed, both are scaled down together, so the robot keeps its curve and only goes slower.
// The setpoint keeps the command's stamp: wheel_pid takes an old one as standing still.
#include <algorithm>
#include <cmath>

#include "fw/fw.hpp"
#include "fw/ros/msgs/geometry.hpp"
#include "params/drive_hardware.hpp"
#include "types/wheels.hpp"

namespace {
void kinematics(const fw::Twist& cmd, const diffbot_fw::DriveHardware& hw, diffbot_fw::WheelSpeeds& setpoint) {
    const double v = cmd.linear.x, w = cmd.angular.z;
    double left = (v - w * hw.track / 2) / hw.wheel_radius;
    double right = (v + w * hw.track / 2) / hw.wheel_radius;
    const double fastest = std::max(std::abs(left), std::abs(right));
    if (fastest > hw.max_speed) left *= hw.max_speed / fastest, right *= hw.max_speed / fastest;
    setpoint = {left, right};
}
}  // namespace

FW_REGISTER_ALGORITHM(kinematics,
    INPUTS(("cmd", fw::Twist, trigger), ("hw", diffbot_fw::DriveHardware, latest)),
    OUTPUTS(("setpoint", diffbot_fw::WheelSpeeds)));
