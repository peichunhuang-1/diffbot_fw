#pragma once
// The two wheels' quantities, left and right. WheelAngles is what the motors device reads (the encoders), WheelTorques
// what it is written (the motors), and WheelSpeeds what the wheel loop passes along: a measured speed or a setpoint.
// Each crosses boxes, taps and the simulated world as a sensor_msgs/msg/JointState (types/wheels_ros.hpp): angles
// as positions, speeds as velocities, torques as efforts, so the device binds to the robot's encoders and motors.

#include "fw/fw.hpp"

namespace diffbot_fw {

struct WheelAngles {
    double left = 0;   // rad, as the encoder counts it from where it started
    double right = 0;
};

struct WheelSpeeds {
    double left = 0;   // rad/s
    double right = 0;
};

struct WheelTorques {
    double left = 0;   // N*m at the wheel
    double right = 0;
};

}  // namespace diffbot_fw

#include "types/wheels_ros.hpp"
FW_REGISTER_TYPE(diffbot_fw::WheelAngles, "diffbot_fw/WheelAngles", sensor_msgs::msg::JointState)
FW_REGISTER_TYPE(diffbot_fw::WheelSpeeds, "diffbot_fw/WheelSpeeds", sensor_msgs::msg::JointState)
FW_REGISTER_TYPE(diffbot_fw::WheelTorques, "diffbot_fw/WheelTorques", sensor_msgs::msg::JointState)
