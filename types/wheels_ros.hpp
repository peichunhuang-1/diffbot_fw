#pragma once
// The TypeAdapters of diffbot_fw/WheelAngles, WheelSpeeds and WheelTorques: each crosses to the world (and between
// boxes) as a sensor_msgs/msg/JointState of the joints left and right (robots/diffbot/robot.yaml).
// types/wheels.hpp includes this after the structs, before their FW_REGISTER_TYPE.
//
// WheelAngles <-> position: the encoders (joint_state). WheelSpeeds <-> velocity. WheelTorques <-> effort: the motors
// (joint_effort).
// header.stamp is not set here: fw writes the envelope's stamp into it when sent, and reads it back when received.

#include <stdexcept>
#include <string>
#include <type_traits>
#include <vector>

#include <rclcpp/type_adapter.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

namespace diffbot_fw::joints {
// A TypeAdapter is static (it cannot read the graph), so the joints' names are here: they are robot.yaml's.
inline const char* const kLeft = "left";
inline const char* const kRight = "right";

inline void to_ros(double left, double right, std::vector<double> sensor_msgs::msg::JointState::*field,
                   sensor_msgs::msg::JointState& dst) {
    dst.name = {kLeft, kRight};
    dst.position.clear();
    dst.velocity.clear();
    dst.effort.clear();
    dst.*field = {left, right};
}

// The values of left and right in one of the message's fields; a message without either joint, or whose field
// does not have a value for each name, throws std::invalid_argument
inline void from_ros(const sensor_msgs::msg::JointState& src, std::vector<double> sensor_msgs::msg::JointState::*field,
                     const char* what, double& left, double& right) {
    const auto& v = src.*field;
    if (v.size() != src.name.size())
        throw std::invalid_argument("JointState: " + std::to_string(src.name.size()) + " names and " +
                                    std::to_string(v.size()) + " " + what);
    bool got_l = false, got_r = false;
    for (std::size_t i = 0; i < src.name.size(); ++i) {
        if (src.name[i] == kLeft) left = v[i], got_l = true;
        else if (src.name[i] == kRight) right = v[i], got_r = true;
    }
    if (!got_l || !got_r) throw std::invalid_argument(std::string("JointState: no joint ") + (got_l ? kRight : kLeft));
}
}  // namespace diffbot_fw::joints

template <>
struct rclcpp::TypeAdapter<diffbot_fw::WheelAngles, sensor_msgs::msg::JointState> {
    using is_specialized = std::true_type;
    using custom_type = diffbot_fw::WheelAngles;
    using ros_message_type = sensor_msgs::msg::JointState;
    static void convert_to_ros_message(const custom_type& src, ros_message_type& dst) {
        diffbot_fw::joints::to_ros(src.left, src.right, &ros_message_type::position, dst);
    }
    static void convert_to_custom(const ros_message_type& src, custom_type& dst) {
        diffbot_fw::joints::from_ros(src, &ros_message_type::position, "positions", dst.left, dst.right);
    }
};

template <>
struct rclcpp::TypeAdapter<diffbot_fw::WheelSpeeds, sensor_msgs::msg::JointState> {
    using is_specialized = std::true_type;
    using custom_type = diffbot_fw::WheelSpeeds;
    using ros_message_type = sensor_msgs::msg::JointState;
    static void convert_to_ros_message(const custom_type& src, ros_message_type& dst) {
        diffbot_fw::joints::to_ros(src.left, src.right, &ros_message_type::velocity, dst);
    }
    static void convert_to_custom(const ros_message_type& src, custom_type& dst) {
        diffbot_fw::joints::from_ros(src, &ros_message_type::velocity, "velocities", dst.left, dst.right);
    }
};

template <>
struct rclcpp::TypeAdapter<diffbot_fw::WheelTorques, sensor_msgs::msg::JointState> {
    using is_specialized = std::true_type;
    using custom_type = diffbot_fw::WheelTorques;
    using ros_message_type = sensor_msgs::msg::JointState;
    static void convert_to_ros_message(const custom_type& src, ros_message_type& dst) {
        diffbot_fw::joints::to_ros(src.left, src.right, &ros_message_type::effort, dst);
    }
    static void convert_to_custom(const ros_message_type& src, custom_type& dst) {
        diffbot_fw::joints::from_ros(src, &ros_message_type::effort, "efforts", dst.left, dst.right);
    }
};
