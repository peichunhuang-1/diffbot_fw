// imu: the robot's IMU (imu in robots/diffbot/robot.yaml). Under the sim target it is the world's: graphs bind it with
// sim: { imu: imu }; its port is fw::Imu, whose .msg form is the world's sensor_msgs/msg/Imu.
//
// This example's robot has no IMU on the bench: under the real target it sends nothing.
#include <chrono>

#include "fw/fw.hpp"
#include "fw/ros/msgs/sensor.hpp"

namespace {
void imu(fw::DriverContext& ctx) {
    while (ctx.sleep_for(std::chrono::milliseconds(200))) {
    }
}
}  // namespace

FW_REGISTER_DRIVER(imu, OUTPUTS(("imu", fw::Imu)));
