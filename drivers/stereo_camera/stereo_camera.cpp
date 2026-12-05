// stereo_camera: the robot's stereo pair (cam_left, cam_right in robots/diffbot/robot.yaml), for ORB-SLAM3. Under the
// sim target it is the world's cameras: graphs bind it with sim: { left: cam_left, right: cam_right,
// left_info: cam_left/camera_info, right_info: cam_right/camera_info }. The ports are typed as ORB-SLAM3's inputs
// are (fw::Image, fw::CameraInfo), whose .msg forms are the world's messages, so the bridge feeds them directly.
//
// This example's robot has no cameras on the bench: under the real target it sends nothing.
// A real robot's camera driver opens its device here and emits each pair with one stamp.
#include <chrono>

#include "fw/fw.hpp"
#include "fw/ros/msgs/image.hpp"
#include "fw/ros/msgs/sensor.hpp"

namespace {
void stereo_camera(fw::DriverContext& ctx) {
    while (ctx.sleep_for(std::chrono::milliseconds(200))) {
    }
}
}  // namespace

FW_REGISTER_DRIVER(stereo_camera,
    OUTPUTS(("left", fw::Image), ("right", fw::Image), ("left_info", fw::CameraInfo), ("right_info", fw::CameraInfo)));
