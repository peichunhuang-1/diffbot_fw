#pragma once
// DriveHardware: what the drive needs of the robot's hardware, in its own names and units. The values are the
// robot's (robots/diffbot/robot.yaml hardware:, through robot://diffbot/hardware), never this project's:
// FW_HARDWARE has no DEFAULT.

#include "fw/fw.hpp"

namespace diffbot_fw {

struct DriveHardware {
    double wheel_radius = 0;  // m
    double track = 0;         // m between the wheels
    double max_speed = 0;     // rad/s: the top speed a wheel is commanded
    double max_torque = 0;    // N*m at the wheel
};

}  // namespace diffbot_fw

FW_HARDWARE(diffbot_fw::DriveHardware,
            FIELD(wheel_radius, UNIT("m"), DESC("wheel radius")),
            FIELD(track, UNIT("m"), DESC("between the wheels' contact points")),
            FIELD(max_speed, UNIT("rad/s"), DESC("the top speed a wheel is commanded")),
            FIELD(max_torque, UNIT("N*m"), DESC("the most torque a motor gives, at the wheel")))
