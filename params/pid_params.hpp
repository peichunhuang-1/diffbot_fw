#pragma once
// PidParams: the gains of the wheels' speed controller (algorithms/wheel_pid). The same gains for both wheels.
// config/wheel_pid.yaml sets them; fw params set changes them while it runs.

#include "fw/fw.hpp"

namespace diffbot_fw {

struct PidParams {
    double kp = 0.25;               // N*m per rad/s of speed error
    double ki = 2.5;                // N*m per rad of accumulated error
    double kd = 0.0;                // N*m per rad/s^2 (on the measured speed, not the error)
    double friction = 0.05;         // N*m: feed-forward against the motors' Coulomb friction, in the setpoint's direction
    double setpoint_timeout = 0.3;  // s: a setpoint older than this is taken as standing still
};

}  // namespace diffbot_fw

FW_PARAMS(diffbot_fw::PidParams,
          FIELD(kp, DEFAULT(0.25), RANGE(0, 100)),
          FIELD(ki, DEFAULT(2.5), RANGE(0, 1000)),
          FIELD(kd, DEFAULT(0.0), RANGE(0, 10)),
          FIELD(friction, DEFAULT(0.05), RANGE(0, 10)),
          FIELD(setpoint_timeout, DEFAULT(0.3), RANGE(0.01, 10)))
