#pragma once
// BenchParams: the motor model that devices/Motors runs under the real target. This example's robot has no hardware
// of its own, so on the bench the device's "motor controller" is a model (devices/Motors/bench_motors.hpp); a real robot's
// device would open its serial link here instead. The test world's --motor takes the same four numbers.

#include "fw/fw.hpp"

namespace diffbot_fw {

struct BenchParams {
    double inertia = 0.01;   // kg*m^2 a motor turns
    double damping = 0.02;   // N*m*s/rad, viscous
    double friction = 0.05;  // N*m, Coulomb
    int encoder_cpr = 4096;  // counts per wheel turn
};

}  // namespace diffbot_fw

FW_PARAMS(diffbot_fw::BenchParams,
          FIELD(inertia, DEFAULT(0.01), RANGE(1e-6, 100)),
          FIELD(damping, DEFAULT(0.02), RANGE(0, 100)),
          FIELD(friction, DEFAULT(0.05), RANGE(0, 100)),
          FIELD(encoder_cpr, DEFAULT(4096), RANGE(1, 10000000)))
