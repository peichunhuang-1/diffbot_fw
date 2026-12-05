#pragma once
// OdomParams: how often algorithms/wheel_odom sends the pose it integrates at every encoder reading.

#include "fw/fw.hpp"

namespace diffbot_fw {

struct OdomParams {
    double rate = 50.0;  // Hz
};

}  // namespace diffbot_fw

FW_PARAMS(diffbot_fw::OdomParams, FIELD(rate, DEFAULT(50.0), RANGE(0.1, 1000)))
