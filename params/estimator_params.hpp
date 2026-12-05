#pragma once
// EstimatorParams: how algorithms/speed_estimator turns encoder angles into speeds.

#include "fw/fw.hpp"

namespace diffbot_fw {

struct EstimatorParams {
    double cutoff = 25.0;  // Hz: the low-pass filter's corner, after differencing the angles
};

}  // namespace diffbot_fw

FW_PARAMS(diffbot_fw::EstimatorParams, FIELD(cutoff, DEFAULT(25.0), RANGE(0.1, 1000)))
