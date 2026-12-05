#pragma once
// GoToGoalParams: the simple controller of graphs/subgraphs/controller.subgraph.yaml (algorithms/go_to_goal).

#include "fw/fw.hpp"

namespace diffbot_fw {

struct GoToGoalParams {
    double k_distance = 0.8;  // 1/s: forward speed per metre to the goal
    double k_heading = 2.5;   // 1/s: turn rate per radian of heading error
    double max_speed = 0.5;   // m/s
    double max_turn = 2.0;    // rad/s
    double tolerance = 0.05;  // m: closer than this is there
};

}  // namespace diffbot_fw

FW_PARAMS(diffbot_fw::GoToGoalParams,
          FIELD(k_distance, DEFAULT(0.8), RANGE(0, 100)),
          FIELD(k_heading, DEFAULT(2.5), RANGE(0, 100)),
          FIELD(max_speed, DEFAULT(0.5), RANGE(0, 10)),
          FIELD(max_turn, DEFAULT(2.0), RANGE(0, 50)),
          FIELD(tolerance, DEFAULT(0.05), RANGE(0.001, 10)))
