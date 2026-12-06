// GoToGoal: the simple controller of graphs/subgraphs/controller.subgraph.yaml. At every pose it turns toward the
// goal and drives at it: the turn rate in proportion to the heading error, the forward speed in proportion to the
// distance and reduced by cos(heading error), so that it turns in place when the goal is behind it. Within
// `tolerance` it stops. Without a goal yet it stands still.
//
// The pose and the goal must be in the same frame (odom with wheel odometry, the map with ORB-SLAM3's pose): a goal
// in another frame is refused (it stands still, and its health says why) rather than steered to by mistake.
#include <algorithm>
#include <cmath>

#include "fw/fw.hpp"
#include "fw/ros/msgs/geometry.hpp"
#include "params/go_to_goal_params.hpp"

namespace {
double yaw_of(const fw::Quaternion& q) {
    return std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
}

class GoToGoal {
  public:
    void operator()(fw::Context& ctx, const fw::PoseStamped& pose, fw::Optional<const fw::PoseStamped&> goal,
                    const diffbot_fw::GoToGoalParams& p, fw::Twist& cmd) {
        cmd = {};
        if (!goal) return;
        const bool same_frame = goal->frame_id.empty() || goal->frame_id == pose.frame_id;
        if (same_frame != frames_ok_) {  // health says so once, when it changes
            frames_ok_ = same_frame;
            if (same_frame) ctx.report(fw::Health::ok, "");
            else ctx.report(fw::Health::degraded, "goal in frame '" + goal->frame_id + "', pose in '" + pose.frame_id +
                                                      "': standing still");
        }
        if (!same_frame) return;
        const double dx = goal->pose.position.x - pose.pose.position.x;
        const double dy = goal->pose.position.y - pose.pose.position.y;
        const double distance = std::hypot(dx, dy);
        if (distance < p.tolerance) return;
        const double err = std::remainder(std::atan2(dy, dx) - yaw_of(pose.pose.orientation), 2 * M_PI);
        cmd.linear.x = std::clamp(p.k_distance * distance * std::max(0.0, std::cos(err)), 0.0, p.max_speed);
        cmd.angular.z = std::clamp(p.k_heading * err, -p.max_turn, p.max_turn);
    }

  private:
    bool frames_ok_ = true;
};
}  // namespace

FW_REGISTER_ALGORITHM_CLASS(GoToGoal,
    INPUTS(("pose", fw::PoseStamped, trigger), ("goal", fw::PoseStamped, latest),
           ("params", diffbot_fw::GoToGoalParams, latest)),
    OUTPUTS(("cmd", fw::Twist)));
