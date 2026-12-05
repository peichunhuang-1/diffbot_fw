// wheel_odom: the robot's pose from its wheels (dead reckoning). Every encoder reading moves the pose by the distance
// each wheel rolled since the last one: forward (dl + dr) / 2 along the mean heading, turning (dr - dl) / track.
// Angles rather than speeds: summing angle differences loses nothing to the speed estimate's filter.
//
// It sends, at most `rate` times a second: the pose in the odom frame (`pose`, the controller's feedback by default),
// the same with the speeds as nav_msgs/Odometry (`odom`, for ROS's /odom) and the odom -> base_link transform (`tf`).
// The pose drifts: wheels slip, and the track is never exactly the robot's. Feedback that does not drift (ORB-SLAM3's
// pose, graphs/diffbot_slam.graph.yaml) takes its place in the controller.
#include <cmath>
#include <cstdint>

#include "fw/fw.hpp"
#include "fw/ros/msgs/geometry.hpp"
#include "fw/ros/msgs/nav.hpp"
#include "params/drive_hardware.hpp"
#include "params/odom_params.hpp"
#include "types/wheels.hpp"

namespace {
fw::Quaternion yaw_to_quaternion(double yaw) { return {0, 0, std::sin(yaw / 2), std::cos(yaw / 2)}; }

class WheelOdom {
  public:
    void operator()(const fw::Msg<diffbot_fw::WheelAngles>& angles, const diffbot_fw::DriveHardware& hw,
                    const diffbot_fw::OdomParams& p, fw::Optional<fw::PoseStamped>& pose,
                    fw::Optional<fw::Odometry>& odom, fw::Optional<fw::TransformStamped>& tf) {
        const std::int64_t now = angles.stamp().ns;
        if (!have_) {
            last_ = *angles, last_ns_ = sent_ns_ = now, have_ = true;
            return;
        }
        if (now <= last_ns_) return;
        const double dl = (angles->left - last_.left) * hw.wheel_radius;
        const double dr = (angles->right - last_.right) * hw.wheel_radius;
        const double dt = (now - last_ns_) * 1e-9;
        const double ds = (dl + dr) / 2, dyaw = (dr - dl) / hw.track;
        x_ += ds * std::cos(yaw_ + dyaw / 2);
        y_ += ds * std::sin(yaw_ + dyaw / 2);
        yaw_ = std::remainder(yaw_ + dyaw, 2 * M_PI);
        v_ += 0.2 * (ds / dt - v_), w_ += 0.2 * (dyaw / dt - w_);  // smoothed: the counts are coarse at 500 Hz
        last_ = *angles, last_ns_ = now;

        if ((now - sent_ns_) * 1e-9 < 1.0 / p.rate) return;
        sent_ns_ = now;
        fw::Pose here{{x_, y_, 0}, yaw_to_quaternion(yaw_)};
        pose = fw::PoseStamped{"odom", here};
        fw::Odometry o{"odom", "base_link", {here, {}}, {{{v_, 0, 0}, {0, 0, w_}}, {}}};
        odom = o;
        tf = fw::TransformStamped{"odom", "base_link", {{x_, y_, 0}, here.orientation}};
    }

    void on_activate() { have_ = false, x_ = y_ = yaw_ = v_ = w_ = 0; }  // every start, and a world that starts over

  private:
    bool have_ = false;
    diffbot_fw::WheelAngles last_;
    std::int64_t last_ns_ = 0, sent_ns_ = 0;
    double x_ = 0, y_ = 0, yaw_ = 0, v_ = 0, w_ = 0;
};
}  // namespace

FW_REGISTER_ALGORITHM_CLASS(WheelOdom,
    INPUTS(("angles", diffbot_fw::WheelAngles, trigger), ("hw", diffbot_fw::DriveHardware, latest),
           ("params", diffbot_fw::OdomParams, latest)),
    OUTPUTS(("pose", fw::PoseStamped), ("odom", fw::Odometry), ("tf", fw::TransformStamped)),
    ON_ACTIVATE(&WheelOdom::on_activate));
