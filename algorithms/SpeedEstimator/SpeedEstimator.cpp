// SpeedEstimator: the wheels' speeds from their encoders. An encoder gives angles in whole counts, so the difference
// of two readings jumps by a count's worth (2*pi/cpr / period: 0.77 rad/s at 4096 counts and 500 Hz); a first-order
// low-pass filter with its corner at `cutoff` smooths it, at the cost of some lag. In the group wheel_loop it runs right
// after motors reads, in the same cycle.
#include <cmath>
#include <cstdint>

#include "fw/fw.hpp"
#include "params/estimator_params.hpp"
#include "types/wheels.hpp"

namespace {
// The angle a wheel turned between two readings. The encoders' angle may wrap (the world's joint_state gives it within
// [-2*pi, 2*pi)): a jump of a whole number of turns is a wrap, not motion. Exact while a wheel turns less than half a
// turn a cycle (1570 rad/s at 500 Hz).
double turned(double now, double before) { return std::remainder(now - before, 2 * M_PI); }

class SpeedEstimator {
  public:
    void operator()(const fw::Msg<diffbot_fw::WheelAngles>& angles, const diffbot_fw::EstimatorParams& p,
                    fw::Optional<fw::Msg<diffbot_fw::WheelSpeeds>>& speeds) {
        const std::int64_t now = angles.stamp().ns;
        if (have_ && now > last_ns_) {
            const double dt = (now - last_ns_) * 1e-9;
            const double a = 1.0 - std::exp(-2 * M_PI * p.cutoff * dt);  // the filter's step, for this dt
            speed_.left += a * (turned(angles->left, last_.left) / dt - speed_.left);
            speed_.right += a * (turned(angles->right, last_.right) / dt - speed_.right);
            speeds = fw::make_msg(speed_, angles.stamp());
        }
        if (!have_ || now > last_ns_) last_ = *angles, last_ns_ = now, have_ = true;
    }

    void on_activate() { have_ = false, speed_ = {}; }  // every start, and a world that starts over

  private:
    bool have_ = false;
    diffbot_fw::WheelAngles last_;
    std::int64_t last_ns_ = 0;
    diffbot_fw::WheelSpeeds speed_;
};
}  // namespace

FW_REGISTER_ALGORITHM_CLASS(SpeedEstimator,
    INPUTS(("angles", diffbot_fw::WheelAngles, trigger), ("params", diffbot_fw::EstimatorParams, latest)),
    OUTPUTS(("speeds", diffbot_fw::WheelSpeeds)), ON_ACTIVATE(&SpeedEstimator::on_activate));
