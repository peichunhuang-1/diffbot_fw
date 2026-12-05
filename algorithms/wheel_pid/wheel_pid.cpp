// wheel_pid: the wheels' speed controller, and the actuator that writes the motors. Each cycle of the group wheel_loop
// it takes the measured speeds (speed_estimator) and the setpoint (kinematics, a latest input: it comes from outside
// the group), and sends each motor a torque: a PI controller on the speed error, a D term on the measured speed, and a
// feed-forward against Coulomb friction, limited to the motors' torque.
//
// - Anti-windup: the integral stops growing while the torque is at its limit in the same direction, and is itself
//   kept within the torque limit.
// - A setpoint older than setpoint_timeout counts as standing still: when its source stops (the controller crashed, the
//   link to it is cut), the wheels are braked to rest rather than left at the last speed.
// - SAFE_STOP sends zero torque: when the box stops, /estop says so (latched until the next activate), a handler
//   throws, or the loop's speeds stop coming for the watchdog's time.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>

#include "fw/fw.hpp"
#include "fw/ros/msgs/std.hpp"
#include "params/drive_hardware.hpp"
#include "params/pid_params.hpp"
#include "types/wheels.hpp"

namespace {
class WheelPid {
  public:
    void on_speeds(const fw::Msg<diffbot_fw::WheelSpeeds>& speeds,
                   fw::Optional<fw::Msg<diffbot_fw::WheelSpeeds>> setpoint, const diffbot_fw::DriveHardware& hw,
                   const diffbot_fw::PidParams& p, fw::Optional<diffbot_fw::WheelTorques>& torque) {
        const std::int64_t now = speeds.stamp().ns;
        const double dt = last_ns_ != 0 && now > last_ns_ ? (now - last_ns_) * 1e-9 : 0.0;
        last_ns_ = now;
        diffbot_fw::WheelSpeeds want;  // standing still, unless a fresh setpoint says otherwise
        if (setpoint && (now - setpoint->stamp().ns) * 1e-9 <= p.setpoint_timeout) want = **setpoint;
        torque = diffbot_fw::WheelTorques{left_.update(want.left, speeds->left, dt, hw, p),
                                          right_.update(want.right, speeds->right, dt, hw, p)};
    }

    bool on_estop(const fw::Bool& stop) { return stop.data; }

    void safe_stop(fw::StopReason, fw::Optional<diffbot_fw::WheelTorques>& torque) {
        torque = diffbot_fw::WheelTorques{};
        left_ = right_ = {};  // the next command starts from nothing
        last_ns_ = 0;
    }

  private:
    struct Loop {
        double integral = 0;  // N*m
        double last_speed = 0;
        bool have_last = false;

        double update(double want, double speed, double dt, const diffbot_fw::DriveHardware& hw,
                      const diffbot_fw::PidParams& p) {
            want = std::clamp(want, -hw.max_speed, hw.max_speed);
            const double err = want - speed;
            const double d = have_last && dt > 0 ? -p.kd * (speed - last_speed) / dt : 0.0;
            last_speed = speed, have_last = true;
            const double ff = want > 0 ? p.friction : want < 0 ? -p.friction : 0.0;
            const double u = p.kp * err + integral + d + ff;
            const bool saturated = (u >= hw.max_torque && err > 0) || (u <= -hw.max_torque && err < 0);
            if (!saturated) integral = std::clamp(integral + p.ki * err * dt, -hw.max_torque, hw.max_torque);
            return std::clamp(u, -hw.max_torque, hw.max_torque);
        }
    };
    Loop left_, right_;
    std::int64_t last_ns_ = 0;
};
}  // namespace

FW_REGISTER_ALGORITHM_CLASS(WheelPid,
    INPUTS(("setpoint", diffbot_fw::WheelSpeeds, latest), ("hw", diffbot_fw::DriveHardware, latest),
           ("gains", diffbot_fw::PidParams, latest)),
    OUTPUTS(("torque", diffbot_fw::WheelTorques)),
    ON(("speeds", diffbot_fw::WheelSpeeds, trigger), &WheelPid::on_speeds, USES("setpoint", "hw", "gains"),
       EMITS("torque")),
    ON_EMERGENCY(("estop", fw::Bool, trigger), &WheelPid::on_estop),
    SAFE_STOP(&WheelPid::safe_stop, EMITS("torque")),
    WATCHDOG("speeds", std::chrono::milliseconds(50)));
