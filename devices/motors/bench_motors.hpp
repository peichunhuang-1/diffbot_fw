#pragma once
// The bench's motor controller: two motors as a model, standing in for the hardware this example's robot does not
// have. Each holds the last torque it was given (limited), and turns its inertia against viscous damping and
// Coulomb friction; a wheel at rest stays at rest while the torque does not overcome the friction. The encoders count
// whole steps of 2*pi/cpr. It is the same model as the test world's (fw_sim_mock --motor, --encoder-cpr), so a gain
// tuned on the bench holds in that world.

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "params/bench_params.hpp"
#include "types/wheels.hpp"

namespace diffbot_fw {

class BenchMotors {
  public:
    void command(const WheelTorques& t) { torque_ = t; }

    // Moves both motors on to now_ns (ROS time), in steps of at most 1 ms
    void advance(std::int64_t now_ns, const BenchParams& p, double max_torque) {
        if (last_ns_ != 0 && now_ns > last_ns_) {
            double left = std::clamp((now_ns - last_ns_) * 1e-9, 0.0, 0.1);  // a long pause is not caught up
            while (left > 0) {
                const double dt = std::min(left, 1e-3);
                step(left_, torque_.left, dt, p, max_torque);
                step(right_, torque_.right, dt, p, max_torque);
                left -= dt;
            }
        }
        last_ns_ = now_ns;
    }

    // What the encoders count: each angle in whole steps
    WheelAngles encoders(int cpr) const {
        const double q = 2 * M_PI / std::max(cpr, 1);
        return {std::floor(left_.angle / q) * q, std::floor(right_.angle / q) * q};
    }

  private:
    struct Wheel {
        double angle = 0, speed = 0;
    };

    static void step(Wheel& w, double torque, double dt, const BenchParams& p, double max_torque) {
        const double t = std::clamp(torque, -max_torque, max_torque);
        if (w.speed == 0 && std::abs(t) <= p.friction) return;  // stuck: static friction holds it
        const double dir = w.speed != 0 ? (w.speed > 0 ? 1.0 : -1.0) : (t > 0 ? 1.0 : -1.0);
        const double before = w.speed;
        w.speed += (t - p.damping * w.speed - p.friction * dir) / p.inertia * dt;
        if (before != 0 && (before > 0) != (w.speed > 0) && std::abs(t) <= p.friction) w.speed = 0;  // friction stops it
        w.angle += w.speed * dt;
    }

    Wheel left_, right_;
    WheelTorques torque_;
    std::int64_t last_ns_ = 0;
};

}  // namespace diffbot_fw
