// motors: the device of the two motors and their encoders, the only block that talks to them. In the group wheel_loop
// it is read first each cycle (the encoders' angles); what wheel_pid sends it (the torques) is written at once.
//
// Under the sim target the framework swaps it for a bridge to the robot's encoders (joint_state) and motors
// (joint_effort): graphs bind it with sim: { encoders: encoders, torque: motors }. Under the real target this example
// has no hardware, so the controller is the bench's model (bench_motors.hpp); a real robot's device would open its
// serial link in ON_CONFIGURE, read the encoders in read() and send the torques in write().
#include "devices/motors/bench_motors.hpp"
#include "fw/fw.hpp"
#include "params/bench_params.hpp"
#include "params/drive_hardware.hpp"
#include "types/wheels.hpp"

namespace {
class Motors {
  public:
    void read(fw::ReadContext& ctx, const diffbot_fw::BenchParams& p, const diffbot_fw::DriveHardware& hw) {
        bench_.advance(ctx.now().ns, p, hw.max_torque);
        ctx.emit("encoders", bench_.encoders(p.encoder_cpr), ctx.now());
    }
    void write(const diffbot_fw::WheelTorques& t) { bench_.command(t); }

  private:
    diffbot_fw::BenchMotors bench_;
};
}  // namespace

FW_REGISTER_DEVICE(Motors,
    INPUTS(("params", diffbot_fw::BenchParams, latest), ("hw", diffbot_fw::DriveHardware, latest)),
    OUTPUTS(("encoders", diffbot_fw::WheelAngles)),
    ON_READ(&Motors::read, USES("params", "hw")),
    ON(("torque", diffbot_fw::WheelTorques, trigger), &Motors::write));
