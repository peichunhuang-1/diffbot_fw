# diffbot_fw

The control of a two-wheeled robot on fw, down to the motors: the simulated robot gives two motors (torque commands)
and their encoders, and this project closes the loop on the wheels' speeds, drives the robot with a velocity command,
tracks where it is by its wheels, and takes it to a goal. It is one of the examples of fw's tutorial (B chapters),
beside `orb_slam3_fw`, whose pose can be this robot's feedback.

```
 /goal_pose ──► controller (sub-graph slot) ──cmd──► kinematics ──setpoint──┐
                    ▲ pose                                                   ▼
                    │              ┌──────────── group wheel_loop, 500 Hz ────────────┐
                 WheelOdom ◄───────┤ Motors (device) ─► SpeedEstimator ─► WheelPid ───┤──► torques
                    │              └───────── encoders ◄───────────────────────────────┘
                 /odom, /tf                                   /estop ──► WheelPid (latched stop)
```

| Block | What it does |
|---|---|
| `devices/Motors` | The motors and encoders. Under `--target sim` the robot's `motors` (joint_effort) and `encoders` (joint_state); under the real target the bench's motor model (`bench_motors.hpp`), standing in for hardware |
| `algorithms/SpeedEstimator` | Wheel speeds from encoder angles: differences, then a low-pass filter |
| `algorithms/WheelPid` | Per wheel PI (+D on the measurement, + friction feed-forward), anti-windup, torque limit; the actuator: `SAFE_STOP`, `/estop`, watchdog; an old setpoint counts as standing still |
| `algorithms/kinematics` | `(v, w)` to the wheels' setpoints, scaled down together at the top speed |
| `algorithms/WheelOdom` | Dead reckoning from the encoders: `pose`, `/odom`, `/tf`; the service `/reset_odom` (std_srvs/Trigger) starts it over at the origin |
| `graphs/subgraphs/controller.subgraph.yaml` | The controller's slot: `pose`, `goal` in, `cmd` out; inside, `algorithms/GoToGoal`. Replace it with another sub-graph of the same ports (a planner, a path follower) |

| Graph | |
|---|---|
| `graphs/drive.graph.yaml` | Teleop: `/cmd_vel` to the wheels |
| `graphs/diffbot.graph.yaml` | `/goal_pose` through the controller, on wheel odometry |
| `systems/diffbot_slam.graph.yaml` | The same on ORB-SLAM3's pose: places `pkg://orb_slam3_fw/stereo_inertial_slam.subgraph.yaml`, fed by the world's stereo pair and IMU (blocks only in the world). Needs `orb_slam3_fw` installed (the development container has it, from its release), and Isaac Sim (the test world's images cannot be tracked). In `systems/`, not `graphs/`, so that building this package does not need `orb_slam3_fw` |

The robot is `robots/diffbot/` (its `robot.yaml` and URDF); the graphs name it by a relative path.

## What you need

- ROS 2 humble and fw 0.1.0, both sourced in every shell that builds or runs this project:

  ```bash
  source /opt/ros/humble/setup.bash
  source /opt/fw/setup.bash
  ```

  The development container (`.devcontainer/`, opened with VS Code's **Reopen in Container**) has both, at this fw
  version, with the graph editor.
- `fw doctor` says what is missing, and how to get it: run it first on a new machine.

## Build

From this folder, in a clean shell with the two scripts above sourced:

```bash
colcon build
source install/setup.bash
```

Each new shell sources `install/setup.bash` again (after the two above). A block that is not built is not in
`fw manifest`, and `fw check` says so.

## Check and run

```bash
fw check graphs/drive.graph.yaml          # what is wrong with the graph, before anything runs (both targets)
fw launch graphs/drive.graph.yaml         # runs until Ctrl-C: the bench's motors
fw packages                               # the fw packages this project can use, and where each comes from
fw docs list --types                      # the types they offer; fw docs show <type> for one
```

The documentation of this fw version is in `fw docs --path` (`README.md` there, and `en/` for English).

### In the simulated world

A graph that names a robot (`robots:`) runs in the robot's world with `--target sim`: no hardware is opened, and
blocks marked `targets: [real]` are left out.

```bash
fw_sim_mock --robot robots/diffbot/robot.yaml:r1 --mode lockstep \
    --motor 0.01,0.02,0.05,1.5 --encoder-cpr 4096 --diff-drive 0.05,0.3     # the test world, in its own shell
fw launch graphs/diffbot.graph.yaml --target sim
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
    "{header: {frame_id: odom}, pose: {position: {x: 1.0, y: 0.5}, orientation: {w: 1.0}}}"
ros2 topic pub --once /estop std_msgs/msg/Bool "{data: true}"           # stops the motors until the next start
ros2 service call /reset_odom std_srvs/srv/Trigger                       # the odometry starts over where the robot is
```

`python3 tests/check_wheel_loop.py --project .` runs all of it on the test world and checks the step response, the
stop and the goal (`colcon test` runs it too).

### Tuning the wheel loop

`config/wheel_pid.yaml` holds the gains; change them while it runs (`fw params set 'config://wheel_pid.yaml#/kp' 0.3`) and
watch the taps `estimator.speeds`, `kinematics.setpoint` and `pid.torque` in `fw viewer`. The bench's motor model
(`config/bench.yaml`) and the test world's `--motor` are the same motors, so gains tuned on one hold on the other.

### On the robot

Before the first run on real hardware, and after every change to what drives it:

1. The robot's `robot.yaml` is the one for this robot: its hardware entries, limits and units match the machine.
   `fw check --target real` passes with no warnings you have not read.
2. Every actuator has an emergency-stop input (`estop`) wired to something that can stop it, and a `WATCHDOG` on each
   command port, so a block that stops sending stops the motor.
3. The motors can be cut off by hand (power switch or hardware e-stop) by someone watching the robot, and the robot
   is lifted or has room to move.
4. Run it in the simulated world first; then on the robot at low limits.

## After upgrading fw

A new fw version can change the ABI the built blocks need: a package built against another fw is refused when it is
loaded, and `fw packages` marks it `mismatch`. After `apt-get install` of a new fw:

```bash
rm -rf build install log
colcon build
fw check graphs/drive.graph.yaml
```

and `fw skill --update` renews `.claude/skills/fw/SKILL.md` for the new version. See `concepts/versioning.md` in
`fw docs --path` for what changes the ABI.

## Packaging

`fw pack` makes a `.deb` of this project that `apt-get install` puts under `/opt/ros/humble`. It refuses a
`package.xml` whose maintainer or license still say `TODO`: fill them in first.

```bash
fw pack -o dist --verify
```

## Layout

| Folder | What goes there |
|---|---|
| `algorithms/`, `devices/` | blocks, one folder each (`fw scaffold` or the editor's **New block…** writes them) |
| `types/`, `params/` | message types and parameter structures |
| `graphs/` | `*.graph.yaml`, sub-graphs (`graphs/subgraphs/*.subgraph.yaml`) and trees (`graphs/trees/*.tree.yaml`) |
| `config/` | the parameter files graphs read by `config://` |
| `robots/diffbot/` | the robot: `robot.yaml`, URDF |
| `systems/` | graphs that compose this package with others (`orb_slam3_fw`) |
| `tests/` | the wheel loop on the test world |
| `bags/`, `data/` | recordings and data files |

## License

GPL-3.0 (`LICENSE`), the same as `orb_slam3_fw`, whose SLAM sub-graph `systems/diffbot_slam.graph.yaml` places.
