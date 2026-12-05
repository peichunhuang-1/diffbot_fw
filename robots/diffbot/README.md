# diffbot

The robot of this project: a box on two driven wheels (`left`, `right`) and a caster.

| Resource | Kind | What |
|---|---|---|
| `motors` | `joint_effort` [left, right] | the motors' torques (N·m at the wheel) |
| `encoders` | `joint_state` [left, right] | the wheels' angles (rad), and their speeds when the world gives them |
| `imu` | `imu` | 200 Hz |
| `cam_left`, `cam_right` | `camera` | a stereo pair 0.11 m apart, for ORB-SLAM3 (in Isaac Sim) |
| `truth/base_link` | | the true pose (tests, evaluation) |

`hardware:` holds the wheel radius, the track, the top wheel speed, the motors' torque limit and the encoders'
resolution. A graph names this robot with `robots: { diffbot: { kind: diffbot, path: ../robots/diffbot } }`.

## The test world

`fw_sim_mock` (installed with fw) turns this description into a world without a simulator. With these options the
motors have inertia, friction and a torque limit, the encoders count, and the wheels move the base:

```bash
fw_sim_mock --robot robots/diffbot/robot.yaml:r1 --mode lockstep \
    --motor 0.01,0.02,0.05,1.5 --encoder-cpr 4096 --diff-drive 0.05,0.3
```

`--motor J,B,FC,TMAX`: the inertia (kg·m²) a motor turns, viscous damping (N·m·s/rad), Coulomb friction (N·m) and the
torque limit (N·m).
