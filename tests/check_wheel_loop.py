"""The wheel loop on the test world (fw_sim_mock with motors, encoders and a differential drive), end to end:

1. graphs/drive.graph.yaml --target sim: a step of /cmd_vel to 0.4 m/s; the base's true speed rises within RISE s,
   overshoots by less than OVERSHOOT and settles within STEADY of the command.
2. /estop: the next torque the motors are sent is 0, within ESTOP_LATENCY s of simulated time, and nothing else is sent
   after it; the base comes to rest.
3. graphs/diffbot.graph.yaml --target sim (a fresh world): a goal 1 m ahead and 0.5 m left in the odom frame; the base
   reaches it within GOAL_TOLERANCE.

Run it with the project built and sourced (fw, fw_sim_mock and diffbot_fw found):
  python3 tests/check_wheel_loop.py --project <this folder> [--mock <fw_sim_mock>]
"""

import argparse
import math
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool

RISE = 0.35            # s, 10% to 90% of the step
OVERSHOOT = 0.20       # of the step
STEADY = 0.03          # of the step, mean over the step's last 0.5 s
ESTOP_LATENCY = 0.02   # s of simulated time
GOAL_TOLERANCE = 0.12  # m (the controller stops within 0.05 of where odometry says the goal is; odometry drifts)

ap = argparse.ArgumentParser()
ap.add_argument("--project", required=True)
ap.add_argument("--mock", default=shutil.which("fw_sim_mock") or "fw_sim_mock")
ap.add_argument("--keep", action="store_true", help="keep the scratch folder (logs)")
args = ap.parse_args()

failures = []


def check(cond, what):
    print(("ok:   " if cond else "FAIL: ") + what, flush=True)
    if not cond:
        failures.append(what)


scratch = tempfile.mkdtemp(prefix="wheel_loop_")
project = os.path.join(scratch, "project")
shutil.copytree(args.project, project, ignore=shutil.ignore_patterns("build", "install", "log", ".fw", "bags", "out"))
env = dict(os.environ)
env["ROS_DOMAIN_ID"] = env.get("WHEEL_LOOP_DOMAIN", "62")  # its own: the world's topics are global
os.environ["ROS_DOMAIN_ID"] = env["ROS_DOMAIN_ID"]
env["XDG_RUNTIME_DIR"] = os.path.join(scratch, "run")
os.makedirs(env["XDG_RUNTIME_DIR"])
robot = os.path.join(project, "robots", "diffbot", "robot.yaml")

procs = []


def start(name, cmd):
    log = open(os.path.join(scratch, name + ".log"), "w")
    p = subprocess.Popen(cmd, cwd=project, env=env, stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.PIPE,
                         start_new_session=True)
    procs.append(p)
    return p


def stop(p):
    if p.poll() is None:
        os.killpg(p.pid, signal.SIGINT)
        try:
            p.wait(20)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)
            p.wait()


def world():
    exe = [sys.executable, args.mock] if args.mock.endswith(".py") else [args.mock]
    return start("world", exe + [
        "--robot", robot + ":r1", "--mode", "lockstep", "--motor", "0.01,0.02,0.05,1.5", "--encoder-cpr", "4096",
        "--diff-drive", "0.05,0.3"])


rclpy.init()
node = rclpy.create_node("check_wheel_loop")
truth = []    # (sim s, x, y, yaw, v)
torques = []  # (sim s, left, right)


def stamp(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def on_truth(m):
    q = m.pose.pose.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    truth.append((stamp(m.header), m.pose.pose.position.x, m.pose.pose.position.y, yaw, m.twist.twist.linear.x))


def on_torque(m):
    e = dict(zip(m.name, m.effort))
    torques.append((stamp(m.header), e.get("left", math.nan), e.get("right", math.nan)))


node.create_subscription(Odometry, "/r1/truth/base_link", on_truth, qos_profile_sensor_data)
node.create_subscription(JointState, "/r1/motors/cmd", on_torque, qos_profile_sensor_data)
cmd_pub = node.create_publisher(Twist, "/cmd_vel", 10)
estop_pub = node.create_publisher(Bool, "/estop", 10)
goal_pub = node.create_publisher(PoseStamped, "/goal_pose", 10)


def spin_until(cond, wall, every=None):
    """Spins until cond() or `wall` wall seconds; every() is called each 50 ms of wall time"""
    end = time.time() + wall
    next_call = 0
    while time.time() < end:
        if every and time.time() >= next_call:
            every()
            next_call = time.time() + 0.05
        rclpy.spin_once(node, timeout_sec=0.01)
        if cond():
            return True
    return False


def sim_now():
    return truth[-1][0] if truth else 0.0


def launch(graph):
    return start(os.path.basename(graph).split(".")[0], ["fw", "launch", graph, "--target", "sim"])


try:
    # 1. the step response
    w = world()
    drive = launch("graphs/drive.graph.yaml")
    up = spin_until(lambda: len(torques) > 10 and len(truth) > 10 or drive.poll() is not None, 120) and drive.poll() is None
    check(up, "drive.graph.yaml runs in the world (torques sent: %d, truth: %d)" % (len(torques), len(truth)))
    if not up:
        raise RuntimeError("not running")
    V = 0.4
    t0 = sim_now()

    def send_cmd():
        m = Twist()
        m.linear.x = V
        cmd_pub.publish(m)

    spin_until(lambda: sim_now() > t0 + 2.5, 120, send_cmd)
    step = [(t - t0, v) for t, _, _, _, v in truth if t > t0]
    moving = [s for s in step if s[1] > 0.02 * V]
    if not moving:
        check(False, "the base moved after the step")
    else:
        start_t = moving[0][0]  # the command's arrival: the first motion
        t10 = next(t for t, v in step if v >= 0.1 * V)
        t90 = next((t for t, v in step if v >= 0.9 * V), math.inf)
        peak = max(v for _, v in step)
        late = [v for t, v in step if t > step[-1][0] - 0.5]
        mean = sum(late) / len(late)
        print("step: started %.3f s after sending, rise %.3f s, peak %.3f, steady %.4f (of %.2f m/s)" %
              (start_t, t90 - t10, peak, mean, V), flush=True)
        check(t90 - t10 <= RISE, "rise time %.3f s <= %.2f s" % (t90 - t10, RISE))
        check(peak <= V * (1 + OVERSHOOT), "overshoot %.1f%% <= %.0f%%" % (100 * (peak / V - 1), 100 * OVERSHOOT))
        check(abs(mean - V) <= STEADY * V, "steady-state error %.2f%% <= %.0f%%" % (100 * abs(mean / V - 1),
                                                                                    100 * STEADY))

    # 2. the emergency stop, while still driving
    spin_until(lambda: False, 0.3, send_cmd)
    sent_at = sim_now()
    n_before = len(torques)
    estop_pub.publish(Bool(data=True))
    spin_until(lambda: sim_now() > sent_at + 2.0, 60, send_cmd)  # commands keep coming: the stop is latched
    after = torques[n_before:]
    zero = next((i for i, (_, l, r) in enumerate(after) if l == 0 and r == 0), None)
    check(zero is not None, "a zero torque is sent after /estop")
    if zero is not None:
        t_zero = after[zero][0]
        # the stop is measured from the last torque before it: /estop has no stamp of its own in the world's time
        last_drive = after[zero - 1][0] if zero > 0 else torques[n_before - 1][0]
        check(t_zero - last_drive <= ESTOP_LATENCY, "the zero comes %.4f s after the last torque (<= %.3f s)" %
              (t_zero - last_drive, ESTOP_LATENCY))
        rest = after[zero + 1:]
        check(all(l == 0 and r == 0 for _, l, r in rest), "nothing but zero after the stop (%d more sent)" % len(rest))
    check(abs(truth[-1][4]) < 0.01, "the base is at rest after the stop (%.4f m/s)" % truth[-1][4])
    stop(drive)
    stop(w)

    # 3. go to a goal, in a fresh world
    truth.clear()
    torques.clear()
    w = world()
    goto = launch("graphs/diffbot.graph.yaml")
    up = spin_until(lambda: len(truth) > 10 and len(torques) > 10 or goto.poll() is not None, 120) and goto.poll() is None
    check(up, "diffbot.graph.yaml runs in the world")
    if not up:
        raise RuntimeError("not running")
    gx, gy = 1.0, 0.5

    def send_goal():
        m = PoseStamped()
        m.header.frame_id = "odom"
        m.pose.position.x, m.pose.position.y = gx, gy
        m.pose.orientation.w = 1.0
        goal_pub.publish(m)

    x0, y0 = truth[-1][1], truth[-1][2]
    t_goal = sim_now()
    sent = [False]

    def goal_once():
        if not sent[0] or sim_now() < t_goal + 0.5:  # a few times, until the graph surely has it
            send_goal()
            sent[0] = True

    def there():
        _, x, y, _, v = truth[-1]
        return math.hypot(x - x0 - gx, y - y0 - gy) < GOAL_TOLERANCE and abs(v) < 0.005

    reached = spin_until(there, 240, goal_once)
    _, x, y, _, v = truth[-1]
    print("goal: at (%.3f, %.3f), %.3f m from it, after %.1f s of simulated time" %
          (x - x0, y - y0, math.hypot(x - x0 - gx, y - y0 - gy), sim_now() - t_goal), flush=True)
    check(reached, "reaches the goal within %.2f m and stops" % GOAL_TOLERANCE)
except RuntimeError:
    pass
except ExternalShutdownException:  # a SIGINT or SIGTERM to the test (a timeout) shut rclpy down
    check(False, "the test ran to its end (it was interrupted)")
finally:
    for p in procs:
        stop(p)
    node.destroy_node()
    rclpy.try_shutdown()  # rclpy may have shut down already (interrupted)

if failures:
    print("logs in", scratch)
    for name in sorted(os.listdir(scratch)):
        if name.endswith(".log"):
            print("---", name)
            print(open(os.path.join(scratch, name)).read()[-3000:])
    sys.exit(1)
if not args.keep:
    shutil.rmtree(scratch, ignore_errors=True)
print("wheel_loop: ok")
