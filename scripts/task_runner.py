#!/usr/bin/env python3
"""
task_runner: give TIAGo household jobs in a scanned home and call it back to its dock at
random moments, logging every job and every return.

Start the home with the robot on its dock (the converter prints the dock pose) and Nav2:
  ros2 launch elderly_care_robot_sim robot_in_house.launch.py world:=../homes/guest_flat/guest_flat.world \
    x:=-2.20 y:=0.59 yaw:=0.00
  ros2 launch elderly_care_robot_sim navigation.launch.py world:=../homes/guest_flat/guest_flat.world \
    map:=$(ros2 pkg prefix elderly_care_robot_sim)/share/elderly_care_robot_sim/homes/guest_flat/map.yaml \
    x:=-2.20 y:=0.59 yaw:=0.00
Then one of:
  ros2 run elderly_care_robot_sim task_runner.py --ros-args -p use_sim_time:=true -p home:=guest_flat \
    -p task:=patrol -p returns:=5 -p seed:=1 -p social:=false
  ros2 run elderly_care_robot_sim task_runner.py --ros-args -p use_sim_time:=true -p home:=guest_flat \
    -p task:=room -p room:=Bathroom
  ros2 run elderly_care_robot_sim task_runner.py --ros-args -p use_sim_time:=true -p home:=guest_flat \
    -p task:=resident

Tasks:
  patrol    visit the patrol goals (every room the robot can reach), nearest first, looping;
            skips rooms named in patrol_skip and goals within 0.5 m of the dock
  room      go to the most open spot of the named room
  resident  stand approach_distance from the resident, facing them, as if handing something
            over; repeated every resident_wait seconds while returns are still due
  mixed     a random job each time: a room's patrol goal or the resident

Return to dock: with returns > 0, a "go back to the dock" call comes at random sim times,
gap_min to gap_max seconds apart (drawn from seed). The robot drops its job, gets
dock_timeout seconds to reach the dock (if Nav2 gives up, the goal is sent again until the
time is up), stays rest seconds, then carries on. The run ends
after that many returns, or after duration sim seconds if set (0 = no limit). With
returns = 0, room and resident do their job once and exit. A patrol stops after tours
rounds of the rooms if tours > 0 (0 = no limit).

social is only written to the log: pass the same value as navigation.launch.py's social:=
(both default to false).

Nav2 only drives to a goal's position (its goal checker accepts any heading). Where the heading
matters, the dock and facing the resident, the robot then turns on the spot with Nav2's spin
behaviour, using Nav2's own heading estimate; that turn counts towards the job's time.

Lost robot: when Nav2 gives up and its pose puts the robot inside a wall or furniture, the
robot cannot be there, so its localisation is wrong. It then spreads AMCL's guesses around
the current estimate and asks AMCL to re-check them against the laser without moving, and
tries the goal again while the job's time lasts. Each such re-localisation is counted in the
row's relocalised column.

Wedged robot: with a wall, door jamb or furniture within a few centimetres of the robot's
edge, Nav2 counts every move as a collision
and would never move again. When Nav2 gives up there, or the robot has not moved for
stall_time while trying, it creeps 0.15 m straight ahead or back, whichever the map and laser
show more room for, and tries the goal again. Each nudge is counted in the row's unstuck column.
A creep that moved the robot less than half its length is followed, from the same place, by
one the other way.

Frozen robot: when the robot has not moved at all for FREEZE_TIME, even with nothing at its
edge, it creeps clear as above and gives the goal up.

Tight spots: the converter lists apart the goals behind a gap that leaves the robot under
0.06 m a side (tight_spots in annotations.yaml); the patrol skips them. After the run's last
return (patrol with returns > 0, tight true), the robot tries each from the dock within
tight_timeout (kind tight) and drives back to the dock (kind tight_return). If it does not get
back, the spots left are logged as skipped (reason not_docked) rather than tried from there.

Docked = Nav2 succeeded AND the true pose (/ground_truth/odom, not AMCL) is within
dock_xy_tol and dock_yaw_tol of the dock pose (0.25 m, 0.25 rad: Nav2's goal checker stops
within 0.05 of where AMCL thinks it is, plus room for AMCL's error). The final errors are
logged, so stricter thresholds can be applied in the analysis.

Output in log_dir/<run_id>/ (run_id defaults to <home>_<task>_seed<seed>):
  events.csv  one row per job or return: times, result, failure reason, Nav2 error, path
              driven (ground truth), final error, how far Nav2's pose estimate (map ->
              base_footprint, i.e. AMCL plus odometry since its last update) was from the
              true pose at the end, how far wheel odometry alone has drifted from it since
              the run started (a push from furniture shows here, not in AMCL), and where the robot and resident were (room, nearest
              doorway) when it started
  trace.csv   every trace_period sim seconds (0 = off): the true pose and Nav2's estimate, to
              see where along a path the estimate goes wrong
  run.yaml    every parameter, ROS distro, start time and the checksums of the home's
              files: what is needed to repeat the run
Each row is also published as JSON on /task_events, so a bag holds it. Record with:
  ros2 bag record -o <dir> /ground_truth/odom /people/odom /task_events /clock
"""
import csv
import hashlib
import json
import math
import os
import random
import time

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose, Spin
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import Empty
from tf2_ros import Buffer, TransformListener

FIELDS = ['run_id', 'home', 'social', 'seed', 'n', 'kind', 'target', 'goal_x', 'goal_y', 'goal_yaw',
          't_start', 't_end', 'duration_s', 'result', 'reason', 'nav2_status', 'nav2_error',
          'attempts', 'path_m', 'end_x', 'end_y', 'err_xy_m', 'err_yaw_rad',
          'loc_err_m', 'loc_err_yaw_rad', 'odom_drift_m', 'odom_drift_yaw_rad',
          'robot_x', 'robot_y', 'robot_room', 'resident_x', 'resident_y', 'resident_room',
          'resident_doorway', 'resident_dist_m', 'relocalised', 'unstuck']
# The estimate counts as lost when a disc this size around it overlaps walls or furniture:
# the robot's 0.275 m radius minus more than AMCL's usual error near walls (about 0.1 m),
# so a normal estimate never triggers it.
LOST_RADIUS = 0.15
# Guesses are spread this much around the lost estimate.
RELOC_XY_STD = 0.5
RELOC_YAW_STD = 0.5
RELOC_UPDATES = 20         # laser updates AMCL makes without motion to settle on one pose
# Wedged: the laser sees something within the robot's radius plus this. In homes_pilot the
# robot froze for good 0.03-0.04 m beyond its radius from a door jamb: the costmap's 0.05 m
# cells put the jamb inside it. A centred robot in a 0.71 m door is 0.08 m clear.
UNSTICK_MARGIN = 0.06
# A jamb beside or behind the robot is outside the laser's 220 degrees, so the map is checked
# too. Nav2's own recoveries can keep a goal alive for minutes without moving the robot (a
# 180 s patrol timed out that way), so a still robot is checked while the goal runs too.
STALL_TIME = 20.0          # s, Nav2's controller patience
STALL_MOVE = 0.05          # m
# Not moving at all for this long ends the wait even with nothing at the robot's edge: at
# Property 1's 0.64 m gaps Nav2 kept a path, MPPI sent near-zero speeds and the progress
# checker never fired, for up to 20 min. Stalls that cleared by themselves lasted 20-60 s.
FREEZE_TIME = 60.0         # s
UNSTICK_DIST = 0.15        # m crept, enough to bring a jamb beside the robot clear of it
UNSTICK_SPEED = 0.05       # m/s, slow enough for a push against something unseen to be harmless
STATUS = {GoalStatus.STATUS_SUCCEEDED: 'succeeded', GoalStatus.STATUS_CANCELED: 'canceled',
          GoalStatus.STATUS_ABORTED: 'aborted'}


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def pose2d(pose):
    q = pose.orientation
    return pose.position.x, pose.position.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def compose(a, b):
    """Pose b, given in frame a, expressed in a's parent frame."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2])


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return -c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2]


def read_pgm(path):
    """Returns (width, height, cells) with cell k = y * width + x and y up, like the converter."""
    with open(path, 'rb') as f:
        raw = f.read()
    header, pos = [], 0
    while len(header) < 4:
        end = raw.index(b'\n', pos)
        header += raw[pos:end].split()
        pos = end + 1
    w, h = int(header[1]), int(header[2])
    px = raw[pos:pos + w * h]
    return w, h, bytes(b for y in range(h - 1, -1, -1) for b in px[y * w:(y + 1) * w])


class Home:
    def __init__(self, folder):
        self.folder = folder
        with open(os.path.join(folder, 'annotations.yaml')) as f:
            self.ann = yaml.safe_load(f)
        g = self.ann['grid']
        self.res, (self.x0, self.y0) = g['resolution'], g['origin']
        self.nx, self.ny, self.map = read_pgm(os.path.join(folder, 'costmap.pgm'))
        _, _, self.rooms = read_pgm(os.path.join(folder, 'rooms.pgm'))
        self.names = {r['id']: r['name'] for r in self.ann['rooms']}
        self.dock = self.ann.get('dock')
        self.patrol = self.ann.get('patrol') or []
        self.tight = self.ann.get('tight_spots') or []

    def cell(self, x, y):
        cx, cy = int((x - self.x0) / self.res), int((y - self.y0) / self.res)
        return cy * self.nx + cx if 0 <= cx < self.nx and 0 <= cy < self.ny else None

    def room(self, x, y):
        k = self.cell(x, y)
        return self.names.get(self.rooms[k], '') if k is not None else 'outside'

    def doorway(self, x, y, within=0.6):
        """The doorway a person at (x, y) stands in or next to, as 'A / B', else ''."""
        near = [(math.hypot(d['x'] - x, d['y'] - y), d) for d in self.ann.get('doors') or []]
        near = [n for n in near if n[0] <= within]
        return ' / '.join(min(near, key=lambda n: n[0])[1]['between']) if near else ''

    def fits(self, x, y, radius):
        """True if every map cell under a disc of this radius is free."""
        r = int(math.ceil(radius / self.res))
        c = self.cell(x, y)
        if c is None:
            return False
        cx, cy = c % self.nx, c // self.nx
        for dy in range(-r, r + 1):
            for dx in range(-r, r + 1):
                if (dx * dx + dy * dy) * self.res ** 2 > radius ** 2:
                    continue
                xx, yy = cx + dx, cy + dy
                if not (0 <= xx < self.nx and 0 <= yy < self.ny) or self.map[yy * self.nx + xx] != 254:
                    return False
        return True

    def checksums(self):
        out = {}
        for name in sorted(os.listdir(self.folder)):
            path = os.path.join(self.folder, name)
            if os.path.isfile(path) and not name.endswith('.png'):
                with open(path, 'rb') as f:
                    out[name] = hashlib.sha256(f.read()).hexdigest()[:16]
        return out


class TaskRunner(Node):
    def __init__(self):
        super().__init__('task_runner')
        p = self.declare_parameters('', [
            ('home', 'guest_flat'), ('task', 'patrol'), ('room', ''), ('returns', 0), ('seed', 0),
            ('gap_min', 60.0), ('gap_max', 240.0), ('dock_timeout', 180.0), ('task_timeout', 180.0),
            ('tight', True), ('tight_timeout', 120.0),
            ('rest', 10.0), ('duration', 0.0), ('resident_wait', 20.0), ('tours', 0),
            ('approach_distance', 1.0), ('robot_radius', 0.275),
            ('dock_xy_tol', 0.25), ('dock_yaw_tol', 0.25),
            ('social', False), ('patrol_skip', 'closet,cupboard,storage'), ('log_dir', os.path.expanduser('~/runs')), ('run_id', ''),
            ('trace_period', 0.5)])
        self.p = {q.name: q.value for q in p}
        if self.p['task'] not in ('patrol', 'room', 'resident', 'mixed'):
            raise SystemExit(f"task must be patrol, room, resident or mixed, not {self.p['task']!r}")
        share = get_package_share_directory('elderly_care_robot_sim')
        self.home = Home(os.path.join(share, 'homes', self.p['home']))
        if not self.home.dock and self.p['returns'] > 0:
            raise SystemExit(f"{self.p['home']}: annotations.yaml has no dock pose; set one by hand")
        if not self.home.patrol and self.p['task'] in ('patrol', 'mixed', 'room'):
            raise SystemExit(f"{self.p['home']}: annotations.yaml has no patrol goals; rerun scan_to_world.py")
        if self.p['task'] == 'room' and self.p['room'] not in {g['room'] for g in self.home.patrol}:
            rooms = sorted({g['room'] for g in self.home.patrol})
            raise SystemExit(f"room must be one the robot can reach: {', '.join(rooms)}")
        skip = [w.strip().lower() for w in self.p['patrol_skip'].split(',') if w.strip()]
        dock = self.home.dock or {}
        # A care robot has no reason to drive into a closet, and closets barely fit it: their
        # goals ended 0.3 m short or with no path. A goal on the dock checks nothing.
        self.tour_goals = [g for g in self.home.patrol
                           if not any(w in g['room'].lower() for w in skip)
                           and math.hypot(g['x'] - dock.get('x', 1e9), g['y'] - dock.get('y', 1e9)) >= 0.5]
        if not self.tour_goals and self.p['task'] in ('patrol', 'mixed'):
            raise SystemExit(f"{self.p['home']}: every patrol goal is skipped; change patrol_skip")
        self.rng = random.Random(self.p['seed'])
        self.run_id = self.p['run_id'] or f"{self.p['home']}_{self.p['task']}_seed{self.p['seed']}"

        self.robot = None          # (x, y, yaw) from ground truth
        self.odometer = 0.0        # metres driven, ground truth
        self.resident = None       # (x, y)
        self.odom = None           # (x, y, yaw) from wheel odometry, in its own odom frame
        self.odom_origin = None    # true map -> odom at the start, so drift is measured from 0
        self.create_subscription(Odometry, '/ground_truth/odom', self.on_robot, 10)
        self.create_subscription(Odometry, '/people/odom', self.on_person, 10)
        self.create_subscription(Odometry, '/mobile_base_controller/odom', self.on_odom, 10)
        # /amcl_pose is published only after update_min_d / update_min_a of motion, so it lags;
        # map -> base_footprint is what Nav2 itself uses.
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.events = self.create_publisher(String, '/task_events', 10)
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.spinner = ActionClient(self, Spin, 'spin')
        self.initial_pose = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
        self.nomotion = self.create_client(Empty, '/request_nomotion_update')
        self.relocalisations = 0
        self.scan = None
        self.create_subscription(LaserScan, '/scan_raw', self.on_scan, qos_profile_sensor_data)
        # Nav2's own velocity input to twist_mux: free once Nav2 has given up the goal, and
        # teleop (key_vel) still overrides it.
        self.nudge = self.create_publisher(Twist, '/nav_vel', 1)
        self.unsticks = 0
        self.last_creep = None
        self.n = 0
        self.next_call = None

    def on_robot(self, msg):
        pose = pose2d(msg.pose.pose)
        if self.robot:
            self.odometer += math.hypot(pose[0] - self.robot[0], pose[1] - self.robot[1])
        self.robot = pose

    def on_odom(self, msg):
        self.odom = pose2d(msg.pose.pose)

    def estimate(self):
        """(x, y, yaw) where Nav2 thinks the robot is, or None."""
        try:
            t = self.tf.lookup_transform('map', 'base_footprint', Time()).transform
        except Exception:
            return None
        q = t.rotation
        return (t.translation.x, t.translation.y,
                math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def pose_ready(self, max_age=1.0):
        """Whether Nav2 has a current pose for the robot (the map -> base_footprint chain)."""
        try:
            stamp = self.tf.lookup_transform('map', 'base_footprint', Time()).header.stamp
        except Exception:
            return False
        return self.now() - (stamp.sec + stamp.nanosec * 1e-9) <= max_age

    def on_scan(self, msg):
        self.scan = msg

    def on_person(self, msg):
        if msg.child_frame_id in ('resident', ''):
            self.resident = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def wait(self, seconds):
        end = self.now() + seconds
        while rclpy.ok() and self.now() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def call_due(self):
        return self.next_call is not None and self.now() >= self.next_call

    def schedule_call(self):
        if self.n_returns < self.p['returns']:
            self.next_call = self.now() + self.rng.uniform(self.p['gap_min'], self.p['gap_max'])
        else:
            self.next_call = None

    # Navigation --------------------------------------------------------------------------

    def send(self, x, y, yaw):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = float(x), float(y)
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        future = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        handle = future.result()
        return handle if handle and handle.accepted else None

    def cancel(self, handle, result):
        future = handle.cancel_goal_async()
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        # A goal sent while Nav2 is still winding down the cancelled one is aborted at once
        # , so wait until the old goal has ended.
        rclpy.spin_until_future_complete(self, result, timeout_sec=10.0)

    def navigate(self, x, y, yaw, timeout, interruptible=True, retarget=None, retry=False):
        """Drive to (x, y, yaw). Returns (outcome, nav2_status, nav2_error, attempts), outcome
        one of succeeded, aborted, canceled, rejected, timeout, interrupted (a dock call came).
        retarget() may return a new (x, y, yaw) while driving; the goal is then replaced.
        With retry, an aborted goal is sent again until the timeout runs out. Whenever Nav2 has
        lost the robot's pose, it waits for it and sends the same goal again: on a busy machine
        the pose lapsed for 15-40 s and every goal sent meanwhile failed within 0.1 s."""
        start, attempts = self.now(), 0
        while True:
            while not self.pose_ready():
                if self.now() - start > timeout:
                    return 'timeout', '', 'no robot pose', attempts
                if interruptible and self.call_due():
                    return 'interrupted', '', '', attempts
                self.wait(0.5)
            attempts += 1
            handle = self.send(x, y, yaw)
            if handle is None:
                return 'rejected', '', '', attempts
            result = handle.get_result_async()
            last_check = self.now()
            still_since, still_at, stalled = self.now(), self.estimate(), False
            frozen_since, frozen_check, frozen_at, frozen = self.now(), self.now(), still_at, False
            while rclpy.ok() and not result.done():
                rclpy.spin_once(self, timeout_sec=0.05)
                if self.now() - start > timeout:
                    self.cancel(handle, result)
                    return 'timeout', '', '', attempts
                if interruptible and self.call_due():
                    self.cancel(handle, result)
                    return 'interrupted', '', '', attempts
                if retarget and self.now() - last_check >= 1.0:
                    last_check = self.now()
                    new = retarget()
                    if new:
                        newer = self.send(*new)
                        if newer is not None:
                            handle, result = newer, newer.get_result_async()
                if self.now() - still_since >= STALL_TIME:
                    here = self.estimate()
                    if (here and still_at and math.hypot(here[0] - still_at[0], here[1] - still_at[1]) < STALL_MOVE
                            and self.wedged() and self.now() - start + UNSTICK_DIST / UNSTICK_SPEED + 1.0 < timeout):
                        self.cancel(handle, result)
                        stalled = True
                        break
                    still_since, still_at = self.now(), here
                if self.now() - frozen_check >= 1.0:
                    frozen_check, here = self.now(), self.estimate()
                    if here and (not frozen_at or math.hypot(here[0] - frozen_at[0],
                                                             here[1] - frozen_at[1]) >= STALL_MOVE):
                        frozen_since, frozen_at = self.now(), here
                    elif here and self.now() - frozen_since >= FREEZE_TIME:
                        self.cancel(handle, result)
                        frozen = True
                        break
            if frozen:
                self.get_logger().warn(f'The robot has not moved for {FREEZE_TIME:.0f} s; creeping clear'
                                       + (', then trying again' if retry else ' and giving up the goal'))
                if self.now() - start + UNSTICK_DIST / UNSTICK_SPEED + 1.0 < timeout:
                    self.unstick()
                if retry and self.now() - start + 1.0 < timeout:
                    continue
                return 'stuck', '', '', attempts
            if stalled:
                self.get_logger().warn('The robot has not moved with an obstacle at its edge; creeping clear, then trying again')
                self.unstick()
                continue
            r = result.result()
            status = STATUS.get(r.status, str(r.status))
            code = getattr(r.result, 'error_code', 0)
            msg = getattr(r.result, 'error_msg', '')
            error = f'{code} {msg}'.strip() if code else ''
            if status == 'aborted' and self.lost() and self.now() - start + 1.0 < timeout:
                self.get_logger().warn('Nav2 puts the robot inside an obstacle; relocalising, then trying again')
                self.relocalise()
                continue
            if (status == 'aborted' and self.wedged()
                    and self.now() - start + UNSTICK_DIST / UNSTICK_SPEED + 1.0 < timeout):
                self.get_logger().warn('Nav2 gave up with an obstacle at the robot\'s edge; creeping clear, then trying again')
                self.unstick()
                continue
            if status == 'aborted' and not self.pose_ready() and self.now() - start + 1.0 < timeout:
                self.get_logger().warn('Nav2 lost the robot pose; waiting for it, then trying again')
                continue
            if not (retry and status == 'aborted' and self.now() - start + 1.0 < timeout):
                return status, status, error, attempts
            self.get_logger().warn(f'Nav2 aborted ({error or "no error code"}); trying again')
            self.wait(1.0)

    def lost(self):
        est = self.estimate()
        return est is not None and not self.home.fits(est[0], est[1], LOST_RADIUS)

    def relocalise(self):
        est = self.estimate()
        self.relocalisations += 1
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = est[0], est[1]
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(est[2] / 2), math.cos(est[2] / 2)
        cov = [0.0] * 36
        cov[0] = cov[7] = RELOC_XY_STD ** 2
        cov[35] = RELOC_YAW_STD ** 2
        msg.pose.covariance = cov
        self.initial_pose.publish(msg)
        self.wait(0.5)
        for _ in range(RELOC_UPDATES):
            if self.nomotion.wait_for_service(timeout_sec=1.0):
                self.nomotion.call_async(Empty.Request())
            self.wait(0.3)

    def laser_points(self):
        """The last scan's points as (x, y) in base_footprint, or [] without a scan."""
        s = self.scan
        if s is None:
            return []
        try:
            t = self.tf.lookup_transform('base_footprint', s.header.frame_id, Time()).transform
        except Exception:
            return []
        q = t.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return [(t.translation.x + r * math.cos(s.angle_min + i * s.angle_increment + yaw),
                 t.translation.y + r * math.sin(s.angle_min + i * s.angle_increment + yaw))
                for i, r in enumerate(s.ranges) if s.range_min < r < s.range_max]

    def wedged(self):
        limit = self.p['robot_radius'] + UNSTICK_MARGIN
        est = self.estimate()
        if est and not self.home.fits(est[0], est[1], limit):
            return True
        return any(math.hypot(x, y) <= limit for x, y in self.laser_points())

    def room_at(self, x, y):
        """Largest disc (0.025 m steps, up to the wedge limit) free on the map at (x, y)."""
        best = 0.0
        for k in range(1, int((self.p['robot_radius'] + UNSTICK_MARGIN) / 0.025) + 1):
            if not self.home.fits(x, y, k * 0.025):
                break
            best = k * 0.025
        return best

    def unstick(self):
        self.unsticks += 1
        r = self.p['robot_radius']
        points = self.laser_points()
        ahead = any(0 < x < r + UNSTICK_DIST + 0.05 and abs(y) < r for x, y in points)
        sign = 1.0
        est = self.estimate()
        if est:
            room = {d: self.room_at(est[0] + d * UNSTICK_DIST * math.cos(est[2]),
                                    est[1] + d * UNSTICK_DIST * math.sin(est[2])) for d in (1.0, -1.0)}
            if ahead:
                room[1.0] = -1.0
            sign = 1.0 if room[1.0] >= room[-1.0] else -1.0
        elif ahead:
            sign = -1.0
        # A creep that went nowhere was pushing into something the laser and the 5 cm map
        # missed (a furniture box corner beside the robot), so the next one from there backs off.
        last = self.last_creep
        if last and est and not last[3] and math.hypot(est[0] - last[1], est[1] - last[2]) < UNSTICK_DIST:
            sign = -last[0]
        cmd = Twist()
        cmd.linear.x = sign * UNSTICK_SPEED
        end = self.now() + UNSTICK_DIST / UNSTICK_SPEED
        while rclpy.ok() and self.now() < end:
            self.nudge.publish(cmd)
            self.wait(0.1)
        self.nudge.publish(Twist())
        self.wait(0.5)
        after = self.estimate()
        if est:
            moved = bool(after) and math.hypot(after[0] - est[0], after[1] - est[1]) >= UNSTICK_DIST / 2
            self.last_creep = (sign, est[0], est[1], moved)

    def turn_to(self, yaw, timeout):
        """Turn on the spot to yaw, as Nav2 estimates the heading. Returns '' or a failure reason."""
        est = self.estimate()
        if est is None:
            return 'turn_no_estimate'
        delta = wrap(yaw - est[2])
        if abs(delta) < 0.05:
            return ''
        goal = Spin.Goal()
        goal.target_yaw = float(delta)
        goal.time_allowance = Duration(sec=max(1, int(timeout)))
        future = self.spinner.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        handle = future.result()
        if not handle or not handle.accepted:
            return 'turn_rejected'
        result = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result, timeout_sec=timeout + 5.0)
        if not result.done():
            self.cancel(handle, result)
            return 'turn_timeout'
        status = STATUS.get(result.result().status, str(result.result().status))
        return '' if status == 'succeeded' else f'turn_{status}'

    # Logging -----------------------------------------------------------------------------

    def where(self):
        """Where the robot and resident are now, for the log."""
        out = {}
        if self.robot:
            out.update(robot_x=round(self.robot[0], 3), robot_y=round(self.robot[1], 3),
                       robot_room=self.home.room(*self.robot[:2]))
        if self.resident:
            rx, ry = self.resident
            out.update(resident_x=round(rx, 3), resident_y=round(ry, 3), resident_room=self.home.room(rx, ry),
                       resident_doorway=self.home.doorway(rx, ry))
            if self.robot:
                out['resident_dist_m'] = round(math.hypot(rx - self.robot[0], ry - self.robot[1]), 3)
        return out

    def log(self, row):
        self.n += 1
        row.update(run_id=self.run_id, home=self.p['home'], social=self.p['social'], seed=self.p['seed'], n=self.n)
        with open(self.csv_path, 'a', newline='') as f:
            csv.DictWriter(f, FIELDS, extrasaction='ignore').writerow(row)
        self.events.publish(String(data=json.dumps(row)))
        self.get_logger().info(f"[{row['n']}] {row['kind']} {row['target']}: {row['result']}"
                               + (f" ({row['reason']})" if row.get('reason') else '')
                               + f" after {row['duration_s']:.1f} s")

    def job(self, kind, target, x, y, yaw, interruptible=True, timeout=None, retarget=None, check=None,
            retry=False, turn=False):
        row = {'kind': kind, 'target': target, 'goal_x': round(x, 3), 'goal_y': round(y, 3),
               'goal_yaw': round(yaw, 4), 't_start': round(self.now(), 2), **self.where()}
        path0, reloc0, unstuck0 = self.odometer, self.relocalisations, self.unsticks
        timeout = timeout or self.p['task_timeout']
        outcome, status, error, attempts = self.navigate(x, y, yaw, timeout, interruptible, retarget, retry)
        turned = ''
        if outcome == 'succeeded' and turn:
            if retarget and self.resident:
                yaw = math.atan2(self.resident[1] - self.robot[1], self.resident[0] - self.robot[0])
            turned = self.turn_to(yaw, max(1.0, timeout - (self.now() - row['t_start'])))
        row.update(t_end=round(self.now(), 2), nav2_status=status, nav2_error=error, attempts=attempts,
                   path_m=round(self.odometer - path0, 3), relocalised=self.relocalisations - reloc0,
                   unstuck=self.unsticks - unstuck0)
        row['duration_s'] = round(row['t_end'] - row['t_start'], 2)
        if self.robot:
            row.update(end_x=round(self.robot[0], 3), end_y=round(self.robot[1], 3),
                       err_xy_m=round(math.hypot(self.robot[0] - x, self.robot[1] - y), 3),
                       err_yaw_rad=round(abs(wrap(self.robot[2] - yaw)), 4))
            est = self.estimate()
            if est:
                row.update(loc_err_m=round(math.hypot(est[0] - self.robot[0], est[1] - self.robot[1]), 3),
                           loc_err_yaw_rad=round(abs(wrap(est[2] - self.robot[2])), 4))
            if self.odom and self.odom_origin:
                odo = compose(self.odom_origin, self.odom)
                row.update(odom_drift_m=round(math.hypot(odo[0] - self.robot[0], odo[1] - self.robot[1]), 3),
                           odom_drift_yaw_rad=round(abs(wrap(odo[2] - self.robot[2])), 4))
        if outcome == 'succeeded':
            reason = turned or (check(row) if check else '')
            row.update(result='fail' if reason else 'success', reason=reason)
        else:
            row.update(result='interrupted' if outcome == 'interrupted' else 'fail',
                       reason='' if outcome == 'interrupted' else
                       {'aborted': 'nav2_aborted', 'canceled': 'nav2_canceled'}.get(outcome, outcome))
        self.log(row)
        return row

    # Jobs --------------------------------------------------------------------------------

    def facing(self, x, y):
        """Yaw from the robot to (x, y), so it does not spin on the spot at the goal."""
        return math.atan2(y - self.robot[1], x - self.robot[0]) if self.robot else 0.0

    def stopped_short(self, row):
        # Nav2's planner (tolerance 0.5 m) plans to the nearest free point when the goal is
        # taken, e.g. by the resident standing on it, and then reports success.
        return 'stopped_short' if row.get('err_xy_m', 0) > self.p['dock_xy_tol'] else ''

    def patrol_job(self, goal):
        return self.job('patrol', goal['room'], goal['x'], goal['y'], self.facing(goal['x'], goal['y']),
                        check=self.stopped_short)

    def room_job(self, name):
        goal = max((g for g in self.home.patrol if g['room'] == name), key=lambda g: g['clearance'])
        return self.job('room', name, goal['x'], goal['y'], self.facing(goal['x'], goal['y']),
                        check=self.stopped_short)

    def handover_spot(self):
        """A free spot approach_distance from the resident, nearest the robot, facing them."""
        if not self.resident or not self.robot:
            return None
        rx, ry = self.resident
        d, best = self.p['approach_distance'], None
        for i in range(24):
            a = 2 * math.pi * i / 24
            x, y = rx + d * math.cos(a), ry + d * math.sin(a)
            if self.home.fits(x, y, self.p['robot_radius'] + 0.05):
                dist = math.hypot(x - self.robot[0], y - self.robot[1])
                if best is None or dist < best[0]:
                    best = (dist, x, y, math.atan2(ry - y, rx - x))
        return best[1:] if best else None

    def resident_job(self):
        spot = self.handover_spot()
        if spot is None:
            row = {'kind': 'resident', 'target': 'resident', 'goal_x': '', 'goal_y': '', 'goal_yaw': '',
                   't_start': round(self.now(), 2), 't_end': round(self.now(), 2), 'duration_s': 0.0,
                   'result': 'fail', 'reason': 'no_free_spot_near_resident' if self.resident else 'resident_unknown',
                   **self.where()}
            self.log(row)
            self.wait(5.0)
            return row
        aimed_at = [self.resident]

        def retarget():
            # Follow the resident when they walk on; small moves are not worth a new plan.
            if self.resident and math.hypot(self.resident[0] - aimed_at[0][0],
                                            self.resident[1] - aimed_at[0][1]) > 0.75:
                aimed_at[0] = self.resident
                return self.handover_spot()
            return None

        def check(row):
            if not self.resident:
                return 'resident_unknown'
            rx, ry = self.resident
            x, y, yaw = self.robot
            if math.hypot(rx - x, ry - y) > self.p['approach_distance'] + 0.5:
                return 'resident_moved_away'
            if abs(wrap(math.atan2(ry - y, rx - x) - yaw)) > math.radians(30):
                return 'not_facing_resident'
            return ''
        return self.job('resident', 'resident', *spot, retarget=retarget, check=check, turn=True)

    def off_dock(self, row):
        if row['err_xy_m'] > self.p['dock_xy_tol'] or row['err_yaw_rad'] > self.p['dock_yaw_tol']:
            return 'off_dock'    # Nav2 believed it arrived; AMCL was off
        return ''

    def return_to_dock(self, kind='dock'):
        d = self.home.dock
        if kind == 'dock':
            self.n_returns += 1
        # A docking robot keeps trying until its time is up, as a real one would.
        row = self.job(kind, d.get('room', 'dock'), d['x'], d['y'], d['yaw'], interruptible=False,
                       timeout=self.p['dock_timeout'], check=self.off_dock, retry=True, turn=True)
        if kind != 'dock':
            return row
        self.wait(self.p['rest'])
        self.schedule_call()
        return row

    # Run ---------------------------------------------------------------------------------

    def write_record(self):
        out = os.path.join(os.path.expanduser(self.p['log_dir']), self.run_id)
        os.makedirs(out, exist_ok=True)
        self.csv_path = os.path.join(out, 'events.csv')
        with open(self.csv_path, 'w', newline='') as f:
            csv.DictWriter(f, FIELDS).writeheader()
        record = {'run_id': self.run_id, 'started_wall': time.strftime('%Y-%m-%dT%H:%M:%S%z'),
                  'started_sim_s': round(self.now(), 2), 'ros_distro': os.environ.get('ROS_DISTRO', ''),
                  'parameters': self.p, 'dock': self.home.dock,
                  'unreachable_rooms': self.home.ann.get('unreachable_rooms') or [],
                  'home_files_sha256': self.home.checksums()}
        with open(os.path.join(out, 'run.yaml'), 'w') as f:
            yaml.safe_dump(record, f, sort_keys=False)
        if self.p['trace_period'] > 0:
            self.trace = open(os.path.join(out, 'trace.csv'), 'w', newline='')
            self.trace_csv = csv.writer(self.trace)
            self.trace_csv.writerow(['t', 'n', 'x', 'y', 'yaw', 'est_x', 'est_y', 'est_yaw', 'loc_err_m',
                                     'loc_err_yaw_rad'])
            self.create_timer(self.p['trace_period'], self.on_trace)
        self.get_logger().info(f'Logging to {out}')

    def on_trace(self):
        est = self.estimate()
        if not (self.robot and est):
            return
        r = self.robot
        self.trace_csv.writerow([round(self.now(), 2), self.n, *(round(v, 3) for v in r), *(round(v, 3) for v in est),
                                 round(math.hypot(est[0] - r[0], est[1] - r[1]), 3),
                                 round(abs(wrap(est[2] - r[2])), 4)])
        self.trace.flush()

    def run(self):
        self.get_logger().info('Waiting for /clock, /ground_truth/odom and Nav2...')
        while rclpy.ok() and (self.now() <= 0.0 or self.robot is None):
            rclpy.spin_once(self, timeout_sec=0.1)
        self.client.wait_for_server()
        end = self.now() + 5.0
        while rclpy.ok() and self.odom is None and self.now() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
        if self.odom:
            self.odom_origin = compose(self.robot, inverse(self.odom))
        else:
            self.get_logger().warn('No /mobile_base_controller/odom: odom_drift will be empty')
        if self.p['task'] in ('resident', 'mixed'):
            end = self.now() + 10.0
            while rclpy.ok() and self.resident is None and self.now() < end:
                rclpy.spin_once(self, timeout_sec=0.1)
            if self.resident is None:
                self.get_logger().warn('No /people/odom yet: is navigation.launch.py running with world:=?')
        self.write_record()

        self.n_returns, start = 0, self.now()
        self.schedule_call()
        tour, done_once, tours_started = [], False, 0
        while rclpy.ok():
            if self.p['duration'] and self.now() - start >= self.p['duration']:
                break
            if self.p['returns'] and self.n_returns >= self.p['returns']:
                break
            if self.call_due():
                self.return_to_dock()
                done_once = False     # back to the job it was called away from
                continue
            task = self.p['task']
            if done_once and task in ('room', 'resident') and not self.p['returns']:
                break
            if task == 'patrol':
                if not tour:
                    if self.p['tours'] and tours_started >= self.p['tours']:
                        break
                    tour = self.nearest_first(self.tour_goals)
                    tours_started += 1
                self.patrol_job(tour.pop(0))
            elif task == 'room':
                if done_once:
                    self.wait(1.0)        # stay in the room until the dock call
                else:
                    self.room_job(self.p['room'])
            elif task == 'resident':
                if done_once:
                    self.wait(self.p['resident_wait'])
                self.resident_job()
            else:
                if self.rng.random() < 0.5:
                    self.resident_job()
                else:
                    self.patrol_job(self.rng.choice(self.tour_goals))
            done_once = True
        # Tight spots come after the run's last return, from the dock, so a robot that cannot
        # get back out leaves the patrol and dock results untouched.
        if (self.p['tight'] and self.home.tight and self.home.dock and self.p['task'] == 'patrol'
                and self.p['returns'] and self.n_returns >= self.p['returns']):
            for i, g in enumerate(self.home.tight):
                self.job('tight', g['room'], g['x'], g['y'], self.facing(g['x'], g['y']), interruptible=False,
                         timeout=self.p['tight_timeout'], check=self.stopped_short, retry=True)
                if self.return_to_dock('tight_return')['result'] != 'success':
                    # Every try must start from the dock, or a robot stuck on the way out of one
                    # spot would log the rest as failures from where it stands.
                    for h in self.home.tight[i + 1:]:
                        self.log({'kind': 'tight', 'target': h['room'], 'goal_x': round(h['x'], 3),
                                  'goal_y': round(h['y'], 3), 'goal_yaw': '', 't_start': round(self.now(), 2),
                                  't_end': round(self.now(), 2), 'duration_s': 0.0, 'result': 'skipped',
                                  'reason': 'not_docked', **self.where()})
                    break
        self.get_logger().info(f'Done: {self.n} events logged to {self.csv_path}')

    def nearest_first(self, goals):
        left, order = list(goals), []
        x, y = self.robot[:2]
        while left:
            g = min(left, key=lambda g: math.hypot(g['x'] - x, g['y'] - y))
            left.remove(g)
            order.append(g)
            x, y = g['x'], g['y']
        return order


def main():
    rclpy.init()
    node = TaskRunner()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
