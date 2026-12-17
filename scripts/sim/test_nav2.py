#!/usr/bin/env python3
"""End-to-end Nav2 test against the Isaac Sim room. Start the sim, bringup and navigation first.

    scripts/sim/ros.sh python3 /workspaces/scripts/sim/test_nav2.py [--obstacle]

Pass --obstacle when the sim was started with it. Sim odometry is exact, so it is the ground
truth for every check: lidar orientation, EKF, AMCL, goal accuracy and the footprint's clearance
to each box.
"""

import argparse
import math
import os
import sys
import time

from geometry_msgs.msg import PoseStamped, TwistStamped

from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

from nav_msgs.msg import Odometry

import numpy as np

import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time

from sensor_msgs.msg import LaserScan

from tf2_ros import Buffer, TransformException, TransformListener

import yaml

HALF_LENGTH, HALF_WIDTH = 0.29, 0.26  # the footprint in nav2.yaml
# name, x, y, yaw of each goal. The robot starts at the origin.
GOALS = [
    ('past the crate', 3.4, -0.2, 0.0),
    ('through the door', 5.8, 0.3, math.pi / 2),
    ('around box_c', 5.9, -3.0, math.pi),
    ('back through the door, past box_a', 2.0, 3.0, math.pi),
    ('to the west side', -2.0, -2.5, -math.pi / 2),
    ('home', 0.0, 0.0, 0.0),
]
UNREACHABLE = ('inside box_a', 3.0, 1.5, 0.0)
OVERRIDE_GOAL = 'around box_c'  # the gamepad takes over during this one
GOAL_TIMEOUT = 90.0  # s of sim time


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def footprint_points(step=0.02):
    xs = np.arange(-HALF_LENGTH, HALF_LENGTH + 1e-9, step)
    ys = np.arange(-HALF_WIDTH, HALF_WIDTH + 1e-9, step)
    edges = [np.stack([xs, np.full_like(xs, side)], 1) for side in (-HALF_WIDTH, HALF_WIDTH)]
    edges += [np.stack([np.full_like(ys, side), ys], 1) for side in (-HALF_LENGTH, HALF_LENGTH)]
    return np.concatenate(edges)


class Harness:

    def __init__(self, boxes):
        self.boxes = np.array(boxes)
        self.points = footprint_points()
        self.nav = BasicNavigator()
        self.nav.set_parameters([Parameter('use_sim_time', value=True)])
        self.truth = self.ekf = self.scan = None  # (x, y, yaw, v, w), same, LaserScan
        self.clearance = math.inf
        self.nav.create_subscription(Odometry, '/diff_drive_controller/odom', self.on_truth, 50)
        self.nav.create_subscription(Odometry, '/odometry/filtered', self.on_ekf, 50)
        self.nav.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self.nav)
        self.failures = []

    @staticmethod
    def state(msg):
        p, t = msg.pose.pose, msg.twist.twist
        return p.position.x, p.position.y, yaw_of(p.orientation), t.linear.x, t.angular.z

    def on_truth(self, msg):
        self.truth = self.state(msg)
        x, y, yaw = self.truth[:3]
        c, s = math.cos(yaw), math.sin(yaw)
        world = self.points @ np.array([[c, s], [-s, c]]) + (x, y)
        outside = np.abs(world[:, None, :] - self.boxes[None, :, :2]) - self.boxes[None, :, 2:] / 2
        distance = np.linalg.norm(np.maximum(outside, 0), axis=2).min()
        self.clearance = min(self.clearance, float(distance))

    def on_ekf(self, msg):
        self.ekf = self.state(msg)

    def on_scan(self, msg):
        self.scan = msg

    def stopped(self):
        return abs(self.truth[3]) < 0.02 and abs(self.truth[4]) < 0.05

    def check(self, name, ok, detail):
        print(f'{"PASS" if ok else "FAIL"}  {name}: {detail}', flush=True)
        if not ok:
            self.failures.append(name)

    def spin(self, seconds, each=None):
        """Spin for `seconds` of sim time, calling each() about 20 times a second."""
        clock = self.nav.get_clock()
        end = clock.now().nanoseconds + seconds * 1e9
        stuck = time.monotonic() + 10 * seconds + 30
        while clock.now().nanoseconds < end:
            if time.monotonic() > stuck:
                raise RuntimeError('sim time is not advancing')
            if each:
                each()
            rclpy.spin_once(self.nav, timeout_sec=0.02)

    def wait_for_data(self):
        deadline = time.monotonic() + 60
        clock = self.nav.get_clock()
        while None in (self.truth, self.ekf, self.scan) or clock.now().nanoseconds == 0:
            if time.monotonic() > deadline:
                raise RuntimeError('no odometry or scan: are the sim and bringup running?')
            rclpy.spin_once(self.nav, timeout_sec=0.1)

    def stamped_twist(self, linear, angular):
        msg = TwistStamped()
        msg.header.stamp = self.nav.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x, msg.twist.angular.z = float(linear), float(angular)
        return msg

    def check_scan(self):
        """Every beam against a ray cast on the room: catches a mirrored or rotated lidar."""
        self.spin(1.0)
        tf = self.tf.lookup_transform('base_link', self.scan.header.frame_id, Time()).transform
        x, y, yaw = self.truth[:3]
        c, s = math.cos(yaw), math.sin(yaw)
        origin = np.array([x + c * tf.translation.x - s * tf.translation.y,
                           y + s * tf.translation.x + c * tf.translation.y])
        ranges = np.array(self.scan.ranges)
        angles = (yaw + yaw_of(tf.rotation) + self.scan.angle_min
                  + self.scan.angle_increment * np.arange(len(ranges)))
        direction = np.stack([np.cos(angles), np.sin(angles)], 1)
        direction[np.abs(direction) < 1e-9] = 1e-9
        low = (self.boxes[:, :2] - self.boxes[:, 2:] / 2 - origin)[None] / direction[:, None]
        high = (self.boxes[:, :2] + self.boxes[:, 2:] / 2 - origin)[None] / direction[:, None]
        near = np.minimum(low, high).max(axis=2)
        far = np.maximum(low, high).min(axis=2)
        expected = np.where((near <= far) & (near > 0), near, np.inf).min(axis=1)
        valid = np.isfinite(ranges) & (ranges > self.scan.range_min) & np.isfinite(expected)
        error = np.abs(ranges[valid] - expected[valid])
        self.check('lidar matches the room', valid.mean() > 0.8 and np.median(error) < 0.05,
                   f'median error {np.median(error):.3f} m over {valid.sum()}/{len(ranges)} beams')

    def check_odometry(self):
        """Drive an L through the mux, then compare the EKF's motion with the sim's."""
        publisher = self.nav.create_publisher(TwistStamped, '/cmd_vel_nav', 10)
        self.spin(1.0)
        start_truth, start_ekf = self.truth, self.ekf
        for linear, angular, seconds in ((0.2, 0, 4), (0, 0.5, 3.2), (0.2, 0, 3)):
            self.spin(seconds, lambda: publisher.publish(self.stamped_twist(linear, angular)))
        self.spin(1.5)  # no more commands: the robot has to stop by itself
        self.check('stops when commands stop', self.stopped(),
                   f'v={self.truth[3]:.3f} m/s, w={self.truth[4]:.3f} rad/s')
        self.nav.destroy_publisher(publisher)
        moved = math.dist(start_truth[:2], self.truth[:2])
        error = math.dist((self.ekf[0] - start_ekf[0], self.ekf[1] - start_ekf[1]),
                          (self.truth[0] - start_truth[0], self.truth[1] - start_truth[1]))
        turn_error = math.degrees(abs(wrap((self.ekf[2] - start_ekf[2])
                                           - (self.truth[2] - start_truth[2]))))
        self.check('EKF follows the sim', moved > 0.5 and error < 0.05 and turn_error < 3,
                   f'moved {moved:.2f} m, EKF off by {error:.3f} m and {turn_error:.1f} deg')

    def pose(self, x, y, yaw):
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.nav.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y = x, y
        msg.pose.orientation.z, msg.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return msg

    def localization_error(self):
        try:
            tf = self.tf.lookup_transform('map', 'base_link', Time()).transform
        except TransformException:
            return math.inf, math.inf
        return (math.dist((tf.translation.x, tf.translation.y), self.truth[:2]),
                math.degrees(abs(wrap(yaw_of(tf.rotation) - self.truth[2]))))

    def override(self):
        """Hold the gamepad's topic at zero while Nav2 is driving, then let go."""
        publisher = self.nav.create_publisher(TwistStamped, '/cmd_vel_joy', 10)

        def hold():
            publisher.publish(self.stamped_twist(0.0, 0.0))

        self.spin(1.5, hold)
        self.check('gamepad overrides Nav2', self.stopped(),
                   f'v={self.truth[3]:.3f} m/s while the pad commands zero')
        self.spin(0.5, hold)
        self.nav.destroy_publisher(publisher)

    def go(self, name, x, y, yaw):
        self.clearance = math.inf
        start = self.nav.get_clock().now().nanoseconds
        overridden = name != OVERRIDE_GOAL
        worst_position = 0.0
        self.nav.goToPose(self.pose(x, y, yaw))
        while not self.nav.isTaskComplete():
            elapsed = (self.nav.get_clock().now().nanoseconds - start) / 1e9
            worst_position = max(worst_position, self.localization_error()[0])
            if not overridden and elapsed > 3 and self.truth[3] > 0.15:
                self.override()
                overridden = True
            if elapsed > GOAL_TIMEOUT:
                self.nav.cancelTask()
        result = self.nav.getResult()
        seconds = (self.nav.get_clock().now().nanoseconds - start) / 1e9
        self.spin(1.0)
        error = math.dist((x, y), self.truth[:2])
        ok = (result == TaskResult.SUCCEEDED and error < 0.20 and self.clearance > 0.02
              and abs(self.truth[3]) < 0.02 and worst_position < 0.15)
        self.check(name, ok and overridden,
                   f'{result.name} in {seconds:.0f} s, {error:.2f} m from the goal, '
                   f'closest approach {self.clearance:.2f} m, '
                   f'worst AMCL error {worst_position:.2f} m'
                   + ('' if overridden else ', override never triggered'))

    def run(self):
        self.wait_for_data()
        self.check_scan()
        self.check_odometry()
        self.nav.setInitialPose(self.pose(*self.truth[:3]))
        self.nav.waitUntilNav2Active(localizer='amcl')
        self.spin(2.0)
        publishers = self.nav.count_publishers('/cmd_vel_nav')
        subscribers = self.nav.count_subscribers('/cmd_vel_nav')
        self.check('one path to the mux', publishers == 1 and subscribers == 1,
                   f'/cmd_vel_nav has {publishers} publisher(s), {subscribers} subscriber(s)')
        for goal in GOALS:
            self.go(*goal)
        position, heading = self.localization_error()
        self.check('AMCL at the end', position < 0.08 and heading < 3,
                   f'off by {position:.3f} m and {heading:.1f} deg')
        start = self.truth
        self.nav.goToPose(self.pose(*UNREACHABLE[1:]))
        deadline = self.nav.get_clock().now().nanoseconds + GOAL_TIMEOUT * 1e9
        while not self.nav.isTaskComplete():
            if self.nav.get_clock().now().nanoseconds > deadline:
                self.nav.cancelTask()
        result = self.nav.getResult()
        self.check(f'unreachable goal ({UNREACHABLE[0]}) fails', result == TaskResult.FAILED,
                   f'{result.name}, robot moved {math.dist(start[:2], self.truth[:2]):.2f} m')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--obstacle', action='store_true', help='the sim has the unmapped crate')
    args = parser.parse_args()
    with open(os.path.join(os.path.dirname(os.path.realpath(__file__)), 'room.yaml')) as f:
        room = yaml.safe_load(f)
    boxes = list(room['boxes'].values())
    if args.obstacle:
        boxes += list(room['unmapped'].values())

    rclpy.init()
    harness = Harness(boxes)
    harness.run()
    print(f'\n{len(harness.failures)} failure(s) {harness.failures or ""}')
    rclpy.shutdown()
    sys.exit(1 if harness.failures else 0)


if __name__ == '__main__':
    main()
