"""CF2 follows CF14 on the side defined by their Vicon launch positions."""

import math
import time

import numpy as np

from cf14_stock_flip import FlipTarget, MIN_PAIR_SEPARATION, run_stock_flips


CF2_URI = 'radio://0/80/2M/E7E7E7E709'
CF2_BODY = 'cf2'
PAIR_PREP_SEPARATION = 1.0


class Formation:
    def __init__(self, leader_position, follower, follower_position, stock_flip=None):
        self.leader_position = leader_position
        self.follower = follower
        self.follower_position = follower_position
        self.stock_flip = stock_flip
        leader = np.array(leader_position(0.2))
        follower_home = np.array(follower_position(0.2))
        self.ground_z = follower_home[2]
        self.yaw = leader_position.yaw()
        self.forward = np.array([math.cos(self.yaw), math.sin(self.yaw), 0.0])
        self.left = np.array([-self.forward[1], self.forward[0], 0.0])
        offset = follower_home - leader
        offset[2] = 0.0
        if abs(math.remainder(follower_position.yaw() - self.yaw, math.tau)) > math.radians(15):
            raise RuntimeError('Point CF2 and CF14 in the same direction before takeoff.')
        if abs(self.ground_z - leader[2]) > 0.25:
            raise RuntimeError('Place both Crazyflies on launch pads at the same level.')
        if offset @ self.left < 0.35 or abs(offset @ self.forward) > 0.25:
            raise RuntimeError('Place CF2 at 12 o’clock, to the left of CF14’s nose and at least 0.35 m away.')
        self.launch_offset = offset
        self.offset = offset.copy()
        self.requested_offset = offset.copy()
        self.last_follow = None
        print(f'CF2 formation captured. Launch separation {np.linalg.norm(offset):.2f} m.', flush=True)

    def arm(self):
        self.check_link()
        self.follower.cf.platform.send_arming_request(True)

    def check_link(self):
        if not self.follower.is_link_open():
            raise RuntimeError('Radio link to CF2 was lost.')

    def takeoff(self, altitude, duration):
        self.check_link()
        self.follower_position(0.2)
        self.follower.cf.high_level_commander.takeoff(altitude, duration, yaw=self.yaw)

    def follow(self, leader):
        self.check_link()
        follower = np.array(self.follower_position(0.2))
        leader = np.array(leader)
        if self.last_follow is None and (follower[2] - self.ground_z < 0.20 or abs(follower[2] - leader[2]) > 0.25):
            raise RuntimeError('CF2 did not reach the formation takeoff height.')
        if np.linalg.norm((follower - leader)[:2]) < 0.28:
            raise RuntimeError('CF2 and CF14 are too close. Landing the formation.')
        now = time.monotonic()
        dt = 0.10 if self.last_follow is None else min(0.15, now - self.last_follow)
        self.last_follow = now
        delta = self.requested_offset - self.offset
        distance = np.linalg.norm(delta)
        if distance > 0.0:
            self.offset += delta * min(1.0, 0.28 * dt / distance)
        target = leader + self.offset
        self.follower.cf.commander.send_position_setpoint(*map(float, target), math.degrees(self.yaw))

    def home(self):
        self.requested_offset = self.launch_offset.copy()

    def prepare_flip(self):
        if self.requested_offset @ self.left < PAIR_PREP_SEPARATION - 1e-6:
            self.requested_offset = self.left * PAIR_PREP_SEPARATION
            print(f'CF2 is widening to {PAIR_PREP_SEPARATION:.2f} m on the 12 o’clock side. Tap p once steady.',
                  flush=True)
            return False
        delta = np.array(self.follower_position(0.12)) - np.array(self.leader_position(0.12))
        if np.linalg.norm(self.requested_offset - self.offset) > 0.04 or delta @ self.left < MIN_PAIR_SEPARATION:
            print('Wait for both Crazyflies to settle at the flip spacing before pressing p.', flush=True)
            return False
        return True

    def run_flip(self, leader_stock, terminal, leader_ground, target):
        follower_target = np.array(target) + self.offset
        # The hover check runs with both onboard position controllers holding their last targets.
        self.follower.cf.commander.send_notify_setpoint_stop()
        self.follower.cf.high_level_commander.go_to(*map(float, follower_target), self.yaw, 0.8)
        plans = (
            FlipTarget(leader_stock, self.leader_position, leader_ground, np.array(target)),
            FlipTarget(self.stock_flip, self.follower_position, self.ground_z, follower_target),
        )
        return run_stock_flips(plans, terminal)

    def land(self, duration):
        if self.follower.is_link_open():
            self.follower.cf.commander.send_notify_setpoint_stop()
            self.follower.cf.high_level_commander.land(self.ground_z, duration, yaw=None)

    def cut_follower(self):
        if self.follower.is_link_open():
            try:
                self.follower.cf.loc.send_emergency_stop()
            except Exception as exc:
                print(f'Could not deliver the motor stop to CF2. {exc}', flush=True)

    def stop(self):
        if self.follower.is_link_open():
            self.follower.cf.high_level_commander.stop()
            self.follower.cf.platform.send_arming_request(False)
