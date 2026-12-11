"""CF14 leads followers at their measured offsets on either side."""

from dataclasses import dataclass
import math
import time

import numpy as np

from cf14_stock_flip import FlipTarget, MIN_PAIR_SEPARATION, checked_vicon_yaw, closest_horizontal_pair, run_stock_flips


LEADER_BODY = 'cf14'
PREP_SEPARATION = 0.60
TAKEOFF_HEADING_TOLERANCE = math.radians(12)
SPACING_PATH_TOLERANCE = 0.12
NORMAL_TRACKING_AGE = 0.20
MAX_NORMAL_TRACKING_GAP = 1.0
ESTIMATOR_SAMPLE_AGE = 0.25
MAX_ESTIMATED_DISPLACEMENT = 0.25


@dataclass(frozen=True)
class FollowerSlot:
    uri: str
    side: int
    clock: int


@dataclass
class SpacingMove:
    name: str
    start: np.ndarray
    goal: np.ndarray
    arrival: float


FOLLOWER_SLOTS = {
    'cf2': FollowerSlot('radio://0/80/2M/E7E7E7E709', 1, 12),
    'cf13': FollowerSlot('radio://0/80/2M/E7E7E7E713', -1, 6),
}


class Formation:
    def __init__(self, followers, tracks, stock_flips, flight_log=None, *, estimates=None):
        self.followers = followers
        self.tracks = tracks
        self.stock_flips = stock_flips
        self.flight_log = flight_log
        self.estimates = estimates
        self.names = (LEADER_BODY, *followers)
        leader_track = tracks[LEADER_BODY]
        self.group_positions = leader_track.group_positions
        self.homes = dict(zip(self.names, map(np.array, self.group_positions(0.2)), strict=True))
        self.yaw = leader_track.yaw()
        self.forward = np.array([math.cos(self.yaw), math.sin(self.yaw), 0.0])
        self.left = np.array([-self.forward[1], self.forward[0], 0.0])
        leader_home = self.homes[LEADER_BODY]
        self.launch_offsets = {}
        for name in followers:
            slot = FOLLOWER_SLOTS[name]
            offset = self.homes[name] - leader_home
            if abs(offset[2]) > 0.25:
                raise RuntimeError(f'Place {name.upper()} and CF14 on launch pads at the same level.')
            offset[2] = 0.0
            side_distance = float(offset @ self.left)
            forward_distance = float(offset @ self.forward)
            if slot.side * side_distance < 0:
                observed = sorted(self.names, key=lambda body: self.homes[body] @ self.left)
                expected = sorted(self.names, key=lambda body: 0 if body == LEADER_BODY else FOLLOWER_SLOTS[body].side)
                raise RuntimeError(
                    f'Vicon pad order from 6 to 12 o’clock is {" → ".join(body.upper() for body in observed)}. '
                    f'Expected {" → ".join(body.upper() for body in expected)}. '
                    'Check the aircraft positions and Vicon rigid-body names.'
                )
            if slot.side * side_distance < 0.35 or abs(forward_distance) > 0.25:
                raise RuntimeError(
                    f'{name.upper()} is {side_distance:+.2f} m to the left and {forward_distance:+.2f} m forward of CF14. '
                    f'Place {name.upper()} directly on the {slot.clock} o’clock side, at least 0.35 m away.'
                )
            self.launch_offsets[name] = offset
        self.offsets = self.launch_offsets.copy()
        self.ready_at = 0.0
        self.spacing_goals = {}
        self.spacing_move = None
        self.spacing_holds = {}
        self.tracking_hold_since = None
        self.tracking_recovered_since = None
        self.label = ', '.join(name.upper() for name in self.names)
        spacing = ', '.join(f'{name.upper()} {np.linalg.norm(offset):.2f} m'
                            for name, offset in self.launch_offsets.items())
        print(f'Formation captured. Launch distances from CF14 are {spacing}.', flush=True)

    def check_links(self):
        for name, follower in self.followers.items():
            if not follower.is_link_open():
                raise RuntimeError(f'Radio link to {name.upper()} was lost.')

    def arm(self):
        self.check_links()
        for follower in self.followers.values():
            follower.cf.platform.send_arming_request(True)

    def launch_position(self):
        self.check_links()
        positions = self.group_positions(0.2)
        for name, position in zip(self.names, positions, strict=True):
            if math.dist(position, self.homes[name]) > 0.08:
                raise RuntimeError(f'{name.upper()} moved after its pad position was captured. Restart on the pads.')
        return positions[0]

    def takeoff(self, altitude, duration):
        self.check_links()
        for name, follower in self.followers.items():
            target = (*self.homes[name][:2], altitude)
            if self.flight_log is not None:
                self.flight_log.record('waypoint', name, target, math.degrees(self.yaw), f'{duration:.2f} s')
            follower.cf.high_level_commander.go_to(*target, self.yaw, duration)
        print(f'Followers will match CF14’s launch heading of {math.degrees(self.yaw):.1f}° during takeoff.', flush=True)

    def takeoff_heading_errors(self):
        now = time.monotonic()
        errors = {}
        for name in self.names:
            track = self.tracks[name]
            measured = track.yaw()
            estimate = self.estimates.get(name) if self.estimates is not None else None
            if estimate is not None and now - estimate[0] <= ESTIMATOR_SAMPLE_AGE and estimate[2] is not None:
                estimated = estimate[2]
                offset = track.heading_offset() if track.heading_offset is not None else None
                measured = checked_vicon_yaw(measured, estimated, offset)
                errors[name] = max((math.remainder(heading - self.yaw, math.tau)
                                    for heading in (measured, estimated)), key=abs)
            else:
                errors[name] = math.remainder(measured - self.yaw, math.tau)
        return errors

    def tracking_hold_positions(self, now):
        if self.tracking_hold_since is None:
            self.tracking_hold_since = now
            self.report_tracking('Vicon formation tracking interrupted. Holding the current waypoints.')
        self.tracking_recovered_since = None
        if now - self.tracking_hold_since > MAX_NORMAL_TRACKING_GAP:
            raise RuntimeError('Vicon formation tracking did not recover while holding. Landing the formation.')

        recent = self.tracks[LEADER_BODY].recent_positions(MAX_NORMAL_TRACKING_GAP)
        positions = []
        for name, (stamp, position) in zip(self.names, recent, strict=True):
            if now - stamp > NORMAL_TRACKING_AGE:
                estimate = self.estimates.get(name)
                if estimate is None or now - estimate[0] > ESTIMATOR_SAMPLE_AGE:
                    raise RuntimeError(f'{name.upper()} has no fresh onboard estimate during the Vicon gap.')
                if math.dist(position, estimate[1]) > MAX_ESTIMATED_DISPLACEMENT:
                    raise RuntimeError(f'{name.upper()} moved too far from its last valid Vicon pose while holding.')
                position = estimate[1]
            positions.append(np.asarray(position))
        return tuple(positions)

    def report_tracking(self, message):
        print(message, flush=True)
        if self.flight_log is not None:
            self.flight_log.event(message)

    def monitor_spacing(self, *, allow_tracking_hold=False):
        self.check_links()
        now = time.monotonic()
        max_age = 0.12 if self.spacing_goals or self.tracking_hold_since is not None else NORMAL_TRACKING_AGE
        try:
            positions = tuple(map(np.array, self.group_positions(max_age)))
        except RuntimeError:
            if (not allow_tracking_hold or self.estimates is None
                    or self.tracks[LEADER_BODY].recent_positions is None):
                raise
            positions = self.tracking_hold_positions(now)
        else:
            if self.tracking_hold_since is not None and self.tracking_recovered_since is None:
                self.tracking_recovered_since = now
        spacing, first, second = closest_horizontal_pair(positions)
        if spacing < 0.28:
            if self.flight_log is not None:
                for name, point in zip(self.names, positions, strict=True):
                    self.flight_log.record('spacing_abort', name, point)
            raise RuntimeError(f'{self.names[first].upper()} and {self.names[second].upper()} closed to '
                               f'{spacing:.2f} m horizontally. Landing the formation.')
        if self.tracking_hold_since is not None:
            if self.tracking_recovered_since is None or now - self.tracking_recovered_since < NORMAL_TRACKING_AGE:
                return None
            self.tracking_hold_since = self.tracking_recovered_since = None
            self.report_tracking('Vicon formation tracking restored. Flight controls ready.')
        return positions

    def takeoff_held(self, positions, altitude):
        for name, position in zip(self.names, positions, strict=True):
            drift = np.linalg.norm((position - self.homes[name])[:2])
            if drift > 0.18:
                raise RuntimeError(f'{name.upper()} drifted {drift:.2f} m from its pad during takeoff. Landing the formation.')
        held = all(math.dist(position[:2], self.homes[name][:2]) < 0.10 and abs(position[2] - altitude) < 0.10
                   for name, position in zip(self.names, positions, strict=True))
        return held and all(abs(error) <= TAKEOFF_HEADING_TOLERANCE for error in self.takeoff_heading_errors().values())

    def move(self, leader_target, duration):
        for name, follower in self.followers.items():
            target = np.array(leader_target) + self.offsets[name]
            if self.flight_log is not None:
                self.flight_log.record('waypoint', name, target, math.degrees(self.yaw), f'{duration:.2f} s')
            follower.cf.high_level_commander.go_to(*map(float, target), self.yaw, duration)
        self.ready_at = time.monotonic() + duration + 0.1

    def home(self):
        changed = any(not np.allclose(self.offsets[name], offset) for name, offset in self.launch_offsets.items())
        self.offsets = self.launch_offsets.copy()
        return changed

    def prepare_flip(self, leader_target):
        leader_target = np.asarray(leader_target)
        positions = dict(zip(self.names, map(np.array, self.group_positions(0.12)), strict=True))
        if math.dist(positions[LEADER_BODY], leader_target) > 0.10:
            print('Wait for CF14 to settle before preparing flip spacing.', flush=True)
            return False
        for name, offset in self.offsets.items():
            if math.dist(positions[name], leader_target + offset) > 0.10:
                print(f'Wait for {name.upper()} to settle before preparing flip spacing.', flush=True)
                return False

        goals = {}
        leader = positions[LEADER_BODY]
        for name, offset in self.offsets.items():
            slot = FOLLOWER_SLOTS[name]
            side_distance = slot.side * ((positions[name] - leader) @ self.left)
            if side_distance < MIN_PAIR_SEPARATION:
                wider_offset = (offset @ self.forward) * self.forward + slot.side * PREP_SEPARATION * self.left
                goals[name] = (leader_target + wider_offset, wider_offset)
        if goals:
            self.spacing_goals = goals
            self.spacing_holds = positions
            self.advance_flip_spacing(tuple(positions.values()))
            return False

        return True

    def advance_flip_spacing(self, positions):
        now = time.monotonic()
        positions = dict(zip(self.names, positions, strict=True))
        move = self.spacing_move
        for name, point in self.spacing_holds.items():
            if move is not None and name == move.name:
                continue
            if math.dist(positions[name], point) > SPACING_PATH_TOLERANCE:
                raise RuntimeError(f'{name.upper()} drifted from its hover during flip spacing. Landing the formation.')
        if move is not None:
            position = positions[move.name]
            path = move.goal - move.start
            fraction = np.clip((position - move.start) @ path / (path @ path), 0.0, 1.0)
            deviation = math.dist(position, move.start + fraction * path)
            if deviation > SPACING_PATH_TOLERANCE:
                raise RuntimeError(f'{move.name.upper()} left its outward path by {deviation:.2f} m. Landing the formation.')
            if now < move.arrival:
                return
            side_distance = FOLLOWER_SLOTS[move.name].side * ((position - positions[LEADER_BODY]) @ self.left)
            if math.dist(position, move.goal) > 0.08 or side_distance < MIN_PAIR_SEPARATION:
                if now >= move.arrival + 1.0:
                    raise RuntimeError(f'{move.name.upper()} did not reach its flip spacing. Landing the formation.')
                return
            _, self.offsets[move.name] = self.spacing_goals.pop(move.name)
            self.spacing_holds[move.name] = position
            self.spacing_move = None

        for name, (goal, wider_offset) in tuple(self.spacing_goals.items()):
            start = positions[name]
            slot = FOLLOWER_SLOTS[name]
            leader = positions[LEADER_BODY]
            if slot.side * ((start - leader) @ self.left) >= MIN_PAIR_SEPARATION:
                self.spacing_goals.pop(name)
                continue
            # CF14 may have drifted slightly while the previous follower was moving.
            correction = ((leader - goal) @ self.left + slot.side * PREP_SEPARATION) * self.left
            goal = goal + correction
            self.spacing_goals[name] = (goal, wider_offset + correction)
            duration = max(3.0, 6.0 * math.dist(start, goal))
            if self.flight_log is not None:
                self.flight_log.record('flip_spacing', name, goal, math.degrees(self.yaw), f'{duration:.2f} s')
            self.followers[name].cf.high_level_commander.go_to(*map(float, goal), self.yaw, duration)
            self.spacing_move = SpacingMove(name, start, goal, time.monotonic() + duration + 0.25)
            print(f'{name.upper()} is widening toward {FOLLOWER_SLOTS[name].clock} o’clock over {duration:.1f} s. '
                  'The other aircraft are holding position.', flush=True)
            return
        self.spacing_holds.clear()
        print('Flip spacing is ready. Tap p once the formation is steady.', flush=True)

    def run_flip(self, leader_stock, terminal, leader_ground, target):
        target = np.asarray(target)
        lead_track = self.tracks[LEADER_BODY]
        plans = [FlipTarget(leader_stock, lead_track, leader_ground, target,
                            heading_offset=lead_track.heading_offset)]
        for name in self.followers:
            track = self.tracks[name]
            plans.append(FlipTarget(self.stock_flips[name], track, self.homes[name][2],
                                    target + self.offsets[name], name.upper(), track.heading_offset))
        return run_stock_flips(plans, terminal, self.group_positions,
                               recent_positions=lead_track.recent_positions,
                               recovery_positions=self.onboard_positions if self.estimates is not None else None,
                               flight_log=self.flight_log)

    def onboard_positions(self):
        now = time.monotonic()
        positions = []
        for name in self.names:
            estimate = self.estimates.get(name)
            if estimate is None or now - estimate[0] > ESTIMATOR_SAMPLE_AGE:
                raise RuntimeError(f'{name.upper()} has no fresh onboard position estimate.')
            positions.append(estimate[1])
        return tuple(positions)

    def land(self, duration):
        for name, follower in self.followers.items():
            if follower.is_link_open():
                try:
                    follower.cf.commander.send_notify_setpoint_stop()
                    follower.cf.high_level_commander.land(self.homes[name][2], duration, yaw=None)
                except Exception as exc:
                    print(f'Could not deliver the landing command to {name.upper()}. {exc}', flush=True)

    def cut_followers(self):
        for name, follower in self.followers.items():
            if follower.is_link_open():
                try:
                    follower.cf.loc.send_emergency_stop()
                    print(f'Emergency motor stop requested for {name.upper()}.', flush=True)
                except Exception as exc:
                    print(f'Could not deliver the motor stop to {name.upper()}. {exc}', flush=True)

    def has_open_link(self):
        return any(follower.is_link_open() for follower in self.followers.values())

    def stop(self):
        for name, follower in self.followers.items():
            if follower.is_link_open():
                try:
                    follower.cf.high_level_commander.stop()
                    follower.cf.platform.send_arming_request(False)
                except Exception as exc:
                    print(f'Could not stop and disarm {name.upper()}. {exc}', flush=True)
