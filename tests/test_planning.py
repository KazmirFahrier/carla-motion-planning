"""Checks for the planning and control code that need no simulator.

Run from the repository root:
    python3 -m unittest tests/test_planning.py
"""
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from behavioural_planner import BehaviouralPlanner
from controller2d import Controller2D
from velocity_planner import VelocityPlanner

A_MAX = 1.5
CRUISE = 8.33
STOP_LINE_BUFFER = 3.5
FRAME = 1.0 / 30.0


def straight_path(length, points=50):
    return [np.linspace(0.0, length, points), np.zeros(points), np.zeros(points)]


def velocity_planner():
    return VelocityPlanner(1.0, A_MAX, 2.0, STOP_LINE_BUFFER)


def speeds(profile):
    return np.array([point[2] for point in profile])


class StopProfile(unittest.TestCase):
    def test_starts_near_the_current_speed_and_ends_at_zero(self):
        # 22.5 m is shorter than a gentle stop needs, 30 m is longer.
        for length in (22.5, 30.0):
            v = speeds(velocity_planner().decelerate_profile(
                straight_path(length), CRUISE))
            self.assertGreater(v[0], 0.85 * CRUISE)
            self.assertTrue(np.all(np.diff(v) <= 1e-9))
            self.assertEqual(v[-1], 0.0)

    def test_short_profile_does_not_brake_harder_than_the_limit(self):
        path = straight_path(22.5)
        v = speeds(velocity_planner().decelerate_profile(path, CRUISE))
        braking = (v[:-1]**2 - v[1:]**2) / (2 * np.diff(path[0]))
        self.assertLessEqual(braking.max(), A_MAX + 1e-6)


class FollowProfile(unittest.TestCase):
    def follow(self, start_speed, lead_distance, lead_speed, length=14.0):
        return speeds(velocity_planner().follow_profile(
            straight_path(length), start_speed, CRUISE,
            [lead_distance, 0.0, lead_speed]))

    def test_lead_vehicle_beyond_the_end_of_the_path(self):
        self.assertEqual(len(self.follow(0.0, 14.0, 4.0, length=8.0)), 50)

    def test_speed_stays_between_start_and_lead_speed(self):
        slowing = self.follow(3.0, 13.0, 2.5)
        self.assertGreaterEqual(slowing.min(), 2.5)
        speeding_up = self.follow(2.0, 13.0, 2.5)
        self.assertLessEqual(speeding_up.max(), 2.5)

    def test_lead_vehicle_counts_while_stopping_for_a_line(self):
        path = straight_path(22.5)
        ego_state = [0.0, 0.0, 0.0, CRUISE]
        lead_car_state = [10.0, 0.0, 0.0]
        alone = speeds(velocity_planner().compute_velocity_profile(
            path, 0.0, ego_state, CRUISE, True, lead_car_state, False))
        behind = speeds(velocity_planner().compute_velocity_profile(
            path, 0.0, ego_state, CRUISE, True, lead_car_state, True))
        at_lead = np.argmin(abs(path[0] - 10.0))
        self.assertGreater(alone[at_lead + 1], 0.0)
        self.assertEqual(behind[at_lead + 1], 0.0)
        self.assertTrue(np.all(behind <= alone + 1e-9))

    def test_faster_lead_vehicle_does_not_change_the_stop(self):
        path = straight_path(22.5)
        ego_state = [0.0, 0.0, 0.0, 4.0]
        lead_car_state = [30.0, 0.0, 6.0]
        profiles = [speeds(velocity_planner().compute_velocity_profile(
            path, 0.0, ego_state, 4.0, True, lead_car_state, follow))
            for follow in (False, True)]
        np.testing.assert_allclose(profiles[0], profiles[1])


class StopLine(unittest.TestCase):
    def crosses(self, fence):
        planner = BehaviouralPlanner(8.0, [fence], 35.0)
        waypoints = [[0.0, 0.0, 5.0], [3.0, 0.0, 5.0], [6.0, 0.0, 5.0]]
        return planner.check_for_stop_signs(waypoints, 0, 2)

    def test_goal_moves_to_the_waypoint_before_the_line(self):
        self.assertEqual(self.crosses([4.0, -2.0, 4.0, 2.0]), (1, True))

    def test_line_beside_the_road_is_ignored(self):
        self.assertEqual(self.crosses([4.0, 1.0, 4.0, 5.0]), (2, False))


class Controller(unittest.TestCase):
    def drive(self, plan, speed, seconds, throttle_gain=6.0, brake_gain=8.0,
              drag=2.0):
        """Drives a point mass along a straight line. The plan changes on every
        second frame, as it does in module_7.py."""
        waypoints = [[0.1 * i, 0.0, 0.0] for i in range(5)]
        controller = Controller2D(waypoints)
        log = []
        for frame in range(int(seconds / FRAME)):
            t = frame * FRAME
            if frame % 2 == 0:
                target = plan(t)
                controller.update_waypoints(
                    [[0.1 * i, 0.0, target] for i in range(200)])
            controller.update_values(0.0, 0.0, 0.0, speed, t, frame)
            controller.update_controls()
            throttle, steer, brake = controller.get_commands()
            log.append([speed, throttle, steer, brake])
            speed += FRAME * (throttle_gain * throttle - brake_gain * brake -
                              (drag if speed > 0 else 0.0))
            speed = max(0.0, speed)
        return np.array(log)

    def test_brakes_when_the_car_is_too_fast(self):
        log = self.drive(lambda t: 2.0, 8.0, 0.5)
        self.assertGreater(log[1:, 3].min(), 0.0)
        self.assertEqual(log[:, 1].max(), 0.0)

    def test_pedals_do_not_alternate_on_a_steady_slowdown(self):
        for throttle_gain, brake_gain, drag in ((6, 8, 2.0), (6, 8, 0.3),
                                                (3, 4, 1.0), (10, 12, 0.5)):
            log = self.drive(lambda t: max(0.0, CRUISE - A_MAX * t), CRUISE,
                             7.0, throttle_gain, brake_gain, drag)
            pedal = np.sign(log[:, 1] - log[:, 3])
            swaps = np.sum(pedal[1:] * pedal[:-1] < 0)
            self.assertLessEqual(swaps, 2)
            self.assertLess(log[-1, 0], 0.05)

    def test_steering_is_defined_at_standstill(self):
        waypoints = [[0.1 * i, 0.05, 0.0] for i in range(200)]
        controller = Controller2D(waypoints)
        for frame in range(3):
            controller.update_values(0.0, 0.0, 0.0, 0.0, frame * FRAME, frame)
            controller.update_controls()
        steer = controller.get_commands()[1]
        self.assertTrue(np.isfinite(steer))
        self.assertLess(abs(steer), 0.6)


if __name__ == '__main__':
    unittest.main()
