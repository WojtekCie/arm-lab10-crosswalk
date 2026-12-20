from types import SimpleNamespace

import numpy as np

from crosswalk_solution import crossing_policy as cp
from crosswalk_solution import pedestrian_avoidance as avoid

P = cp.Params()
FREE = (99.0, 99.0)


def car(lane, front, speed, accel=0.0, hits=10):
    return SimpleNamespace(lane=lane, front=front, rear=front - 4.5, speed=speed,
                           speed_std=0.2, accel=accel, hits=hits)


def threats(*cars, y=-3.9):
    return cp.car_threats(cars, 1.0, y, 0.1, P)


def test_enters_on_fresh_green_only():
    assert cp.may_enter(-3.9, 0.0, 'GREEN', (1.0, 1.1), [], FREE, P)
    assert not cp.may_enter(-3.9, 0.0, 'GREEN', None, [], FREE, P)
    assert not cp.may_enter(-3.9, 0.0, 'GREEN', (10.5, 11.0), [], FREE, P)
    for light in ('RED', 'BLINKING', 'UNKNOWN'):
        assert not cp.may_enter(-3.9, 0.0, light, (1.0, 1.1), [], FREE, P)


def test_waits_for_runner_in_near_lane():
    assert not cp.may_enter(-3.9, 0.0, 'GREEN', (1.0, 1.1), threats(car(0, -18, 13)), FREE, P)


def test_uses_refuge_when_far_lane_is_dangerous():
    th = threats(car(1, -28, 12), y=-1.2)
    assert cp.decide(-1.2, 1.5, th, FREE, P)[0] == cp.REFUGE


def test_retreats_when_runner_is_close_and_robot_has_just_entered():
    th = threats(car(0, -17, 13), y=-3.3)
    assert cp.decide(-3.3, 0.5, th, FREE, P)[0] == cp.BACK


def test_finishes_lane_instead_of_stopping_in_it():
    th = threats(car(0, -24, 13), y=-1.0)
    assert cp.decide(-1.0, 1.6, th, FREE, P)[0] in (cp.GO, cp.REFUGE)


def test_braking_and_standing_cars_are_not_threats():
    assert not threats(car(0, -5.3, 0.1))
    assert not threats(car(0, -25, 9.0, accel=-2.2), y=-2.0)
    assert threats(car(0, -25, 9.0, accel=0.0))
    assert threats(car(0, -12, 13.0, accel=-3.0), y=-2.0)      # too late to stop gently


def test_stays_in_refuge_until_braking_car_really_stops():
    # from a real run: a red-light runner slowed down for a pedestrian and sped up again
    th = threats(car(1, -13.0, 6.5, accel=-2.5), y=0.0)
    assert cp.decide(0.0, 0.0, th, FREE, P)[0] == cp.REFUGE
    th = threats(car(1, -5.4, 0.6, accel=-0.5), y=0.0)
    assert cp.decide(0.0, 0.0, th, FREE, P)[0] == cp.GO


def test_stays_in_refuge_when_car_stands_at_the_crosswalk():
    # from a real run: a car stood right at the crossing for a pedestrian and started together with the robot
    th = threats(car(1, -2.0, 0.0), y=0.0)
    assert cp.decide(0.0, 0.0, th, FREE, P)[0] == cp.REFUGE


def test_hidden_lane_blocks_entry():
    assert not cp.may_enter(-3.9, 0.0, 'GREEN', (1.0, 1.1), [], (8.0, 99.0), P)


def test_cars_get_green_soon():
    th = cp.cars_start_threats((18.3, 18.5), P)
    assert cp.decide(0.0, 0.0, th, FREE, P)[0] == cp.REFUGE
    assert cp.decide(0.0, 0.0, cp.cars_start_threats((8.0, 8.2), P), FREE, P)[0] == cp.GO


def test_stops_before_person_ahead_and_moves_aside():
    v, _ = avoid.crossing_motion(1.0, -3.0, 1.0, 1.6, np.array([[1.0, -2.0, 0.0, 0.0]]))
    assert v < 1.0
    v, lane = avoid.crossing_motion(1.0, -3.0, 1.0, 1.6, np.array([[1.65, 0.0, 0.0, -1.0]]))
    assert v > 0.7 and lane < 1.0


def test_free_path_is_full_speed():
    none = np.zeros((0, 4))
    assert avoid.crossing_motion(1.0, -3.0, 1.0, 1.6, none) == (1.6, 1.0)


def drive(people, pose=(0.9, -3.9, 1.57), steps=600):
    """Return from the curb to the waiting spot in an ideal world; returns the pose and the smallest gap to people."""
    x, y, yaw = pose
    closest, spot = 9.0, None
    for _ in range(steps):
        spot = avoid.wait_spot((x, y, yaw), people, 0.0, -5.0, spot)
        v, w = avoid.sidewalk_motion((x, y, yaw), spot, people, -1)
        x, y, yaw = x + v * np.cos(yaw) / 30, y + v * np.sin(yaw) / 30, yaw + w / 30
        assert y < -3.8
        if len(people):
            closest = min(closest, float(avoid.clearance(
                np.array([x]), np.array([y]), np.array([yaw]), people, np.zeros(1)).min()))
        if np.hypot(x - spot[0], y - spot[1]) < 0.15:
            break
    return x, y, closest


def test_return_to_queue_stays_off_road():
    x, y, _ = drive(np.zeros((0, 4)))
    assert np.hypot(x, y + 5.0) < 0.2


def test_approach_keeps_distance_from_standing_people():
    for people in ([[0.0, -5.0]], [[0.4, -4.65]], [[0.4, -5.35], [-0.4, -5.35]],
                   [[0.0, -5.0], [0.65, -5.0], [1.7, -4.65]]):
        people = np.array([p + [0.0, 0.0] for p in people])
        assert drive(people)[2] > 0.35


def test_turning_does_not_sweep_corner_into_person():
    person = np.array([[0.33, -3.95, 0.0, 0.0]])
    assert avoid.turn_in_place((0.3, -4.45, 0.0), np.pi / 2, person) == 0.0
    assert avoid.turn_in_place((0.3, -5.4, 0.0), np.pi / 2, person) > 0.0


def test_refuge_lock_expires_when_cars_get_red():
    assert cp.cars_start_threats((60.0, 60.2), P) == []


def test_waits_for_people_passing_by():
    pose = (0.1, -4.7, 1.57)
    assert avoid.someone_passing(pose, np.array([[1.7, -4.2, -1.2, 0.0]]))
    assert not avoid.someone_passing(pose, np.array([[1.7, -4.2, 1.2, 0.0]]))
    assert not avoid.someone_passing(pose, np.array([[0.9, -3.9, 0.0, 0.0]]))


def test_lets_people_walk_across_before_starting():
    pose = (0.0, -5.0, 1.57)
    assert avoid.someone_crossing_path(pose, np.array([[1.3, -4.3, -1.1, 0.3]]))
    assert not avoid.someone_crossing_path(pose, np.array([[1.0, -4.0, 0.0, 1.3]]))
    assert not avoid.someone_crossing_path(pose, np.array([[1.3, -4.3, 1.1, 0.0]]))


def test_returns_to_own_lane_when_path_is_free():
    v, lane = avoid.crossing_motion(0.0, -3.0, 0.0, 1.6, np.zeros((0, 4)))
    assert v == 1.6 and lane > 0.2
