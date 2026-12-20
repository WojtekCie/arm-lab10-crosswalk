import numpy as np

from crosswalk_solution.light_logic import GREEN, HIDDEN, OFF, RED, LightFilter, classify_lamps

import cv2

R, G = (100.0, 80.0), (100.0, 93.0)


def picture(lamp=None, background=(150, 170, 160), cover=None):
    img = np.full((200, 200, 3), background, np.uint8)
    cv2.rectangle(img, (90, 66), (110, 107), (21, 20, 20), -1)          # housing
    if lamp == RED:
        cv2.circle(img, (100, 80), 5, (13, 20, 255), -1)
    if lamp == GREEN:
        cv2.circle(img, (100, 93), 5, (90, 255, 25), -1)
    if cover:
        cv2.rectangle(img, (80, 50), (125, 199), cover, -1)
    return img


def test_lamps():
    assert classify_lamps(picture(RED), R, G, 5) == RED
    assert classify_lamps(picture(GREEN), R, G, 5) == GREEN
    assert classify_lamps(picture(), R, G, 5) == OFF


def test_pose_error_of_four_pixels():
    for du in (-4, 4):
        assert classify_lamps(picture(GREEN), (R[0] + du, R[1]), (G[0] + du, G[1]), 5) == GREEN


def test_green_shirt_is_not_green_light():
    assert classify_lamps(picture(RED, cover=(40, 200, 40)), R, G, 5) == HIDDEN


def test_outside_image():
    assert classify_lamps(picture(RED), (2, 2), (2, 15), 5) == HIDDEN


def feed(f, t, obs, seconds, dt=1 / 15):
    for _ in range(round(seconds / dt)):
        f.update(t, obs)
        t += dt
    return t


def test_age_counts_from_red_to_green():
    f = LightFilter()
    t = feed(f, 0.0, RED, 1.0)
    t = feed(f, t, GREEN, 2.0)
    lo, hi = f.age(t)
    assert f.state == 'GREEN' and 1.9 < lo <= 2.01 and lo < hi < lo + 0.1


def test_green_without_seen_onset_has_no_age():
    f = LightFilter()
    t = feed(f, 0.0, GREEN, 2.0)
    assert f.state == 'GREEN' and f.age(t) is None


def test_hidden_onset_widens_age():
    f = LightFilter()
    t = feed(f, 0.0, RED, 1.0)
    t = feed(f, t, HIDDEN, 3.0)
    assert f.state == 'UNKNOWN'
    t = feed(f, t, GREEN, 0.5)
    lo, hi = f.age(t)
    assert lo < 0.6 and hi > 3.4


def test_blinking_is_latched_until_red():
    f = LightFilter()
    t = feed(f, 0.0, RED, 1.0)
    t = feed(f, t, GREEN, 3.0)          # green shorter than in the plan: two dark gaps are enough
    for _ in range(2):
        t = feed(f, t, OFF, 0.5)
        t = feed(f, t, GREEN, 0.5)
    assert f.state == 'BLINKING'
    t = feed(f, t, OFF, 0.5)
    t = feed(f, t, GREEN, 0.5)
    assert f.state == 'BLINKING'
    feed(f, t, RED, 0.5)
    assert f.state == 'RED'


def test_dark_clothes_in_front_of_lamp_are_not_blinking():
    f = LightFilter()
    t = feed(f, 0.0, RED, 1.0)
    t = feed(f, t, GREEN, 1.0)
    t = feed(f, t, OFF, 0.25)
    assert f.state == 'GREEN'
    t = feed(f, t, OFF, 0.5)
    assert f.state == 'UNKNOWN'
    t = feed(f, t, GREEN, 0.3)
    assert f.state == 'GREEN' and f.age(t)[1] > 1.9


def test_blinking_at_the_end_of_green_is_immediate():
    f = LightFilter()
    t = feed(f, 0.0, RED, 1.0)
    t = feed(f, t, GREEN, 12.5)
    feed(f, t, OFF, 0.3)
    assert f.state == 'BLINKING'


def test_single_wrong_frame_is_ignored():
    f = LightFilter()
    t = feed(f, 0.0, RED, 1.0)
    f.update(t, GREEN)
    assert f.state == 'RED'
