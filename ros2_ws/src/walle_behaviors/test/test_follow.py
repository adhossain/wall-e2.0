import cv2
import numpy as np

from walle_behaviors.follow import Follower, FollowParams, follow_command

P = FollowParams()


def test_holds_still_inside_deadzone():
    assert follow_command(0.05, 0.0, P)[0] == 0.0
    assert follow_command(-0.1, 0.0, P)[0] == 0.0


def test_drives_toward_a_target_that_moved_away():
    speed, steer = follow_command(0.5, 0.0, P)
    assert 0 < speed <= P.max_speed
    assert steer == 0.0


def test_speed_is_capped():
    assert follow_command(5.0, 0.0, P)[0] == P.max_speed
    assert follow_command(-5.0, 0.0, P)[0] == -P.reverse_max


def test_no_reverse_when_disabled():
    p = FollowParams(reverse=False)
    assert follow_command(-0.8, 0.0, p)[0] == 0.0


def test_steers_toward_bearing_and_saturates():
    _, steer = follow_command(0.5, 10.0, P)
    assert 0 < steer < 1
    assert follow_command(0.5, 90.0, P)[1] == 1.0
    assert follow_command(0.5, -90.0, P)[1] == -1.0


def test_reversing_uses_opposite_lock():
    speed, steer = follow_command(-0.8, 20.0, P)
    assert speed < 0 and steer < 0


def _scene(shift: int):
    frame = np.full((480, 640, 3), 90, np.uint8)
    cv2.rectangle(frame, (0, 300), (640, 480), (60, 120, 60), -1)
    x = 260 + shift
    cv2.rectangle(frame, (x, 180), (x + 80, 300), (30, 30, 220), -1)
    cv2.circle(frame, (x + 40, 240), 18, (240, 220, 20), -1)
    return frame


def test_object_tracking_follows_a_moving_target():
    follower = Follower(P)
    follower.select(300 / 640, 240 / 480)
    t = 0.0
    for shift in range(0, 60, 4):
        follower.update(_scene(shift), t, lambda: None)
        t += 0.05
    assert follower.kind == "object"
    assert follower.locked
    cx = follower.box[0] + follower.box[2] / 2
    assert abs(cx - (300 + 56)) < 25
    assert follower.bearing(640, 0.0) < 0          # right of centre


def _blank():
    frame = np.full((480, 640, 3), 90, np.uint8)
    cv2.rectangle(frame, (0, 300), (640, 480), (60, 120, 60), -1)
    return frame


def test_brief_disappearance_keeps_the_lock():
    follower = Follower(P)
    follower.select(300 / 640, 240 / 480)
    t = 0.0
    for frame in [_scene(0), _scene(2), _blank(), _blank(), _scene(4), _scene(6), _scene(8)]:
        follower.update(frame, t, lambda: None)
        t += 0.08
    assert follower.locked and not follower.coasting


def test_long_disappearance_is_lost():
    follower = Follower(P)
    follower.select(300 / 640, 240 / 480)
    follower.update(_scene(0), 0.0, lambda: None)
    t = 0.1
    while t < 1.6:
        follower.update(_blank(), t, lambda: None)
        t += 0.08
    assert not follower.locked


def _scene_at(x: int, scale: float = 1.0):
    frame = np.full((480, 640, 3), 90, np.uint8)
    cv2.rectangle(frame, (0, 300), (640, 480), (60, 120, 60), -1)
    w, h = int(80 * scale), int(120 * scale)
    y = 300 - h
    cv2.rectangle(frame, (x, y), (x + w, y + h), (30, 30, 220), -1)
    cv2.circle(frame, (x + w // 2, y + h // 2), int(18 * scale), (240, 220, 20), -1)
    return frame


def test_tapped_too_close_backs_off():
    follower = Follower(P)
    frame = _scene_at(200, scale=3.5)                 # target ~420 px tall in 480
    follower.select(340 / 640, 200 / 480)
    follower.update(frame, 0.0, lambda: None)
    assert follower.ref_size <= P.max_hold_fraction * 480 + 1
    assert follower.size_rel() <= 0.0                 # bigger than the hold size: back off


def test_target_found_again_after_leaving_and_returning_bigger():
    follower = Follower(P)
    follower.select(300 / 640, 240 / 480)
    t = 0.0
    for _ in range(3):
        follower.update(_scene(0), t, lambda: None)
        t += 0.08
    while t < 2.0:                                    # gone for well over the grace period
        follower.update(_blank(), t, lambda: None)
        t += 0.08
    assert not follower.locked
    for _ in range(20):                               # back, further left and 1.4x bigger
        follower.update(_scene_at(120, scale=1.4), t, lambda: None)
        t += 0.08
    assert follower.locked, follower.note
    cx = follower.box[0] + follower.box[2] / 2
    assert abs(cx - (120 + 56)) < 40


def test_person_not_confirmed_by_the_detector_is_dropped():
    follower = Follower(P)
    follower.select(300 / 640, 240 / 480)
    follower.update(_scene(0), 0.0, lambda: None)
    follower.kind = "person"              # as if tapped on a person; the detector sees none here
    t = 0.1
    while t < P.confirm_s + 0.5 and follower.locked:
        follower.update(_scene(0), t, lambda: None)
        t += 0.1
    assert not follower.locked and "searching" in follower.note
