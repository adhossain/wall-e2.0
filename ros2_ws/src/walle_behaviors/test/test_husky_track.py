"""The HuskyLens gimbal tracker: which box it follows, and which way it turns."""

from walle_behaviors.husky_track_node import Tracker


def box(ident, x, y, w=40, h=40):
    return {"kind": "block", "id": ident, "x": x, "y": y, "w": w, "h": h}


def tracker():
    return Tracker(kp=0.05, kd=0.0, max_step=6.0, deadband=12.0, near_px=90.0)


def test_turns_toward_a_target_left_and_above():
    t = tracker()
    t.follow_id(1)
    pan, tilt = t.step([box(1, 60, 40)])          # left of and above the middle
    assert pan > 0 and tilt > 0                     # + = toward it (camera convention)


def test_centred_target_does_not_move():
    t = tracker()
    t.follow_id(1)
    assert t.step([box(1, 165, 115)]) == (0.0, 0.0)


def test_follows_only_its_id():
    t = tracker()
    t.follow_id(2)
    assert t.step([box(1, 160, 120)]) is None
    pan, _ = t.step([box(1, 160, 120), box(2, 300, 120)])
    assert pan < 0                                  # 2 is to the right


def test_step_is_limited():
    t = tracker()
    t.follow_id(1)
    pan, tilt = t.step([box(1, 0, 0)])
    assert pan <= 6.0 and tilt <= 6.0


def test_position_target_does_not_jump_to_someone_else():
    t = tracker()
    t.follow_near(100, 120)
    assert t.step([box(0, 110, 120)]) is not None   # it, slightly moved
    assert t.step([box(0, 300, 30)]) is None        # far away: someone else
    assert t.last_xy == (110, 120)


def test_off_follows_nothing():
    t = tracker()
    t.follow_id(1)
    t.stop()
    assert t.step([box(1, 10, 10)]) is None


def test_signs_flip_direction():
    t = Tracker(kp=0.05, kd=0.0, max_step=6.0, deadband=12.0, near_px=90.0,
                pan_sign=-1.0, tilt_sign=-1.0)
    t.follow_id(1)
    pan, tilt = t.step([box(1, 60, 40)])
    assert pan < 0 and tilt < 0
