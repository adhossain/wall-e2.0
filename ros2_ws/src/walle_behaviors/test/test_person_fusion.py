from walle_behaviors.person_fusion import PersonFusion


def person(dist, bearing):
    import math
    b = math.radians(bearing)
    return {"x_m": dist * math.cos(b), "y_m": dist * math.sin(b), "distance_m": dist, "bearing_deg": bearing}


def test_bearing_picks_the_right_one_of_three():
    f = PersonFusion()
    f.update_radar([person(1.0, 30), person(2.0, 0), person(3.0, -40)], now=0.0)
    out = f.fuse(0.0, camera_bearing=2.0, tof_cm=None, centred=False)
    assert out["source"] == "radar" and out["distance_cm"] == 200


def test_tof_wins_when_centred_and_agrees():
    f = PersonFusion()
    f.update_radar([person(1.2, 0)], now=0.0)
    out = f.fuse(0.0, camera_bearing=0.0, tof_cm=110, centred=True)
    assert out["source"] == "tof" and out["distance_cm"] == 110


def test_tof_ignored_when_it_disagrees_with_the_radar():
    f = PersonFusion()
    f.update_radar([person(1.5, 0)], now=0.0)
    out = f.fuse(0.0, camera_bearing=0.0, tof_cm=60, centred=True)   # hitting something closer
    assert out["source"] == "radar" and out["distance_cm"] == 150


def test_tof_alone_when_radar_sees_nobody():
    f = PersonFusion()
    out = f.fuse(0.0, camera_bearing=0.0, tof_cm=90, centred=True)
    assert out["source"] == "tof" and out["distance_cm"] == 90


def test_track_kept_by_continuity_when_face_lost():
    f = PersonFusion()
    f.update_radar([person(1.0, 0), person(2.5, 20)], now=0.0)
    f.fuse(0.0, camera_bearing=0.0, tof_cm=None, centred=False)
    f.update_radar([person(1.1, -5), person(2.5, 20)], now=0.1)   # our person moved a little
    out = f.fuse(0.1, camera_bearing=None, tof_cm=None, centred=False)
    assert out["source"] == "radar" and out["distance_cm"] == 110 and out["bearing_deg"] == -5.0


def test_two_at_the_same_bearing_continuity_breaks_the_tie():
    f = PersonFusion()
    f.update_radar([person(1.0, 0)], now=0.0)
    f.fuse(0.0, camera_bearing=0.0, tof_cm=None, centred=False)
    f.update_radar([person(2.0, 3), person(1.05, 2)], now=0.1)    # someone behind, same angle
    out = f.fuse(0.1, camera_bearing=1.0, tof_cm=None, centred=False)
    assert out["distance_cm"] == 105


def test_track_expires():
    f = PersonFusion(track_timeout_s=1.0)
    f.update_radar([person(1.0, 0)], now=0.0)
    f.fuse(0.0, camera_bearing=0.0, tof_cm=None, centred=False)
    f.update_radar([], now=2.0)
    assert f.fuse(2.0, camera_bearing=None, tof_cm=None, centred=False)["source"] is None


def test_camera_bearing_from_picture_offset():
    f = PersonFusion()
    assert f.camera_bearing(10.0, 160) == 10.0
    assert f.camera_bearing(0.0, 110) == 10.0          # 50 px left of centre at 5 px/deg
