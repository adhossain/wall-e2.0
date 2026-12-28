"""The ESP32 frame format: checksums, parsing, continuity across restarts."""

from walle_hardware.drivers.esp32_link import Parser, checksum, decode, encode, oled_frames


def test_encode_decode_round_trip():
    frame = encode("S,1000,5,-7,1312").decode()
    assert frame.startswith("$S,1000,5,-7,1312*") and frame.endswith("\n")
    assert decode(frame) == ["S", "1000", "5", "-7", "1312"]


def test_checksum_matches_firmware_definition():
    # XOR of the characters between '$' and '*'
    assert checksum("O,1") == ord("O") ^ ord(",") ^ ord("1")


def test_bad_frames_rejected():
    good = encode("A,1000,1250,0").decode().strip()
    assert decode(good[:-1] + ("0" if good[-1] != "0" else "1")) is None   # wrong checksum
    assert decode("S,1,2,3,4*00") is None                                    # no '$'
    assert decode("$S,1,2,3,4") is None                                      # no checksum
    assert decode("# WALL-E sensor board fw 1") is None


def test_parser_events():
    p = Parser()
    kind, s = p.feed(encode("S,500,10,20,1312").decode())
    assert kind == "sample" and (s.left, s.right) == (10, 20) and abs(s.cliff_v - 1.312) < 1e-9
    assert p.feed(encode("T,f,523,0").decode()) == ("tof", ("front", 523, 0))
    kind, a = p.feed(encode("A,1500,1250,-1").decode())
    assert kind == "analog" and a == {0: 1.5, 1: 1.25, 3: None}
    kind, info = p.feed(encode("I,1,42,47,0,3,0").decode())
    assert kind == "info" and info.uptime_s == 42 and info.bad_right == 3
    assert info.devices == {"ads": True, "tof_head": True, "tof_front": True,
                            "tof_rear": True, "oled": False, "huskylens": True,
                            "ina219": False, "ina219_battery": False, "bus2_stuck": False,
                            "ltc2944": False, "radar": False, "husky_power": False}


def test_fw13_info_frame():
    p = Parser()
    kind, info = p.feed(encode("I,13,5,256,0,0,0,2,0,40,3").decode())
    assert kind == "info" and info.firmware == 13 and info.radar_frames == 40
    assert info.bus2_recoveries == 3 and info.devices["bus2_stuck"]


def test_fw8_frames():
    p = Parser()
    kind, s = p.feed(encode("S,100,1,2,1080,1246").decode())
    assert kind == "sample" and abs(s.cliff_v - 1.08) < 1e-9 and abs(s.cliff_rear_v - 1.246) < 1e-9
    kind, s = p.feed(encode("S,110,1,2,1080,-1").decode())
    assert s.cliff_rear_v is None
    assert p.feed(encode("A,70,1256,1078,-1").decode()) == ("analog", {0: 0.07, 1: 1.256, 2: 1.078, 3: None})
    assert p.feed(encode("B,-1750,19936,-11847").decode()) == ("battery", (-0.00175, 19.936, -0.011847))
    assert p.feed(encode("R,-9,255,0,0,0,0,120,-800,5").decode()) == ("radar", [(-9, 255, 0), (120, -800, 5)])
    _, info = p.feed(encode("I,8,8,3583,0,0,3,0,0,93").decode())
    assert info.firmware == 8 and info.radar_frames == 93
    assert info.devices["ina219_battery"] and info.devices["radar"] and not info.devices["ltc2944"]


def test_charger_frame():
    assert Parser().feed(encode("P,19465,6620").decode()) == ("charger", (0.019465, 6.62))


def test_info_with_tof_restarts():
    _, info = Parser().feed(encode("I,3,10,63,0,0,0,2").decode())
    assert info.firmware == 3 and info.tof_restarts == 2


def test_info_with_quiet_flag():
    _, info = Parser().feed(encode("I,7,10,63,0,0,0,2,1").decode())
    assert info.firmware == 7 and info.tof_restarts == 2 and info.quiet
    _, info = Parser().feed(encode("I,7,10,63,0,0,0,2,0").decode())
    assert not info.quiet


def test_missing_cliff_reading_is_none():
    _, s = Parser().feed(encode("S,500,0,0,-1").decode())
    assert s.cliff_v is None


def test_counts_continue_across_board_restart():
    p = Parser()
    p.feed(encode("S,90000,1000,-200,1300").decode())
    _, s = p.feed(encode("S,15,3,1,1300").decode())     # uptime went backwards: restarted
    assert (s.left, s.right) == (1003, -199) and p.restarts == 1


def test_comment_lines_are_not_bad_frames():
    p = Parser()
    assert p.feed("# WALL-E sensor board fw 1: ADS 1") is None
    assert p.feed("garbage") is None
    assert p.bad_frames == 1


def test_oled_frames_only_changed_pages():
    a = bytes(1024)
    b = bytearray(a)
    b[3 * 128 + 5] = 0xFF
    assert len(oled_frames(a)) == 8
    frames = oled_frames(bytes(b), a)
    assert len(frames) == 1
    fields = decode(frames[0].decode())
    assert fields[0] == "D" and fields[1] == "3" and len(fields[2]) == 256
    assert fields[2][10:12] == "FF"


def test_husky_frame():
    kind, h = Parser().feed(encode("H,0,12,2,2,b,1,160,120,40,50,a,0,10,230,150,20").decode())
    assert kind == "husky" and (h.algo, h.frame, h.learned) == (0, 12, 2)
    assert [(o.kind, o.id, o.x, o.y, o.w, o.h) for o in h.objects] == [
        ("block", 1, 160, 120, 40, 50), ("arrow", 0, 10, 230, 150, 20)]


def test_husky_frame_empty_and_malformed():
    _, h = Parser().feed(encode("H,-1,3,0,0").decode())
    assert h.algo == -1 and h.objects == []
    p = Parser()
    assert p.feed(encode("H,0,1,0,2,b,1,1,1,1,1").decode()) is None    # says 2, carries 1



def test_ltc2944_gauge_frame():
    assert Parser().feed(encode("C,32767,19000,33000,31000,0").decode()) == \
        ("gauge", (32767, 19000, 33000, 31000, 0))
