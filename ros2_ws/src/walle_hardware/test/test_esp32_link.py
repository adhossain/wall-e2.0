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
                            "tof_rear": True, "oled": False, "huskylens": True}


def test_info_with_tof_restarts():
    _, info = Parser().feed(encode("I,3,10,63,0,0,0,2").decode())
    assert info.firmware == 3 and info.tof_restarts == 2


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
