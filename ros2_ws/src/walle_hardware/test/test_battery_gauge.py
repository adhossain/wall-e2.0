import math

from walle_hardware.battery_gauge import Gauge, percent_from_cell


def test_curve_ends_and_middle():
    assert percent_from_cell(3.0) == 0
    assert percent_from_cell(4.3) == 100
    assert 45 <= percent_from_cell(3.83) <= 50


def test_load_sag_is_corrected():
    # 6.99 V while drawing 1.21 A is about 7.17 V at rest: ~3.58 V/cell, near empty-ish
    g = Gauge(internal_ohm=0.15)
    loaded = g.update(6.99, -1.21, False, now=0)
    plain = Gauge(internal_ohm=0.0).update(6.99, -1.21, False, now=0)
    assert loaded > plain


def test_not_fooled_by_charger():
    # 7.64 V on the charger with 0.4 A going in: rest ~7.58 V, nowhere near 96 %
    g = Gauge(internal_ohm=0.15)
    p = g.update(7.64, 0.4, True, now=0)
    assert p < 60 and not g.full


def test_full_only_when_charger_tapers():
    g = Gauge()
    assert g.update(8.38, 0.8, True, now=0) < 100           # high voltage, still taking current
    assert g.update(8.40, 0.1, True, now=2) == 100          # tapered: done
    assert g.full and g.ah_since_full == 0 and "full" in g.take_events()


def test_never_rises_off_charger_and_counts_ah():
    g = Gauge(smooth_s=0.0)
    g.update(7.4, -2.0, False, now=0)
    first = g.update(7.4, -2.0, False, now=200)
    after = g.update(7.6, -0.2, False, now=201)              # load dropped: voltage recovers
    assert after <= first
    for t in range(202, 3802):                                # 0.2 A for an hour, a reading a second
        g.update(7.6, -0.2, False, now=t)
    assert math.isclose(g.ah_since_full, 0.2 + 2.0 * 120 / 3600, rel_tol=0.01)  # + 2 A for the capped 120 s


def test_charger_events():
    g = Gauge()
    g.update(7.5, -1.0, False, now=0)
    g.update(7.6, 0.3, True, now=1)
    g.update(7.4, -1.0, False, now=2)
    assert g.take_events() == ["charger on", "charger off"]


def test_time_estimates():
    from walle_hardware.battery_gauge import time_estimates
    t = time_estimates(60, 0.5, 5.0)                 # 2 Ah missing at 0.5 A, x1.15
    assert t["time_to_full_min"] == round(2.0 / 0.5 * 1.15 * 60) and t["time_left_min"] is None
    t = time_estimates(60, -0.5, 5.0)                # 2.5 Ah above the 10 % reserve at 0.5 A
    assert t["time_left_min"] == 300 and t["time_to_full_min"] is None
    assert time_estimates(60, 0.01, 5.0) == {"time_to_full_min": None, "time_left_min": None}
    assert time_estimates(100, 0.3, 5.0)["time_to_full_min"] == 0


def test_coulomb_mode_counts_amp_hours_not_voltage():
    from walle_hardware.battery_gauge import Gauge
    g = Gauge(cells=5, capacity_ah=5.0)
    g.ah_since_full = 1.0                       # 80 %
    t = 0.0
    g.update(19.4, -0.5, False, now=t, counter_ah=10.0)
    assert g.percent == 80
    # 0.5 Ah drawn: 70 %, whatever the voltage does
    for t in range(1, 200):
        pct = g.update(19.0, -1.5, False, now=float(t) * 5, counter_ah=10.0 - 0.5 * t / 199)
    assert pct == 70


def test_coulomb_mode_charger_does_not_make_it_jump():
    from walle_hardware.battery_gauge import Gauge
    g = Gauge(cells=5, capacity_ah=5.0)
    g.ah_since_full = 2.5                       # 50 %
    g.update(18.9, -0.4, False, now=0.0, counter_ah=0.0)
    pct = g.update(20.2, 1.6, True, now=1.0, counter_ah=0.0)   # plugged in: voltage jumps up
    assert pct == 50


def test_coulomb_mode_resyncs_when_far_from_voltage():
    from walle_hardware.battery_gauge import Gauge
    g = Gauge(cells=5, capacity_ah=5.0)
    g.ah_since_full = 0.0                       # says 100 %, but the pack rests at 3.70 V/cell
    for t in range(0, 900, 10):
        pct = g.update(18.5, -0.3, False, now=float(t), counter_ah=0.0)
    assert pct < 30 and any("resync" in e for e in g.take_events())
