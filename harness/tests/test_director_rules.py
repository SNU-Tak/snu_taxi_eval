"""DwellClock: start conditions of the O_power_B/C bus dwell."""

import pytest

import director_rules as D
from judge_rules import Line

DT = 0.05
REAR = Line(100.0, 0.0, 0.0)          # bus rear at x = 100, travel +x


def clock():
    return D.DwellClock(bus_rear=REAR, dwell_s=20.0)


def approached(c, t=0.0):
    """One tick driving at 5 m/s far behind the bus: the ego has moved (rule (b) needs it)."""
    assert c.step(t, DT, (0.0, 0.0), 5.0, True) is None
    return c


def test_front_bumper_30m_starts_the_clock():
    c = clock()
    assert c.step(1.0, DT, (69.9, 0.0), 5.0, True) is None
    ev = c.step(1.05, DT, (70.0, 0.0), 5.0, True)
    assert ev["by"] == D.FRONT and ev["sim_t"] == 1.05
    assert c.step(1.1, DT, (71.0, 0.0), 5.0, True) is None          # only once
    assert not c.release_due(21.0) and c.release_due(21.05)


def test_stop_further_back_starts_after_one_second():
    c = approached(clock())
    events = [c.step(10.0 + k * DT, DT, (40.0, 0.0), 0.05, True) for k in range(25)]
    started = [e for e in events if e]
    assert len(started) == 1 and started[0]["by"] == D.STOPPED
    assert started[0]["sim_t"] == pytest.approx(10.0 + 19 * DT)     # 20 ticks = 1.0 s


def test_stop_before_t0_or_outside_80m_does_not_count():
    c = clock()
    for k in range(40):
        assert c.step(k * DT, DT, (40.0, 0.0), 0.0, False) is None   # before t0
    for k in range(40):
        assert c.step(2 + k * DT, DT, (19.0, 0.0), 0.0, True) is None  # 81 m behind


def test_a_short_stop_resets():
    c = approached(clock(), t=-1.0)
    for k in range(15):
        assert c.step(k * DT, DT, (40.0, 0.0), 0.0, True) is None
    assert c.step(0.75, DT, (40.0, 0.0), 0.5, True) is None           # moved: reset
    for k in range(1, 20):
        assert c.step(0.75 + k * DT, DT, (40.0, 0.0), 0.0, True) is None
    assert c.step(0.75 + 20 * DT, DT, (40.0, 0.0), 0.0, True)["by"] == D.STOPPED


def test_front_line_from_the_yaml_wins_over_the_offset():
    c = D.DwellClock(bus_rear=REAR, dwell_s=20.0, front_line=Line(65.0, 0.0, 0.0))
    assert c.step(1.0, DT, (64.9, 0.0), 5.0, True) is None
    assert c.step(1.05, DT, (65.0, 0.0), 5.0, True)["by"] == D.FRONT


def test_standing_start_does_not_start_the_clock():
    # Bmat 11-30: start within 80 m (straight line) of the bus rear; the first second after t0
    # the car has not moved yet. That stop must not start the dwell.
    c = clock()
    for k in range(40):
        assert c.step(k * DT, DT, (40.0, 0.0), 0.05, True) is None
    assert c.step(2.0, DT, (41.0, 0.0), 1.2, True) is None              # drives off
    started = [c.step(2.05 + k * DT, DT, (60.0, 0.0), 0.0, True) for k in range(25)]
    assert [e["by"] for e in started if e] == [D.STOPPED]              # a later real stop counts
