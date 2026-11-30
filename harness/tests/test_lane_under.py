"""scenario_client.lane_under on the offline SNU map (needs the carla module and the xodr)."""

import math
import os

import pytest

carla = pytest.importorskip("carla")
import scenario_geom as sg                      # noqa: E402
from scenario_client import lane_under          # noqa: E402

pytestmark = pytest.mark.skipif(not os.path.exists(sg.XODR), reason="no xodr")
EXTRA = {(8, -1): "Shoulder"}


@pytest.fixture(scope="module")
def cmap():
    return sg.Geo().map


def lane_point(cmap, lane, s=150.0, shift=0.0):
    w = cmap.get_waypoint_xodr(8, lane, s)
    loc, r = w.transform.location, w.transform.get_right_vector()
    return carla.Location(loc.x + r.x * shift, loc.y + r.y * shift, loc.z + 0.5)


def test_driving_lane_counts_with_or_without_extra(cmap):
    p = lane_point(cmap, -2)
    for extra in (None, EXTRA):
        w = lane_under(carla, cmap, p, extra)
        assert (w.road_id, w.lane_id) == (8, -2)


def test_shoulder_only_with_the_exception(cmap):
    p = lane_point(cmap, -1)
    assert lane_under(carla, cmap, p) is None
    w = lane_under(carla, cmap, p, EXTRA)
    assert (w.road_id, w.lane_id, w.lane_type) == (8, -1, carla.LaneType.Shoulder)


def test_parking_and_sidewalk_stay_off(cmap):
    for lane in (-3, -4):
        assert lane_under(carla, cmap, lane_point(cmap, lane), EXTRA) is None


def test_beyond_the_shoulder_is_off(cmap):
    w = cmap.get_waypoint_xodr(8, -1, 150.0)
    p = lane_point(cmap, -1, shift=-(w.lane_width / 2 + 0.5))     # 0.5 m past its outer edge
    assert lane_under(carla, cmap, p, EXTRA) is None
