"""scenario_client.lane_under on the offline SNU map (needs the carla module and the xodr)."""

import math
import os

import pytest

carla = pytest.importorskip("carla")
import scenario_geom as sg                      # noqa: E402
from scenario_client import lane_under          # noqa: E402

pytestmark = pytest.mark.skipif(sg.find_xodr() is None, reason="no xodr")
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


def map_point(cmap, x, y):
    """A map-frame point (x, y = -CARLA y) 0.8 m above the road surface under it."""
    w = cmap.get_waypoint(carla.Location(x, -y, 0.0), project_to_road=True)
    return carla.Location(x, -y, w.transform.location.z + 0.8)


def test_map_fix_patch_and_seam_count_as_drivable(cmap):
    # judge_map_fixes.yaml (2026-12-01): the J74 exit strip (Bmat OFFROADs) and the road-7 seam (JP74 7.5)
    for x, y in ((-52.06, 561.6), (-56.0, 580.0), (14.37, 585.94), (0.0, 585.95)):
        p = map_point(cmap, x, y)
        assert lane_under(carla, cmap, p, fixes=False, extra_types=("Shoulder", "Parking")) is None
        assert lane_under(carla, cmap, p, extra_types=("Shoulder", "Parking")) is not None


def test_map_fixes_keep_sidewalk_and_grass_off_the_road(cmap):
    # B301 Bonc dt -6 really had a corner on the sidewalk; the grass west of the J74 strip is no road
    for x, y in ((122.3, 248.4), (-58.5, 570.0)):
        assert lane_under(carla, cmap, map_point(cmap, x, y), extra_types=("Shoulder", "Parking")) is None
