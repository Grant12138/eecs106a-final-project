import math

from mission.geo import project, reproject
import pytest

REF = (37.8719, -122.2585)


def test_reference_point_is_origin():
    assert project(*REF, *REF) == pytest.approx((0.0, 0.0))


def test_small_steps_match_distances_on_earth():
    north, east = project(REF[0] + 1e-5, REF[1], *REF)
    assert north == pytest.approx(1.112, abs=1e-3)
    assert east == pytest.approx(0.0, abs=1e-9)
    north, east = project(REF[0], REF[1] + 1e-5, *REF)
    assert east == pytest.approx(1.112 * math.cos(math.radians(REF[0])), abs=1e-3)


def test_reproject_inverts_project():
    for north, east in ((20.0, 5.0), (-150.0, 80.0), (0.0, -3.0)):
        lat, lon = reproject(north, east, *REF)
        assert project(lat, lon, *REF) == pytest.approx((north, east), abs=1e-6)
