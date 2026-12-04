"""Check the mission fixture and a longitude wrap through the shared projection."""

import pytest

from swarm_geometry.geography import GeographicOrigin, enu_to_geographic, geographic_to_enu
from swarm_geometry.site_profile import SoloSite, load_solo_site


def test_solo_north_leg() -> None:
    profile: SoloSite = load_solo_site()
    pad = GeographicOrigin(
        profile['pad_latitude_deg'], profile['pad_longitude_deg'], profile['pad_altitude_amsl_m']
    )
    target = GeographicOrigin(47.398010, 8.546000, 3.0)
    offset: tuple[float, float, float] = geographic_to_enu(target, pad)
    assert offset == pytest.approx((0.0, 6.671696, 3.0), abs=0.001)
    restored: GeographicOrigin = enu_to_geographic(*offset, pad)
    assert restored.latitude_deg == pytest.approx(target.latitude_deg, abs=1e-10, rel=0)
    assert restored.longitude_deg == pytest.approx(target.longitude_deg, abs=1e-10, rel=0)
    assert restored.altitude_amsl_m == target.altitude_amsl_m


def test_longitude_wrap_and_antipode() -> None:
    reference = GeographicOrigin(0.0, 179.999, 1.0)
    assert geographic_to_enu(GeographicOrigin(0.0, -179.999, 1.0), reference) == pytest.approx(
        (222.389853, 0.0, 0.0), abs=0.001
    )
    with pytest.raises(ValueError, match='antipodal'):
        geographic_to_enu(GeographicOrigin(0.0, -0.001, 1.0), reference)
