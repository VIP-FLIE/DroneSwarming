# swarm_geometry

The C++ and Python libraries project WGS84 positions into PX4-compatible local ENU. The projection uses a spherical Earth radius of 6,371,000 meters. The vertical component is the difference in AMSL heights.

The `vip_windy_solo_v1.json` profile is the source for the generated C++ constants in `swarm_geometry::solo_site`. Python callers load the installed profile with `swarm_geometry.site_profile.load_solo_site()`.
