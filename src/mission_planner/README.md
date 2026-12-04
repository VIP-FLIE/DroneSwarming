# mission_planner

The planner validates a solo GeoJSON route and returns typed geographic steps to `mission_execution`. It exposes the namespaced `mission_planner/plan_flight` service. The executor supplies the document, one captured start snapshot, the vehicle ID, and the site profile. The planner creates zero flight-action clients.

## Submit a solo mission

Build and source the workspace. Launch one application instance in the commissioned [DDS-only simulation](../../docs/implementation/GPS-SWARM-QUALIFICATION.md) and wait for flight readiness.

```bash
ros2 run mission_planner submit_flight_plan \
  /workspace/tests/fixtures/gps_mission/solo.geojson --namespace /uav_1
```

The client reads at most 65,536 UTF-8 bytes and sends the exact contents to `mission_execution/execute_flight_plan`. The namespace addresses the executor. The configured vehicle ID must match the single assigned ID in the document. The CLI prints run and step identity, confirmed progress, outcome, validation, and recovery codes. Ctrl-C requests cancellation and waits for the terminal mission result.

## GeoJSON validation

Use the offline validator to check syntax and route structure without a running planner or controller.

```bash
ros2 run mission_planner validate_flight_plan /workspace/tests/fixtures/gps_mission/solo.geojson
ros2 run mission_planner validate_flight_plan /workspace/tests/fixtures/gps_mission/dual.geojson
```

Each feature is a two-dimensional WGS84 Point with `[longitude_deg, latitude_deg]` coordinates. Its properties contain vehicle ID, sequence, action, altitude in meters AMSL, and timeout in seconds. Holds also specify a duration. The schema caps documents at 16 nested containers, 1,024 features, 64 assignments, and 256 steps per vehicle. Duplicate keys, duplicate feature IDs, unknown fields, nonfinite numbers, booleans in numeric fields, and invalid sequences fail validation. [File format and action semantics](../../docs/implementation/GPS-SWARM-REBUILD.md#mission-file-contract)

The planner service accepts only one matching assignment at the installed `vip_windy_solo_v1` site. The start snapshot requires coherent local and geographic coordinates, a known source epoch and sample time, and a landed, disarmed vehicle within the surveyed pad bounds. The executor owns freshness checks. The planner validates all stage targets and segments in the inset site volume. Takeoff and landing use the surveyed pad. The preceding airborne step must target the approved landing approach. The planner checks every stage budget against rest-to-rest travel time, settling, hold duration, and the site's stage and mission limits.

A successful response carries the ordered geographic steps and the SHA-256 of the submitted UTF-8 bytes. A dual assignment fails with `MULTI_VEHICLE_UNSUPPORTED` before telemetry checks. [Wire contract](../swarm_interfaces/README.md#geographic-mission-contract)

## Convert legacy files offline

Supply a JSON context labeled with the surveyed site's altitude datum. The start is the captured vehicle geography. Version 1 additionally requires the estimator reference in the same datum.

```json
{
  "vehicle_id": "uav_1",
  "altitude_datum": "vip_windy_sitl_amsl",
  "start_position": {
    "latitude_deg": 47.39795,
    "longitude_deg": 8.546,
    "altitude_amsl_m": 0.0
  },
  "estimator_reference": {
    "latitude_deg": 47.39795,
    "longitude_deg": 8.546,
    "altitude_amsl_m": 0.0
  }
}
```

```bash
ros2 run mission_planner convert_flight_plan legacy.json \
  --context origin.json --mission-id converted_route > converted.geojson
```

| Legacy frame | Point interpretation | Context |
| --- | --- | --- |
| Version 1 `local_enu` | Absolute east and north from the estimator origin. The route altitude is the absolute local up coordinate. | `estimator_reference` and `start_position` provide the origin and starting height. |
| Version 2 `relative_enu` | East, north and route height relative to the captured start. A legacy `origin` field supplies a fixed anchor when present. | `start_position`. |
| Version 2 `relative_body` | Forward and left in the gravity-level start frame. The converter rotates these by the start heading. | `start_position`, its positive `sample_time_usec`, and a `heading` object. |
| Version 2 `shared_enu` | East, north and route height relative to the document's `origin`. | `start_position` for takeoff. |
| Version 2 `wgs84` | Latitude first. `altitude_amsl_m` supplies one path altitude. | `start_position` for takeoff. |

The heading object carries `frame_id: "local_enu"`, `valid: true`, `yaw_deg` in `[-180, 180]` counterclockwise from east, and `sample_time_usec` from the same clock as the start sample. Its timestamp must be within the site's sample-gap limit of the start timestamp. Only the frozen geographic targets appear in the output.

The converter expands waypoint and lawnmower paths, adds a pad approach when required, applies the installed arrival tolerances, and generates stage budgets. It writes GeoJSON only after schema and site validation succeed. Native orbit, ROI and timed flight behavior cause an unmapped-behavior diagnostic and require operator review. Legacy examples include routes outside the simulated site and fleet assignments. Conversion requires one matching assignment and all targets within the installed solo operating volume.

## Source attribution

The parser, lawnmower geometry, CLI behavior, legacy example, and focused tests are adapted from `sar-drone` commit `6be553d` under `src/sar_drone/sar_drone/`. The retained BSD license is [LICENSE.sar-drone](LICENSE.sar-drone).
