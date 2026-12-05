# GPS solo rebuild agent handoffs

Use these prompts on local branches descended from `codex/gps-solo-rebuild`. The branch starts at `77468b6c8bebfc4613257e7e6ddfcae28b16ecc1`. The [rebuild plan](../GPS-SWARM-REBUILD.md) defines one vehicle instance, geographic mission execution, and DDS-only transport. The [history audit](../GPS-SWARM-HISTORY.md) identifies eligible source files. The [test plan](../GPS-SWARM-QUALIFICATION.md) supplies the acceptance cases. Future dual-vehicle input is a schema fixture. Multi-vehicle runtime and MAVLink/PX4 upload are out of scope.

| Agent prompt | Primary files | Start condition |
| --- | --- | --- |
| [Integration lead and shared contract](00-INTEGRATION-AND-CONTRACT.md) | `src/swarm_interfaces/`, `src/swarm_geometry/`, `tests/fixtures/gps_mission/` and integration docs | First |
| [Planner and offline migration](01-PLANNER.md) | `src/mission_planner/` | Reviewed contract |
| [Mission executor](02-EXECUTOR.md) | `src/mission_execution/` | Reviewed contract and stub child interfaces |
| [DDS vehicle control](03-VEHICLE-CONTROL.md) | `src/vehicle_control/` and `src/drone_bringup/launch/single_vehicle.launch.py` | Reviewed contract |
| [Torture tests and SITL](04-QUALIFICATION.md) | `src/flight_test/`, bringup test files, `tests/` outside shared fixtures, test wrappers and testing docs | Historical extraction can begin now. API migration starts at the contract. Integrated runs require the application workstreams. |
| [Raspberry Pi image](05-PI-IMAGE.md) | `deploy/pi/`, Pi smoke script and Pi deployment doc | Packaging can begin now. The final smoke check needs the merged application and launch dependency closure. |

Create a separate local branch and worktree per parallel lane from the exact reviewed contract commit. Build one merged interface revision in every overlay. Each agent records its starting SHA, touched files, test commands and outcomes, unresolved decisions and any proposed shared contract change. Route shared-file patches through the integration lead. If common interfaces change, land one updated contract and rebase or merge it into each local workstream before further integration.

Once the contract is committed and reviewed at the tip of the integration branch, use this pattern for a lane. Give each worktree its own build, install and log directories.

```bash
contract_sha=$(git rev-parse codex/gps-solo-rebuild)
lane=planner
git worktree add -b "codex/gps-solo-${lane}" "../DroneSwarming-${lane}" "$contract_sha"
```

Integrate planner and vehicle control first, then executor, qualification, and Pi packaging. The planner may run with local fixtures, the executor with fake typed children and the adapter with a synthetic PX4 DDS peer. Use the integrated path for single-vehicle flight and the final Pi image smoke. The integration lead checks one combined clean build and records test and image evidence at the merged SHA. Pushes and pull requests require user authorization.

Use the [Pi startup verification prompt](06-PI-STARTUP-VERIFICATION.md) to continue the pending arm64 application-image smoke.
