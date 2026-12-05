# Test workflows

Run these commands from the repository root on a host with Docker Engine and the Docker Compose plugin. Build the pinned development image once if the local tag is missing.

```bash
docker compose build development
```

| Check | Command | Evidence |
| --- | --- | --- |
| Workspace build and package tests | `./scripts/test-workspace packages` | Clean build, colcon test logs, and verbose test results |
| Synthetic DDS route and rejection cases | `./scripts/test-torture --case normal_file_cli --case dual_rejected` | Real application nodes, synthetic PX4 traffic, ordered action results, and zero-actuation checks |
| Headless PX4 and Gazebo | `./scripts/test-workspace sitl passive` | Real firmware telemetry, DDS traffic, independent Gazebo model poses, and clean shutdown |

`test-workspace` creates a fresh overlay and prints the host artifact directory under `run-logs/`. The `packages` tier takes no additional arguments. Check `build.log`, `test.log`, `test-result.log`, and the command exit status. Use the [headless qualification guide](GPS-SOLO-RUNNER.md) for case discovery, replay flags, preflight checks, and evidence files. The [solo GPS guide](../usage/SOLO-GPS.md) covers mission file authoring and submission.

## Previous validation records

These records cover older interfaces and launch paths. Use the [solo integration record](../implementation/GPS-SOLO-INTEGRATION.md) for current outcomes.

- [Command architecture validation](COMMAND-ARCHITECTURE-VALIDATION.md)
- [JSON planner validation](JSON-PLANNER-VALIDATION.md)
