# Desktop tmux session

`scripts/tmux-session` opens four sourced container panes on a Linux desktop. The desktop path uses the `simulation` Compose service and the stock PX4 startup profile, including its configured telemetry links. Use the isolated headless runner for DDS-only qualification. [Desktop prerequisites](../setup/LINUX.md#start-the-desktop-container) · [Headless commands](../testing/GPS-SOLO-RUNNER.md)

## Choose a startup mode

Run the wrapper from a host terminal. The form is `./scripts/tmux-session [start]`.

| Invocation | Behavior |
| --- | --- |
| `./scripts/tmux-session` | Creates four sourced shells, or reattaches the existing session and restores missing project panes. |
| `./scripts/tmux-session start` | Creates a new session with the XRCE-DDS Agent in pane 0 and PX4 SITL with Gazebo in pane 1. An existing session causes an error. |

Both forms build the workspace when creating a session. Panes 2 and 3 are ready for the application and ROS CLI. Mission submission is a separate command.

Start with the shell-only form for passive inspection.

```bash
./scripts/tmux-session
```

| Pane | Command to run |
| --- | --- |
| 0, XRCE-DDS Agent | `./scripts/xrce-agent` when using a controller. |
| 1, PX4 SITL and Gazebo | `./scripts/px4-sitl` for interactive desktop simulation. |
| 2, Application Launch | `ros2 launch drone_bringup single_vehicle.launch.py namespace:=/solo_demo vehicle_id:=uav_1 enable_flight_commands:=false`. |
| 3, ROS 2 CLI | `ros2 action list -t` and `ros2 topic echo --once /solo_demo/vehicle_state`. |

Panes 2 and 3 also work without PX4 or Gazebo running. The application namespace prefixes its action and state names. Set the file client's `--namespace` to the same address when submitting in a commissioned simulation. [Construct launch and client commands](../usage/SOLO-GPS.md#build-your-own-launch-and-file-commands)

## Select the desktop world and model

The startup defaults are `PX4_GZ_WORLD=vip_windy` and `PX4_GZ_MODEL=vip_x500`. Put environment assignments before the command to apply them for that invocation. For example, `PX4_GZ_WORLD=default PX4_GZ_MODEL=x500 ./scripts/tmux-session start` selects the stock world and model for a new session. In a manual pane, put the same assignments before `./scripts/px4-sitl`. The GeoJSON solo file uses its installed site profile and surveyed pad. Changing a desktop world or model leaves those file requirements in place. [Available world and model resources](../../worlds/README.md)

## Move between panes and read logs

- Press Ctrl-b, then an arrow key to move between panes.
- Press Ctrl-b, then d to detach. Run `tmux attach-session -t drone-swarming` to reattach.
- Use Ctrl-C in the application pane to shut down a passive launch. For an active supervised mission, use the mission client's cancellation or the commissioned operator recovery path and confirm the vehicle state before ending processes.
- After stopping the foreground processes, run `tmux kill-session -t drone-swarming` to close the session. Run `./scripts/sim stop simulation` on the host to stop the desktop service and revoke display access.

All panes share the host `run-logs/<UTC timestamp>/` directory. `run-info.txt` identifies the revision and run. `console/` contains transcripts, `ros/` holds ROS logs, and `px4/log/` holds PX4 ULogs. Reattaching reuses the run ID. For separate host terminals, use one `DRONE_RUN_ID` from `./scripts/new-run` and export it in each terminal before running the wrappers.
