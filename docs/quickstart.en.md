# Tron2 GUI

Explore TRON2 fixed and mobile dual arms in a local browser workspace. Start on a desktop with [uv](https://docs.astral.sh/uv/getting-started/installation/) and Git. Use Python 3.12. The OMPL wheel for Apple Silicon requires macOS 15 or later.

```bash
git clone https://github.com/bcTiann/tron2-gui.git
cd tron2-gui
uv run --locked tron2-gui
```

The browser opens [localhost](http://127.0.0.1:8767/). On first launch the app downloads a pinned [robot model](../NOTICE.md) and verifies its files. After dependency setup, use `--model-dir /path/to/DACH_TRON2A` for an existing copy or `--port 8768` for a different port. The default session is offline.

- Select an arm and drag the yellow target. The blue preview shows an IK solution. Scan a point, XY plane or XYZ volume at the selected orientation.
- A checks joint limits. B adds endpoint collision checks. C searches for a path from the current start. A green point under B can still fail C.
- Inspect the planned path and duration. Use **Target → Joint angles** to edit J1–J7.

## Switch robots

On macOS, open [Tron2-GUI.command](../Tron2-GUI.command). Choose 1 for fixed A offline, 2 for mobile B offline, 3 for read-only feedback, 4 for full control or 5 for platform control only. Enter the controller host and leave the ID blank for detection.

```bash
uv run --locked tron2-gui --detect --robot-host robot.local
```

Replace `robot.local` with your controller address. This reads `sn` once from port 8888 at `/get_robot_info`. The two supported configurations map `DACH_TRON2A_` to fixed arms and `DACH_TRON2B_` to mobile arms with chassis and lift. Check the header before selecting **Connect robot**. The SDK checks the full ID. Detection defaults to read-only. If unavailable, replace `--detect` with `--studio-sources --read-only --robot-id YOUR_FULL_ID`.

To switch, disconnect, stop the launcher with Ctrl+C and rerun it on the new device. A running session never changes models automatically. The [optional profile file](hardware.md#profiles) maps exact IDs to local calibration, camera and preview settings. Use only trusted paths. The unified macOS launcher reads `~/.config/tron2-gui/robots.json` if present. On the CLI add `--profiles ~/.config/tron2-gui/robots.json` and use `uv run --locked --extra camera` for cameras. An unknown ID cannot inherit another robot's settings. Full control requires explicit `--enable-motion`. Isaac Lab uses the fixed configuration.

For mobile RGB-D, run `uv run --locked --extra camera tron2-gui --detect --robot-host robot.local --camera-host user@camera.local` with SSH access to the camera computer. Select **Connect robot** for read-only images, point clouds, top views and fingertip profiles. [Compare camera mounts](studio-sources.md#mobile-rgbd) before relying on projections. Estimated and borrowed mounts are for preview only.

## Mobile dual arms

Run `uv run --locked tron2-gui --mobile` for offline preview, or launch `Tron2-Mobile.command` on macOS. The launcher defaults to offline. Choose 2 for feedback, 3 for full B control or 4 for chassis and lift only. Set the controller address and full software ID for the following examples.

```bash
export ROBOT_HOST=robot.local
export ROBOT_ID=DACH_TRON2B_EXAMPLE
uv run --locked tron2-gui --mobile --read-only --robot-host "$ROBOT_HOST" --robot-id "$ROBOT_ID"
# Choose one control session after closing the read-only session
uv run --locked tron2-gui --mobile --enable-motion --robot-host "$ROBOT_HOST" --robot-id "$ROBOT_ID"
# Chassis and lift only
uv run --locked tron2-gui --enable-mobile --robot-host "$ROBOT_HOST" --robot-id "$ROBOT_ID"
```

Select **Connect**. Motion requires High Level Dev on a supported controller, a single viewer and fresh feedback for the selected controls. No motion is sent on connection. Hold a direction to drive, release to request zero velocity. Ratios range from −1 to 1. The lift accepts a position in mm (duration 0 means fastest) or signed mm/s for a positive duration in ms. Review the values and click again to send. **An accepted lift command may continue after disconnecting.** A disconnected link cannot guarantee a stop. Verify clearance and the physical emergency stop first.

Full control uses the existing arm, head and gripper panel. For arm motion, wait for ST_DEVED and a stationary platform. Check sideways motion visually because the SDK reports no lateral speed. Select one arm or both and edit the measured joint angles. A single-arm MoveJ preserves the other arm's measured angles. An arm job takes over the SDK connection and returns it automatically when finished. Missing lift data disables the lift controls only. The model retains the last reported height or starts at full extension. Verify physical clearance independently.

Joint speed jitter is diagnostic only in mobile mode. Arm actions still require current, verified feedback, the correct controller mode and an idle command channel.

For MoveP and MoveL, point `--planner-exec` at a local offline planner configured for the B model. The full-control Mac launcher reads `TRON2_PLANNER_EXEC` or looks for `~/.local/share/tron2-limx-arm64-b/studio-plan`. The private runtime is distributed separately. Select an arm, choose MoveP or MoveL and click **Use current** to edit its measured pose. Dual-arm previews combine two separately planned paths. Execution sends a single SDK group-2 request. The actual path may differ from the preview. The GUI does not check these paths for collisions.

The B model combines the DACH_TRON2B arm chains with the DAM_TRON2B chassis and lift at the measured height. Table collision is off by default. Check the surroundings yourself. In idle mode we observed inconsistent TCP and joint feedback. The GUI blocks Cartesian paths when TCP feedback differs from forward kinematics by 20 mm or 10° or more. Only feedback has been verified on hardware. Motion commands have been tested against a mock controller. See [SDK mapping](hardware.md).

## Running in the background

The workspace loads the meshes and starts planning on the first browser connection. Closing the last tab pauses automatic scans until you reconnect. An unattended workspace exits after 30 minutes by default. Unsaved targets and paths are lost on exit. Active device connections, Isaac sessions, executions and nonempty sequences keep it alive. Press Ctrl+C to stop it explicitly.

- Use `--idle-timeout 300` for a five-minute timeout.
- Use `--idle-timeout 0 --no-browser` for a persistent service with background scans after the first connection. On its own, `--no-browser` only suppresses automatic browser launch.

Avoid unconditional restarts with an idle timeout. Check for an existing instance if the port is busy.

## Optional sources

Offline planning, the hardware connection and standard Isaac Lab simulation do not require a controller update archive. Hardware uses the controller already on the robot. The simulator uses the included PD and gripper models. External MoveP and MoveL previews require compatible libraries.

![Connections to TRON2A hardware or Isaac Lab](connections.svg)

For a read-only robot session, set the two variables to the controller address and full device ID, then select **Connect robot** in the UI.

```bash
uv run --locked tron2-gui --studio-sources --read-only \
  --robot-host "$ROBOT_HOST" --robot-id "$ROBOT_ID"
```

For simulation only, prepare the [Linux GPU host and current overlay](../integrations/robodojo/README.md), then replace the SSH destination and remote path below. Select **Connect Isaac Lab**. The GUI sends the default head and wrist pinhole cameras to the worker. No device ID or calibration files are needed.

```bash
uv run --locked --extra camera tron2-gui --studio-sources \
  --isaac-host user@gpu-box --isaac-root /srv/RoboDojo-TRON2 --isaac-task stack_bowls
```

Arm motion and mixed robot/simulation sessions require a compatible calibration bundle and its referenced files. Device-specific calibrations are not distributed with the project. The [source guide](studio-sources.md) covers calibrated RGB-D, top views and profiles. [Isaac Lab](isaac.md) requires a separate Linux simulation environment, assets and SSH access. Its default gripper model takes opening, speed and force settings and runs without firmware.

**Hardware motion is opt-in.** With motion enabled, some controls send commands immediately. The planner permits up to 6 cm of vertical finger overlap with the modeled table. Physical contact forces are unknown. Live point clouds, loose objects and payloads are outside automatic collision checking. Verify the scene, paths and emergency stop before operating hardware.

Use a separate environment from the original Pose Studio. The Python import namespace is shared.
