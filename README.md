# RGT Fight: joint choreography

Author twelve-joint NEX10/UR20 poses in a Foxglove table, preview drafts and scrub
the shared timeline, then export cubics for standalone mock playback. All new
packages and extension code live in this repository. Existing cell calibration,
robot descriptions, scene and meshes are reused without modification.

## Build and install

Run ROS and Node commands inside `ros2_jazzy`. From the host:

```zsh
distrobox enter --no-tty --name ros2_jazzy -- zsh -c '
  set -e
  source /opt/ros/jazzy/setup.zsh
  cd /home/alex/ros2_ws
  colcon build --symlink-install --packages-up-to rgt_choreography
  cd src/rgt_fight/foxglove-extension
  npm ci
  npm run typecheck
  npm test
  npm run package
'
```

The installable panel is `foxglove-extension/rgt.rgt-choreography-0.1.0.foxe`.
Drag it onto an open Foxglove visualization in the desktop or web app. Foxglove
currently requires a developer seat for local extensions. See
[Foxglove extensions](https://docs.foxglove.dev/docs/extensions) and
[local installation](https://docs.foxglove.dev/docs/extensions/local-development).

For the remaining commands, enter the container and source both setups **in each
terminal**:

```zsh
distrobox enter --name ros2_jazzy -- zsh
source /opt/ros/jazzy/setup.zsh
cd /home/alex/ros2_ws
source install/setup.zsh
```

## Editor workflow

```zsh
ros2 launch rgt_choreography editor.launch.py
```

This starts two mock controller managers, two robot state publishers, RGT scene
publication, the choreography backend and Foxglove Bridge on port 8765. Connect
Foxglove to `ws://localhost:8765`, import
`rgt_choreography/layouts/Choreography.json`, and click **Connect / restore project**.
The layout retains the current cell layout's 3D camera, robot layers and scene.
You can also add **RGT Choreography** beside your existing 3D panel.

If a bridge is already running, use `bridge:=false`; it needs the `services`,
`clientPublish` and `assets` capabilities. Alternatively set `bridge_port:=8766`
and connect to port 8766. The bundled bridge allows choreography services and
the preview topic, and serves existing `package://` robot/scene meshes.

1. Wait for **Ready · paused**. The backend verifies both forwarding controllers,
   their claimed joint interfaces, active `mock_components/GenericSystem`
   hardware, joint feedback, scene publication, and saber transforms. Blue is
   attached to `nex10_tc_connector`; red to `ur20_tc_connector` through the existing
   ownership override service.
2. Move the twelve sliders or edit angles in degrees. These preview a **draft**
   without changing saved keys. URDF position limits apply; angles do not wrap.
3. Set a nonnegative timestamp, optional label and **Stop here**, then explicitly
   **Add keyframe** or **Update keyframe**. Keys sort by time; duplicate timestamps
   are rejected. Selecting a row recalls its pose and pauses the timeline.
   **Duplicate** puts a copy one second after the final key. Delete keeps at least
   one key. Undo/redo restores saved project edits and their draft poses.
4. Scrub, play/pause, reset, or set any finite positive speed. Scrubbing and editing
   pause playback. Edits during playback start from the exact pose acknowledged by
   the pause service. Endpoints and stop keys have zero tangent; identical poses
   create holds. Playback holds the exact final pose. One key is a static pose.
5. **Download project** saves authoring JSON; **Import project** reopens it.
   Foxglove panel state autosaves keys, selection and unsaved draft. After reopening
   the layout, click **Connect / restore project**. Save draft changes explicitly
   before exporting: playback includes saved keys only.
6. **Export playback** downloads compiled coefficients for standalone playback.

The supplied `rgt_choreography/examples/saber_exchange.project.json` and matching
playback file provide a three-second exchange and hold. Files record hashes of
this checkout's cell config and expanded scene URDF. After changing the scene,
create a new project from live metadata; mismatched scenes are rejected.

## Standalone playback

### Check velocity and acceleration limits

In the sourced container, check a compiled playback file with the same speed
factor you intend to play it at:

```zsh
ros2 run rgt_choreography check_playback FILE --speed 1.0
```

The checker reads the installed `ur_bringup` and `ynx_bringup` joint limit YAML,
using the configured values before the Servo scaling workaround. It finds the
peaks over each complete cubic and reports the worst violation for each joint
and quantity, with the segment and timestamp in the file. Exit codes are `0`
for within limits, `1` for an exceeded limit and `2` for an input error, such
as a velocity jump with undefined acceleration. No ROS nodes need to be running.

The result covers the authored curve. Homing, first-pose moves, other hooks,
collisions and controller behavior are outside the check.

### Direct playback with custom hooks

With the UR20 and NEX10 trajectory controllers already running, use
`ros2 run rgt_choreography play_simple FILE`. It reads compiled playback JSON
and sends both controllers goals with a common start time. It uses the same
action endpoints for mock and physical hardware, with no scene or hardware
preflight. Start both robots at the file's initial pose before sending a timed
trajectory, or move them there in the before hook.

To customize the sequence, pass `--hooks /absolute/path/to/hooks.py`. Define
either or both functions in that file. By default there is no setup or cleanup
motion. The after hook runs only after both controllers report success.

```python
def before_playback(node, playback):
    node.get_logger().info('Starting playback')
    # Add setup here, such as a Home service call or first-pose move.
    # For asynchronous ROS calls, spin the node until the operation finishes.

def after_playback(node, playback):
    node.get_logger().info('Both controllers completed playback')
    # Add any return-to-home motion here.
```

`node` is the running `rclpy` node and `playback` is the decoded JSON. Pass
`--speed FACTOR` to scale the file's timing. Controller rejection or failure
ends the run and requests cancellation of any remaining goal.

### Existing UR20 and NEX10 mock launches

Run these in separate sourced `ros2_jazzy` terminals. The script arguments select
mock hardware for both robots and disable the external NEX10 force sensor.

```zsh
zsh /home/alex/rgt_desk/process_scripts/ur20.sh true
zsh /home/alex/rgt_desk/process_scripts/nex10.sh true false
ros2 run rgt_manager rgt_manager
```

If RGT Manager is already running with the same mock cell, use that instance.
Start the player in a fourth sourced terminal:

```zsh
ros2 run rgt_choreography play \
  /home/alex/ros2_ws/src/rgt_fight/rgt_choreography/examples/saber_exchange.playback.json \
  --speed 1.0
```

The default trajectory mode reads the live mock descriptions and verifies both controllers'
hardware type and claimed joints before making changes. It overrides the blue
saber to NEX10 and the red saber to UR20, verifies their TF parents, calls both
robot managers' Home services, and moves both robots to the file's first pose.
It then sends position and velocity waypoints with a common start time to the
two `joint_trajectory_controller/follow_joint_trajectory` actions. On success it
homes both robots again and exits. On a trajectory failure or Ctrl+C it cancels
outstanding goals and skips final homing. A Home service already in progress is
managed by MoveIt and cannot be canceled by this player.

Keep other motion clients idle during playback. The player detects competing
trajectory goals and topic commands, but the existing controllers do not offer
an exclusive ownership interface. This mode is for mock hardware only.

### Dedicated forwarding-controller scene

Stop the editor launch before starting another mode. For an entire headless cell:

```zsh
ros2 launch rgt_choreography playback.launch.py \
  file:=/home/alex/ros2_ws/src/rgt_fight/rgt_choreography/examples/saber_exchange.playback.json \
  speed:=1.0
```

Playback launch selects `--mode forward`, defaults to `bridge:=false`, and starts one command producer. It
remains running at the final pose until Ctrl+C. To use an existing mock scene,
start this in one terminal:

```zsh
ros2 launch rgt_choreography mock_scene.launch.py bridge:=false
```

Then, in another sourced container terminal:

```zsh
ros2 run rgt_choreography play \
  /home/alex/ros2_ws/src/rgt_fight/rgt_choreography/examples/saber_exchange.playback.json \
  --mode forward --speed 1.0
```

`play` accepts **compiled playback JSON**. It shares the editor's evaluator,
transport and controller-output code, and needs no Foxglove client or bridge.
It publishes the first pose before advancing time. Controller or scene loss
pauses both robots and reports a status error; reconnecting never automatically
resumes. Restart standalone playback after a loss. Pause/exit holds the last mock
position. A per-ROS-domain process lock rejects a second editor/player in the
container; another forwarding-command publisher also prevents output.

Launches always request mock hardware, disable the external FT sensor, and load
only joint-state broadcasters and
[position forwarding controllers](https://control.ros.org/jazzy/doc/ros2_controllers/forward_command_controller/doc/userdoc.html).
They start no MoveIt, robot manager or Servo. This visual workflow checks joint
position limits; it does not evaluate velocity, acceleration, collision or contact
constraints.

## Interfaces and files

`rgt_choreography_interfaces` is separate so this repository adds no definitions
to the existing `rgt_interfaces` package.

| Endpoint under `/rgt_choreography/` | Type / role |
| --- | --- |
| `get_metadata` | `Project`: empty `json`; names, URDF bounds, initial positions, scene identity |
| `get_project` | `Project`: empty `json`; saved project |
| `load_project` | `Project`: project in `json`; acknowledged validated replacement |
| `export_animation` | `Project`: empty `json`; compiled playback JSON |
| `transport` | `Transport`: `play`, `pause`, `seek`, `reset`, `speed`; value in seconds or factor; returns exact status |
| `preview_pose` | `PreviewPose`: acknowledged complete `JointState` preview |
| `preview` | `sensor_msgs/JointState`: latest-value input, depth 1, unique joint names |
| `status` | `Status` at 20 Hz: ready, playing, playhead, duration, speed, error, commanded joints, revision |

Services return `success` and readable `error`; project services also return
`json`. Topic validation errors appear in status. One 250 Hz steady timer
publishes ordered `Float64MultiArray` commands on
`/<robot>/forward_position_controller/commands`. Both use the same monotonic
animation time. Delayed callbacks skip ahead without accumulating drift. Health
is polled every 250 ms with a one-second freshness deadline. Python/Linux timing
is not hard realtime.

Both formats use `version: 1`, ordered robot/joint identities and a `scene` object
with package/config/URDF references, SHA-256 hashes and attachment mapping.

- `rgt-choreography-project`: `keyframes` contain `time`, optional `label`, boolean
  `stop`, and complete joint-name-to-radians `positions`. Times are nonnegative,
  ordered and unique. A first time greater than zero creates a leading hold.
- `rgt-choreography-playback`: `duration`, `initial_pose`, `final_pose` and
  contiguous `segments`. Each segment has `start`, `end`, and `coefficients` per
  joint `[a,b,c,d]`, evaluated as `a + b*u + c*u² + d*u³` for
  `u=(t-start)/(end-start)`. Playback never recomputes tangents.

PCHIP uses weighted harmonic interior tangents and zero endpoint/stop tangents.
Validation checks versions, mappings, scenes, finite values, complete poses,
times, cubics, continuity, and position bounds including interior derivative-root
extrema. Invalid loads leave the previous project and transport intact.

## Verification

After building and sourcing the overlay inside the container:

```zsh
colcon test --packages-select rgt_choreography rgt_choreography_interfaces \
  --return-code-on-test-failure
colcon test-result --verbose
cd /home/alex/ros2_ws/src/rgt_fight/foxglove-extension
npm run typecheck
npm test
npm run package
```

Unit tests cover interpolation, holds, rotations, extrema, compiled equivalence,
transport, readiness, drafts, CRUD, undo/redo, autosave, files and error display.
For explicit live checks, launch the editor and run from the workspace root:

```zsh
python3 src/rgt_fight/rgt_choreography/test/integration_workflow.py
cd src/rgt_fight/foxglove-extension
node test/bridge-smoke.mjs ws://127.0.0.1:8765
```

The live workflow verifies scrub feedback, save/reopen/export, temporarily
deactivates and restores the mock NEX10 forwarding controller, checks that
reconnection stays paused, and verifies the final pose and saber TF. These checks
are never automatically collected by colcon. The bridge check exercises service
discovery, actual CDR calls/status and JointState client publication.

For standalone verification, start this probe **before** the player in another
sourced container terminal, then start the scene/player:

```zsh
python3 src/rgt_fight/rgt_choreography/test/integration_workflow.py \
  --verify-playback src/rgt_fight/rgt_choreography/examples/saber_exchange.playback.json
```

With both existing mock bringups and RGT Manager running, the trajectory probe
runs the example itself and checks both controllers' feedback, final home poses,
and saber transforms:

```zsh
python3 src/rgt_fight/rgt_choreography/test/integration_trajectory.py
```

`rgt_choreography/` is the Python ROS package;
`rgt_choreography_interfaces/` defines generated interfaces;
`foxglove-extension/` contains the React panel and installable `.foxe`.
