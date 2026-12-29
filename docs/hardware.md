# Sharpa hardware and ROS interfaces

Use the [read-only walkthrough](../README.md#read-only-hardware-check) before
writable startup. With SDK 5.0.10.6, configure its Python and library paths
only for the hardware driver or the standalone settings reader.

## Launch and configuration

| Option | Behavior |
| --- | --- |
| `backend:=mock` | Default, no SDK. Uses [mock YAML](../config/dual_sharpa_wave.yaml) |
| `backend:=sharpa_sdk` | Writable by default. Selects [MIT](../config/dual_sharpa_mit.yaml) unless overridden |
| `control_mode:=position` | Selects [Position](../config/dual_sharpa_hardware.yaml) |
| `input_rate_hz:=30` | Rate of the command sender. Hardware configurations default to 30. See [interpolation](#target-interpolation). `0` writes each command directly |
| `config_file:=/absolute/path.yaml` | Uses the specified file. Explicit mode, rate and ratio overrides take precedence. Keep interpolation disabled for MIT |
| `mit_feedforward:=true` | Accepts velocity and torque feedforward in MIT. Off by default. See [command rules](#command-rules) |
| `friction_ff:=true` | Adds the friction torques from the YAML in MIT. Off by default. See [friction feedforward](#friction-feedforward) |
| `read_only:=true` | Suppresses motion subscription, mode, source, gains and coefficient writes. Set explicitly at launch |
| `hands:=left`, `right`, `both` | Dual launch selection. Single launch maps `prefix:=left_` or `right_` onto the same path |
| `use_rviz:=true` | Starts a model preview for the selected hands |
| `publish_rate_hz:=100` | Feedback timer frequency. Ordinary writes run in the command callback. MIT recovery is capped at 100 Hz |

Check serials against the physical sides. The lab configuration uses left
`CD52943BCD53` at `192.168.10.10` and right `C956943BC957` at `192.168.10.20`.
The driver checks device identity before joint control configuration, including
when `tactile_enabled` is false. Each selected hand needs a separate serial.
Starting a writable driver may enable motors before the first command.

## ROS interfaces

The prefix is `/sharpa/<side>_hand/`. Ordinary commands, feedback and status
use reliable, volatile delivery with depth 1.

| Relative name | Type | Meaning |
| --- | --- | --- |
| `joint_command` | `sensor_msgs/msg/JointState` | Full 22-axis target in radians. Absent on read-only drivers |
| `joint_states` | `sensor_msgs/msg/JointState` | Raw positions from one SDK `get_states()` snapshot in canonical order, stamped by ROS after the read |
| `driver_status` | `std_msgs/msg/String` | JSON heartbeat at 10 Hz in all modes. Includes session, state, reason, settings, counters and latest error. Hardware adds device, gains and sample metadata |
| `command_event` | `std_msgs/msg/String` | JSON per ordinary command when subscribed. Includes request stamp, requested values when valid, submitted values on success, completion times and error |
| `joint_sample` | `std_msgs/msg/String` | JSON per feedback publication when subscribed. Includes all positions, SDK-reported velocity and torque when available (uncalibrated), SDK sequence, device and host timestamps, read duration and packet counts |
| `control_state` | `std_msgs/msg/String` | Existing transient-local MIT limit state |
| `recover_default` | `dual_sharpa_wave/action/RecoverDefault` | Driver-owned MIT default pose, using `recovery_heartbeat`. See [recovery](default_pose.md) |
| `mit_gains` | `dual_sharpa_wave/srv/MitGains` | Read, apply, cancel or query MIT gains in canonical order |

The last three interfaces require writable hardware MIT. A waiting hand may be
`ready` before any command. Ordinary clients also allow `active`, require a
fresh heartbeat within 0.5 s and check feedback and subscription availability.
A separate hand process handles each side. Paired tests stop advancing on a
detected refusal or lost acknowledgement. There is no two-device transaction.

## Command rules

- Send 22 finite positions with canonical names or omit all names for canonical
  order. By default MIT requires empty velocity and effort, and the driver sends
  zero desired velocity and feedforward torque.
- `mit_feedforward:=true` accepts `velocity` in rad/s and `effort` in Nm for MIT.
  Each is empty or has 22 values in the same order as the positions. Velocities
  above the URDF limit or torques above `mit_max_torque_ff` (default 0.1 Nm per
  joint) reject the whole command. The first command after takeover is sent
  without feedforward. The driver clears it when the stream goes idle and before
  a normal stop. A killed process or lost network can leave the last bounded
  feedforward active.
- **Both hardware modes reject a whole ordinary command outside URDF limits.**
  Numerical noise within 1e-7 rad snaps to the boundary. Measured feedback
  remains raw. First MIT acquisition uses the measured pose clipped to the
  model after checking the request is within 0.1 rad. The dedicated inward
  recovery has its own rules.
- With `input_rate_hz:=0`, the provisional `max_step_rad` of 0.1 caps each axis. Its remaining allowance
  refills at the URDF velocity up to that cap. Rejected commands never earn
  ownership or reset the idle timer. These limits apply to targets and cannot
  guarantee physical velocity or contact safety.
- Stamp commands in the driver's ROS clock domain. Maximum age defaults to
  0.2 s (`command_max_age_sec`), future tolerance to 50 ms. Duplicate and
  regressing stamps are rejected. With an empty stamp the hardware subscriber
  requires a usable DDS source timestamp. Synchronize host clocks.
- Jazzy lacks the sender GID in the message callback here. Hardware therefore
  requires exactly one discovered publisher per command topic and uses its
  endpoint ID until idle. Close idle GUI publishers before switching tools.
  Discovery cannot exclude direct SDK clients or guarantee atomic handover.
- MIT idle after 0.5 s leaves feedback active and retains the last target.
  The next command reacquires measured positions. Position defaults to zero
  timeout, retaining the session with a fresh step reference after a 0.5 s gap.
  A positive Position timeout closes and latches the session after command loss.
- SDK feedback older than `feedback_timeout_sec` (default 0.1 s), a frozen
  packet counter past that interval, a regressing sequence or an SDK read/write
  failure faults the session. A 16-bit wrap is accepted. Investigate the cause
  before restarting. Raw angle equality alone never detects a freeze.

## Target interpolation

With `input_rate_hz` above 0, a thread sends linearly interpolated targets at
`stream_rate_hz` (500). The device reports states at the same rate.

- A target is reached one input period plus `stream_allowance_sec` (5 ms) after
  its header stamp, about 38 ms at 30 Hz. Stamping removes transport jitter
  from the path. A faster sender keeps this delay. A slower one makes the hand
  stop at every target, so set the sender's actual rate.
- A late or missing target holds the last one. The path never extrapolates.
- MIT also receives the slope as target velocity. Commands must leave `velocity`
  empty. Position uses positions only, without the SDK's own interpolation. The
  `interpolation` setting applies only with `input_rate_hz:=0`.
- Each joint moves at most `max_target_speed` (5 rad/s, or the URDF limit if lower).
  A target more than `max_target_jump_rad` (0.5) from the previous one is rejected.
  These replace `max_step_rad`. The first target must be within 0.1 rad of the
  measured pose in both modes.
- `joint_sample` adds the target sent last as `command`, `command_velocity` and
  `command_torque`. `driver_status` reports loop timing under `stream`.
- [interpolator.py](../src/dual_sharpa_wave/driver/interpolator.py) needs no ROS or
  SDK, so a simulation can apply the same path.

## Friction feedforward

In MIT with interpolation, the driver can add a constant torque along each joint's
direction of travel. It uses only the target, never the measured pose, so it
cannot start an oscillation by itself. `mit_feedforward` is not needed.

| Parameter | Default | Meaning |
| --- | --- | --- |
| `friction_ff.enabled` | `false` | Turns the torque on |
| `friction_ff.reversal_travel_deg` | 0.5 | Degrees the target must move back before the torque has fully reversed. Raise it for a jittery sender |
| `friction_ff.<joint>.positive` | 0 | Torque in Nm while the position increases, such as `friction_ff.index_PIP.positive` |
| `friction_ff.<joint>.negative` | 0 | Torque magnitude in Nm while the position decreases |

Set them in the [MIT YAML](../config/dual_sharpa_mit.yaml) or while the driver runs:

```bash
ros2 param set /sharpa/left_hand/hand_node friction_ff.enabled true
ros2 param set /sharpa/left_hand/hand_node friction_ff.index_PIP.negative 0.07
```

- Changes apply at once, also to a held target, and are lost when the driver stops.
  All other driver parameters are fixed at startup. Gains have their own service.
- A torque above `mit_max_torque_ff` is refused. The sum with torque from the
  commands is limited to the same value.
- Keep each torque below the measured friction. Above it the finger can creep.
- A target at rest keeps its torque, which also adds to a contact force. It is
  cleared when the command stream goes idle.
- `driver_status` lists the active values under `settings.friction_ff`. The total
  torque sent is `command_torque` in `joint_sample`.

## Gains and troubleshooting

Writable MIT applies fixed [baseline gains](../src/dual_sharpa_wave/mit_gains.py)
scaled by `mit_kp_ratio` and `mit_kd_ratio` (both 0.6 by default) when needed.
Ratios of 1.0 refer to the original baseline. For stationary tuning, stop motion,
wait for idle and run `ros2 run dual_sharpa_wave adjust_mit_gains_gui.py --side left`.
Read the device before editing. Apply uses two verified steps on a 200 ms timer.
A synchronous call can block callbacks for about 300 ms. STATUS uses cached
data. The standalone `read_mit_settings.py --serial SERIAL` opens its own SDK
connection and should only run with that driver's session stopped.

| Status | What to check |
| --- | --- |
| `read_only` | Feedback only. Review the actual `device.mode` separately from configured `settings.control_mode` |
| `limit_locked` | Measured MIT excursion exceeds the model by over 5°. Inspect the cause and [recovery procedure](default_pose.md) |
| `recovering` or `adjusting` | Motion, recovery and tuning are mutually exclusive. Wait for the current operation to finish |
| `unknown_gains` | Verify a fresh device gain read before motion |
| `faulted` | Inspect reason, network, device clock and SDK logs. The session remains closed |
| Missing heartbeat or rejected target | Check ROS domain, process count, endpoint discovery, clock, target limits and `last_error`. Reload the pose before resuming |

## Tactile viewer

With the read-only driver running and tactile enabled, run
`ros2 run dual_sharpa_wave tactile_viewer.py`. The viewer displays raw,
deformation and force-magnitude images. Use `--force-max 15` to change the scale.
Press Esc or q to exit the viewer. For a bounded capture run
`ros2 run dual_sharpa_wave capture_tactile_frames.py --side both --duration 10`.
An optional `--output` selects a new file.

The [frame contract](tactile_phase1a_contract.md) preserves the legacy outputs.
See the [baseline](tactile_phase1a_baseline_validation_2026-11-11.md),
[validation](tactile_phase1a_validation.md) and [preview](images/tactile_live_2026-09-29.png).
Observed CONTACT_POINT was missing. F6 units and contact response remain
unverified. The SDK can refresh distributed-force settings during tactile
initialization even in read-only mode.

## CUDA tactile experiment

Use **5.0.10.6 for control** on these W01 hands. CUDA SDK 5.2.0.31 reports
a minimum firmware of 3.2.0, recommends 5.0.10 for our 3.0.10 firmware and
falls back to legacy time synchronization. The driver rejects writable
startup for this mismatched pair. The experimental profile always requires
read-only operation.

The [vendor CUDA package](https://github.com/sharpa-robotics/sharpa-wave-sdk/releases/tag/v5.2.0)
conflicts with the system SDK. The lab installation uses `dpkg-deb -x` in
`~/.local/opt/sharpa-wave-sdk-cuda-5.2.0`. The SDK lives under
`opt/sharpa-wave-sdk` there. Runtime packages were extracted under `deps`.
The local `packages/SHA256SUMS` covers all seven archives. They include
NVIDIA CUDA runtime 13.2.86, TensorRT and ONNX parser 10.16.1.11 for CUDA
13.2, Ubuntu Jammy OpenCV core/imgproc 4.5.4 and TBB 2020.3. Keep these
libraries local to the driver shell.

After sourcing ROS and this workspace in a clean terminal, stop any previous
driver and check hand identities. Use the same isolated ROS domain in the
checker terminal. For one hand add `hands:=left` to both launches and use
`--side left` for the checker.

```bash
source ~/.local/opt/sharpa-wave-sdk-cuda-5.2.0/activate.bash
ros2 launch dual_sharpa_wave dual_sharpa.launch.py backend:=sharpa_sdk read_only:=true tactile_cuda_180:=true
```

From the checker terminal run `ros2 run dual_sharpa_wave check_hardware.py --side both --duration 10`.
The JSON lists per-finger receipt rates, callback rates estimated from receipt
sequence and monotonic time, maximum ROS gaps and cache counters. For the
180 Hz profile the checker flags rates below 162 Hz (a 90% screening threshold)
and missing or invalid F6 or distributed force. The two 180 Hz settings are
the requested sensor rate and the ROS cache drain rate. The joint timer is
independent.

**Restore board settings even after an interrupted run.** Read-only skips
joint control writes. The SDK still sets tactile FPS and inference location
and may refresh distributed force. These settings can persist after disconnect.
Stop the high-rate launch, then in the same CUDA shell run

```bash
ros2 launch dual_sharpa_wave dual_sharpa.launch.py backend:=sharpa_sdk read_only:=true tactile_cuda_180:=false
```

Run the checker again. Verify `status.device.tactile_fps=30` and
`infer_from_device=true` for both hands before stopping the driver. The CUDA
adapter explicitly supplies the SDK's board JSON and checks all five channels.
Disabling tactile skips initialization and cannot restore the board settings.
Close the CUDA shell to return to the system SDK in a fresh terminal.

On 2026-12-17 a 10 s dual-hand check with host inference received **86.9–95.6 Hz
per finger** at ROS and 100 Hz joint feedback on each hand. The highest
tactile gap was 61 ms. The shared AX88179 adapter negotiated 1000 Mb/s
Ethernet but only 480 Mb/s over USB, with about 350 Mb/s received. Retest
with a SuperSpeed USB link or native Ethernet before drawing conclusions about
the hand or GPU limit. No motion was tested with 5.2.0.

## Read-only frequency measurements

On 2026-12-17 both hands reported firmware 3.0.10 and MIT, SDK build 5.0.10.6.
Each row below uses one 10-second checker invocation including DDS discovery.
The driver ran in read-only mode. With tactile enabled the publication setting
was 30 Hz. Each side's ROS receipt rate rounded to its requested rate.
Fresh rates count changes in the sampled SDK sequence over host receive time.
Gaps are the maximum subscriber interval in ms.

| Hands | Tactile | Requested Hz | Fresh left Hz | Fresh right Hz | Max gap left / right ms |
| --- | --- | ---: | ---: | ---: | ---: |
| left | off | 100 | 99.9 | — | 10.1 / — |
| left | off | 250 | 240.8 | — | 7.4 / — |
| left | off | 500 | 376.7 | — | 3.3 / — |
| left | on | 100 | 100.0 | — | 11.1 / — |
| left | on | 250 | 238.7 | — | 5.1 / — |
| left | on | 500 | 389.6 | — | 3.0 / — |
| both | off | 100 | 100.0 | 99.8 | 10.1 / 10.7 |
| both | off | 250 | 235.1 | 230.9 | 4.4 / 4.2 |
| both | off | 500 | 405.0 | 378.8 | 2.3 / 2.2 |
| both | on | 100 | 100.0 | 99.6 | 10.6 / 10.6 |
| both | on | 250 | 233.2 | 227.3 | 4.9 / 4.8 |
| both | on | 500 | 374.8 | 413.3 | 3.7 / 3.0 |

The [W01 manual](https://sharpa-robotics.github.io/sharpa-docs/?lang=zh-CN#2-performance)
lists 500 Hz control. Repeated polls can see the same packet. Counter jumps
under downsampling alone cannot measure loss. This short run did not measure
sustained command throughput, tracking bandwidth or Position mode. Keep the
100 Hz default. For reproduction, copy the hardware YAML into `runs/`, set
`read_only: true` and `tactile_enabled` on each selected node, then use
`config_file`, `hands`, `publish_rate_hz` and explicit `read_only:=true`.
Run `check_hardware.py` for the matching sides. A longer baseline should use
three 60-second repeats after warm-up. Keep raw summaries and launch logs.
