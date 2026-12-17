# Dual Sharpa Wave ROS 2

ROS 2 Jazzy package `dual_sharpa_wave` runs one process and one backend per hand.
Each hand has 22 joints in [canonical order](src/dual_sharpa_wave/joints.py). Angles
are in radians. The arm is controlled separately.

## Build

From the workspace root, with this repository under `src/dual_sharpa_wave_ros2`,
follow the [migration guide](docs/migration.md) first if upgrading a previous install.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select dual_sharpa_wave
source install/setup.bash
ros2 pkg executables dual_sharpa_wave
```

Use `--symlink-install` for a clean development build if desired. Source ROS and
`install/setup.bash` in every terminal. Keep all participants in the same isolated
ROS domain and stop other hand drivers before switching backends.

## Mock tests

In one terminal, start the software hands. The mock immediately echoes valid targets
and holds the last pose. It does not simulate dynamics, contact or SDK limits.

```bash
ros2 launch dual_sharpa_wave dual_sharpa.launch.py backend:=mock
```

In another terminal in the same domain, preview and then run a left index PIP
round trip on the mock. The default test uses a 0.05 rad cosine excursion at
0.25 Hz, with 100 commands per second.

```bash
ros2 run dual_sharpa_wave check_motion.py
ros2 run dual_sharpa_wave check_motion.py --execute
```

The controller prints the recording directory. Hardware checks, tactile captures
and waveforms default to the ignored `runs/` in this repository. Use
`SHARPA_RUN_DIR` to set an explicit root. For single-hand preview use
`ros2 launch dual_sharpa_wave single_sharpa.launch.py prefix:=right_ backend:=mock use_rviz:=true`.

For the full offline suite, stop the mock launch first. Tk and RViz need a display.
On a headless system with Xvfb installed, run from the workspace root.

```bash
SINGLE_SIDE_ROS_MOCK=1 LIBGL_ALWAYS_SOFTWARE=1 xvfb-run -a \
  colcon test --packages-select dual_sharpa_wave --return-code-on-test-failure
colcon test-result --test-result-base build/dual_sharpa_wave --verbose
```

## Read-only hardware check

Verify serial numbers in [MIT](config/dual_sharpa_mit.yaml) or
[Position](config/dual_sharpa_hardware.yaml) before connecting. Stop the mock,
GUI, other command publishers and any standalone SDK users. In the driver terminal
configure the SDK and explicitly select read-only mode.

```bash
export PYTHONPATH="/opt/sharpa-wave-sdk/python${PYTHONPATH:+:$PYTHONPATH}"
export LD_LIBRARY_PATH="/opt/sharpa-wave-sdk/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
ros2 launch dual_sharpa_wave dual_sharpa.launch.py backend:=sharpa_sdk read_only:=true
```

In a second terminal, inspect the running driver.

```bash
ros2 run dual_sharpa_wave check_hardware.py --side both --duration 10
ros2 topic echo /sharpa/left_hand/driver_status --once
```

Read-only disables command subscriptions and skips joint control configuration.
The SDK still opens ports, synchronizes clocks and can refresh the tactile board's
distributed-force setting. The checker itself only subscribes. See the
[hardware guide and frequency measurements](docs/hardware.md).

For [CUDA SDK 5.2.0 and experimental 180 Hz tactile](docs/hardware.md#cuda-tactile-experiment),
use a separate driver shell. Firmware 3.0.10 still needs the system SDK 5.0.10
for writable operation here. Restore the 30 Hz board settings after each experiment.

## First physical motion

**Writable startup configures control and can enable motors.** Stop the read-only
launch. Verify side, free space, physical stop and operator readiness. Use one
hand first. Keep the other hand's path clear as well. The operator starts the
writable launch in the SDK terminal.

```bash
ros2 launch dual_sharpa_wave single_sharpa.launch.py prefix:=left_ backend:=sharpa_sdk read_only:=false
```

Check `driver_status`, actual pose and configured mode. In the other terminal,
preview `ros2 run dual_sharpa_wave check_motion.py --side left`. Only the operator
should add `--execute` once the path is safe. Inspect the saved data before
increasing amplitude, rate or number of axes. An out-of-range start blocks a
waveform. Investigate the measured pose and see [recovery](docs/default_pose.md).

**Stopping a publisher, Ctrl+C, a timeout or SDK stop cannot serve as a physical
emergency stop.** MIT idle can retain motor power and the last target. The two
hands receive separate messages and cannot be stopped atomically.

## Control semantics

- [Hardware, topics, gains, timeouts and troubleshooting](docs/hardware.md)
- [Waveform options, recording and replay](docs/motion.md)
- [Default pose and MIT recovery](docs/default_pose.md)
- [Tactile viewer](docs/hardware.md#tactile-viewer) and [frame contract](docs/tactile_phase1a_contract.md)
- [Installation and Python import changes](docs/migration.md) and [models](third_party/sharpa_models/README.md)

## Code layout

The ROS package root contains `CMakeLists.txt`, `package.xml`, `action/`, `msg/`,
`srv/`, launch files, YAML configuration, URDF, RViz and model assets.
`script/` contains executable entry points and `test/` covers pure functions,
FakeSdk, DDS, launch and GUI behavior.

| Under `src/dual_sharpa_wave/` | Start here |
| --- | --- |
| Shared definitions | `joints.py`, `mit_gains.py`, `zero_trajectory.py`, `qos.py` |
| `driver/` | `hand_node.py` dispatches ROS callbacks, `gate.py` checks commands and samples, `sharpa_sdk_hand.py` owns the device |
| `motion/` | `client.py` handles readiness, `profiles.py` generates paths, `wave_control.py` runs them |
| `analysis/` | `hardware_check.py`, `recording.py`, `motion_check.py`, `report.py` |
| `tactile/` | Latest-frame cache, message contract, publisher, capture and viewer |
