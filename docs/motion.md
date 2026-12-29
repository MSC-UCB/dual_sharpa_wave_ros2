# Motion checks and recording

Use the [mock walkthrough](../README.md#mock-tests) first. The ROS driver is the
only process that opens the device. Close the GUI before running another sender,
even if its sending buttons are off.

## Select the command

`check_motion.py` previews options without starting ROS. Executing requires
`--execute`. The default is one positive cosine round trip on the left index PIP.
The 0.05 rad amplitude is about 2.86°. Use joint suffixes without a side prefix.

```bash
ros2 run dual_sharpa_wave check_motion.py --side left --axes index_PIP \
  --profile cosine --amplitude 0.05 --frequency 0.25 --cycles 1 --rate 100
```

Choose `--side left`, `right` or `both`. With several axes the tool moves one
same-name joint per selected hand at a time. It checks the starting pose and
full excursion against the URDF, sends the starting pose and waits for both
initial writes when paired. It returns to the baseline between axes. The default
hold is 0.25 s continuously within 0.02 rad on all axes, with a 10 s timeout.
Sines ramp in and out and require space in both directions. A step deliberately
changes the reference abruptly and must fit the hardware step budget.

With a driver started with `mit_feedforward:=true`, `--velocity-ff` adds the
target velocity. `--friction-ff 0.04` adds a constant torque in Nm along the
target velocity, smoothed near zero by `--friction-speed` (rad/s). Keep it below
the measured friction. Neither works with a step profile. The driver can add
friction torque itself, see [friction feedforward](hardware.md#friction-feedforward).

**These older entry points send immediately.** They default to both hands.
The following examples are for mock testing from the workspace root.

```bash
ros2 run dual_sharpa_wave sine_control.py --side left --axes index_MCP_FE --amplitude 0.05
ros2 run dual_sharpa_wave step_control.py --axes index_PIP --step-size 0.05 --high-seconds 1
python3 src/dual_sharpa_wave_ros2/script/sharpa_wave_example.py --cycles 1 --range-scale 0.5
```

The source example blends from measured positions to the example range over
two seconds, holds skipped axes at their starting values and blends back.
Range scaling changes the oscillation around each midpoint. The midpoint itself
can still be far from the starting pose.

For interactive control use `ros2 run dual_sharpa_wave gui_control.py`.
Each panel waits for a live hand. Load the current pose and use Start Sending.
A lost connection clears pending targets. After rejection, review the reason
and use Load Current Pose before restarting.

## Read the result

Each waveform run prints a new directory under the repository's ignored `runs/`.
Set `SHARPA_RUN_DIR` when using an installation without its source checkout.

| File | Contents |
| --- | --- |
| `run.json` | Options, sides, axis indices, Git HEAD when available, initial driver snapshots including settings and hardware readbacks, completion reason |
| `events.jsonl` | Full 22-axis targets, write results and measured feedback with timestamps. Rejected writes include an error and no submitted positions |
| `summary.json` | Per-side counts, rates, gap percentiles, directional excursions, tracking errors, return hold and drift |
| `motion.png` | Selected axes plotted after publishing stops, when samples exist |

Replay either a directory or an old `index_pip.csv` from the repository root.

```bash
ros2 run dual_sharpa_wave check_motion.py --replay runs/"$directory"
ros2 run dual_sharpa_wave check_motion.py --replay runs/"$directory"/index_pip.csv
```

Set `directory` to the recorded name before running either command. Legacy CSV computes peak error,
RMSE and final offset in degrees from `cmd` and `pos` in radians. Its `ok` is
null because write confirmation and the other axes were never recorded.

A successful SDK return confirms submission only. ROS command stamps correlate
targets and writes. Feedback is compared with the latest preceding ROS target.
Write intervals use the driver's monotonic completion time. Gap arrays list
p50, p95, p99 and maximum in ms. Late intervals exceed 1.5 requested periods.
These are host-side measurements. The driver and recorder must share synchronized
ROS time. Recording and plotting consume resources, and events are also held
in memory during a finite run.

The acceptance check is a preliminary free-space screen. Each requested direction
must produce at least 20% of its excursion during movement. A constant reading,
missing or unmatched write, rejection, feedback gap over 200 ms, non-selected
joint drift over 3°, failure to settle, interruption or incomplete side fails
the run. The controller stops advancing both sides on detected errors, with
a 200 ms watchdog for missing acknowledgements and recorded feedback. Commands
already submitted may still take effect. Exit codes are 0 for completion with
a passing screen, 1 for failure and 130 for interruption during motion.
Preview and legacy replay return 0 when the requested operation succeeds.
These thresholds need validation on each hand and mode. They do not certify
tracking accuracy, contact safety or a sustained write rate.
