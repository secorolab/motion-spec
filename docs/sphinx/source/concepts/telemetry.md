# Telemetry: the frame log

Every control cycle the program records one **frame**: the state it was in,
every constraint it evaluated, every value it computed, and how long the cycle
took. The frames of a run are its frame log,
`runs/<run-id>/logs/frame_log.pb`.

The log is the record of a run. Diagnose from it first; there is no need to add
print statements to generated code for values the log already has.

## What the log contains

The log is a sequence of records, in this order:

1. **Header.** How to read the frames: the names of the states, events,
   motions, controllers, monitors and quantities; the constants of the model
   (gains, thresholds, tolerances); the platform; the nominal period.
2. **Sampling**, when the scene draws positions: the seed and every draw.
3. **One frame per control cycle.**
4. **Health.** Written last: how many frames were attempted, written and
   dropped.

The header is fixed at generation and kept as
`generated/contract/frame_log_header.pb`. Its `schema hash` ties a log to the
generation that can decode it.

Frames are handed to a writer thread through a buffer of 8192 frames. If the
buffer is ever full a frame is dropped and counted; the control loop never
waits for the disk.

## One frame

`motion-spec replay --jsonl RUN` prints each frame as one JSON object. This is
a frame from a recorded run of [example 01](../reference/examples.md#01-pick-and-place),
shortened:

```json
{"t": 10.847, "step": 10847, "fsm_state": 3, "active_motion": 2, "last_event": 3,
 "timing": {"wall_ns": 1795525124888880677, "period_ns": 1037614, "compute_ns": 870},
 "constraints": [{"active": 1, "error": -0.0025, "output": -0.0493, "satisfied": 1,
                  "sat_t": 6.814, "measured": 0.0376, "setpoint": 0.0351}],
 "monitors": [{"active": 1, "value": 0.0, "satisfied": 1, "sat_t": 6.96},
              {"active": 1, "value": 0.00999, "satisfied": 1, "sat_t": 10.847}],
 "quantities": {"arm_solver_handler_home_q_joint_1": -0.0711,
                "arm_solver_handler_home_qd_joint_1": 0.2743,
                "arm_solver_handler_home_tau_cmd_joint_1": -0.1121,
                "clock_time_s": 10.847, "dt_measured_s": 0.001},
 "triggers": [{"kind": 1, "idx": 3, "fsm_state": 3, "t": 10.847}],
 "poses": [{"px": 0.5072, "py": 0.0000455, "pz": 0.267,
            "qx": 0.672, "qy": 0.7376, "qz": -0.000035, "qw": 0.0656}],
 "twists": [{"lx": -0.0268, "ly": -0.00035, "lz": -0.0263, "ax": 0.345, "ay": 0.344, "az": -0.344}],
 "wrenches": [], "devices": {}}
```

`t`, `step`
: Time in seconds on the run's clock, and the cycle number.

`fsm_state`, `active_motion`
: Index of the state and of the motion that ran. `-1` means no motion.

`last_event`, `triggers`
: The most recent event; `triggers` lists the events fired in this cycle, each
  with its time.

`timing`
: `period_ns` is the time since the previous frame. `compute_ns` is the time
  the cycle spent computing: control, coordination, ROS and telemetry, without
  the wait for the next cycle. `wall_ns` is the wall clock. The frame above is
  from an older recording, in which `compute_ns` covered only the telemetry.

`constraints`
: One entry per controller of the active motion: its `error`, its `output`,
  whether the constraint is `satisfied`, since when (`sat_t`), and the
  `measured` and `setpoint` values.

`monitors`
: One entry per monitor of the active motion: the `value` it watches, whether it
  is `satisfied`, and since when.

`quantities`
: Every scalar the active motion wrote in this cycle, by name: joint positions
  (`_q_`), velocities (`_qd_`), accelerations (`_qdd_`), torques (`_tau_ctrl_`,
  `_tau_cmd_`), controller errors and integrals, the clock. A `log-only` solver's
  results are under its own name.

`poses`, `twists`, `wrenches`
: Spatial quantities: position and quaternion, linear and angular velocity,
  force and torque.

`devices`
: On hardware, the health of each device read.

## Read indices and slots

Three things about a frame are easy to misread:

- `fsm_state`, `active_motion` and event indices are numbers. Their names are in
  the header.
- `constraints` and `monitors` are positional: entry *i* belongs to controller
  or monitor *i* of the **active motion**, so the same position means something
  else in another state.
- `quantities` holds only what the active motion wrote. A value of exactly zero
  is not stored and reads back as `0.0`. A pose the motion does not write is
  `null`.

The cycle in which a state is entered still reports the motion it is leaving;
the new motion runs from the next cycle.

To get the names, read the header in Python:

```python
from pathlib import Path
from motion_spec.telemetry import frame_log_pb

header = frame_log_pb.read_contract(Path("runs/first/logs/frame_log.pb")).header
print([state.id for state in header.fsm_states])
print([(motion.index, motion.id) for motion in header.motions])
print([controller.constraint_id for controller in header.motions[2].controllers])
```

```text
['S_START', 'S_WAIT', 'S_HOME', 'S_PICK_ABOVE', 'S_PICK', 'S_GRASP', 'S_LIFT', 'S_PLACE_ABOVE', 'S_PLACE', 'S_OPEN', 'S_RETREAT', 'S_DONE', 'S_RECOVER']
[(0, 'handler_home'), (1, 'handler_wait'), (2, 'handler_pick_above'), ...]
['pick_above_while_follow_tan', 'pick_above_while_follow_lat', 'pick_above_while_follow_lat', 'pick_above_while_follow_ori', 'pick_above_while_follow_ori', 'pick_above_while_follow_ori', 'pick_above_while_hold_elbow_angle']
```

A constraint that is controlled on several axes has one controller entry per
axis: `follow-lat` has two, `follow-ori` three.

## Watch and steer a live run

While a program runs it also publishes its latest frame in shared memory. The
[dashboard](../reference/cli.md#dashboard) reads it to plot a run as it happens.

A simulated run can be paused, stepped and paced from another terminal:

```bash
motion-spec control "$GENERATION/runs/first" pause
motion-spec control "$GENERATION/runs/first" step 100
motion-spec control "$GENERATION/runs/first" speed 0.5
motion-spec control "$GENERATION/runs/first" resume
```

A paused run does nothing at all: no state machine step, no control, no frame.
Pausing in the MuJoCo window does the same.
On hardware these controls do not exist.

Next: [Inspect a run](../tutorials/inspect.md) applies all of this to one
recorded run.
