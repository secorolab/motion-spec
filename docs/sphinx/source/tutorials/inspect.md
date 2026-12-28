# 7. Inspect a run

**Goal:** decide from the record whether a run did what the model says, not
only whether it reached its end state.

The outputs on this page come from one recorded run of
[example 01](../reference/examples.md#01-pick-and-place). Yours will
differ in numbers; a few event names differ too, because that run was recorded
with an earlier version of the model. Set the run directory first:

```bash
RUN="$MOTION_SPEC_GEN/latest/runs/first"
```

## Summarize

```bash
motion-spec replay "$RUN"
```

```text
frames      24202
schema      2769ab183a4ad0ff
final state S_DONE
log health  attempted 24202 written 24202 dropped 0
period[ms]  mean 1.001 max 4.978
compute[us] mean 0.6 max 24.4
```

- `frames`: control cycles recorded.
- `schema`: hash that ties the log to its generation.
- `final state`: the state in the last frame. `S_DONE` is this model's end
  state.
- `log health`: frames attempted, written and dropped by the log writer. Any
  dropped frame is a gap in the record.
- `period[ms]`: measured control period. The model asks for 1 ms.
- `compute[us]`: time one tick spends computing, from the top of the loop to the written
  frame: control, coordination, ROS and telemetry, without the wait for the next tick.
  The run shown here is older and measured only the telemetry part, so expect a
  larger number.

A line `log truncated` means the program was killed before it closed the log.
Such a run can be summarized and decoded but not verified.

## Verify the record

```bash
motion-spec replay --verify "$RUN"
```

On success it prints `run OK` with the number of frames. It checks, in order:

1. the log exists and has a schema hash;
2. the run record names a generation, and that generation's contract and
   provenance exist;
3. every file the run recorded still exists with the recorded hash;
4. the provenance is well formed;
5. the log's schema hash equals the generation's;
6. the log was closed, and holds as many frames as the writer reported.

The first failing step is reported and the exit status is 1:

```text
Error: .../runs/accept-1: .../01_pick_and_place/robot.toml: content differs from the recorded one
```

Here a file the run had used was edited afterwards.

## Decode the frames

```bash
motion-spec replay --jsonl "$RUN" > frames.jsonl
```

One line per frame. [Telemetry](../concepts/telemetry.md) explains the fields.
The questions below use [`jq`](https://jqlang.github.io/jq/).

## Which states, and when?

```bash
jq -r '[.t, .fsm_state, .active_motion] | @tsv' frames.jsonl | awk '$2 != p { print; p = $2 }'
```

```text
0.001	1	-1
6.811	2	1
6.813	3	0
10.848	4	2
12.487	5	3
12.720	6	4
14.603	7	5
15.132	8	6
16.768	9	7
17.194	10	8
24.201	11	9
```

The columns are time, state index and motion index. With the
[state names from the header](../concepts/telemetry.md#read-indices-and-slots):
the arm waited in `S_WAIT` (1) until 6.8 s, passed `S_HOME` (2) in two cycles,
followed the approach path in `S_PICK_ABOVE` (3) for four seconds, and reached
`S_DONE` (11) at 24.2 s. `S_RECOVER` (12) never appears: the grasp was not
lost.

## Which events fired?

```bash
jq -c 'select(.triggers | length > 0) | {t, fsm_state, events: [.triggers[].idx]}' frames.jsonl
```

```text
{"t":6.81,"fsm_state":1,"events":[1]}
{"t":6.812,"fsm_state":2,"events":[2]}
{"t":6.813,"fsm_state":3,"events":[15]}
{"t":10.847,"fsm_state":3,"events":[3]}
{"t":10.848,"fsm_state":4,"events":[16]}
```

Event 1 is `E_GOAL`: the goal arrived at 6.81 s. Event 3 is `E_PICK_READY`,
fired by the monitor on `pick-above.until`; one cycle later the state is
`S_PICK` and event 16, `E_PICK_ENTERED`, takes the snapshots of the `pick`
motion. That is the pattern [Coordination](../concepts/coordination.md)
describes.

Check that the run ended for the task's reason. A run can reach its end state
through a timeout or a recovery state as well.

## Were the constraints met?

The errors of the active motion's controllers, in the last cycle of
`S_PICK_ABOVE`:

```bash
jq -c 'select(.fsm_state == 3) | {t, errors: [.constraints[].error]}' frames.jsonl | tail -1
```

```text
{"t":10.847,"errors":[-0.0025,-0.000035,-0.0000087,0.0442,0.0441,-0.0442,0.00059,0]}
```

In the order of the header: speed along the path, two errors across the path,
three orientation errors, the elbow angle. The position errors are far inside
the 0.01 m band. The orientation errors are 0.044 rad, outside the 0.01 rad
band of `follow-ori`. The state still ended, because its `until` only asks for
the position. Whether that is acceptable is a modelling decision the log makes
visible.

## Were the limits respected?

```bash
jq -s '[.[] | .quantities | to_entries[] | select(.key | test("_qd_joint_")) | .value | fabs] | max' frames.jsonl
jq -s '[.[] | .quantities | to_entries[] | select(.key | test("_tau_cmd_joint_")) | .value | fabs] | max' frames.jsonl
```

```text
1.7355978684674327
39
```

The largest joint speed was 1.74 rad/s. The largest commanded torque was
exactly 39 Nm, which is `arm-torque-limit`: the solver's torque limit was
active. This shows in which states:

```bash
jq -r 'select([.quantities | to_entries[] | select(.key | test("_tau_cmd_joint_")) | .value | fabs] | max >= 39) | .fsm_state' frames.jsonl | sort | uniq -c
```

```text
     12 10
     30 7
```

Thirty cycles at the start of `S_PLACE_ABOVE` and twelve in `S_RETREAT`.
Compare joint positions (`_q_joint_`) against the joint limits of the robot in
the same way.

## Was the loop on time?

```bash
jq -s 'map(.timing.period_ns) | max' frames.jsonl
jq 'select(.timing.period_ns > 2000000) | .t' frames.jsonl | wc -l
```

```text
4978232
10
```

The worst cycle took 4.98 ms, and ten cycles took more than twice the nominal
period. [Control loop timing](../concepts/loop-timing.md) explains where such
cycles come from.

## A checklist

1. `replay`: end state reached, no dropped frames.
2. `replay --verify`: the record is intact.
3. States and events: the run took the path through the state machine that the
   task intends.
4. Constraints: the errors that matter are inside their bands when each state
   ends.
5. Limits: joint positions, speeds and torques stay inside the robot's.
6. Timing: the period stays near nominal.

The [dashboard](../reference/cli.md#dashboard) shows the same data as plots.
