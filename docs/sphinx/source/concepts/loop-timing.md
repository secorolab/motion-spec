# Control loop timing

The `timestep` of a model is a **nominal** period, not a guarantee. This page
says how the generated loop keeps to it, what happens when it cannot, and how to
check.

## Controllers use the measured period

Each cycle measures the time since the previous one, `dt_measured_s`. Every
controller and profile integrates with that value, not with the nominal period.
A late cycle makes one integration step longer; it does not make the result
wrong.

The measured value is limited to between half and twice the nominal period, so
a stalled cycle cannot become one huge step.

In simulation the clock is the simulation's own, so `dt_measured_s` is always
the timestep. On hardware it is wall-clock time.

## How the loop waits

At the end of each cycle the loop waits for a deadline, in two parts:

```cpp
inline void sleep_until_next(timespec &next, long period_ns) {
    next.tv_nsec += period_ns;
```

1. The deadline moves forward by exactly one period from the previous deadline,
   not from the current time. Lateness in one cycle does not push every later
   deadline back.
2. The loop sleeps until 150 µs before the deadline.
3. It then polls the clock until the deadline. Waking from sleep is late by
   more than that margin on a desktop kernel; polling is not.

At start the program also asks the kernel for a timer slack of one nanosecond
instead of the default 50 µs.

The program stays in user space. It sets no real-time scheduling policy, locks
no memory and pins no CPU, so it needs no privileges. Such measures belong to
the deployment of a control computer, not to the generated program.

## When a cycle is too long

If the deadline has already passed when the loop gets to it, the cycle
**overran**. The loop takes the current time as the new reference and carries
on. It does not run shortened cycles to catch up: `dt_measured_s` already tells
the controllers how much time passed.

Overruns are counted. If there were any, the program prints at exit:

```text
[run] 3 of 24202 cycles overran the control period
```

## Who sets the pace

Only the control loop paces a run. A real-time factor scales its period:

```text
effective period = nominal period / real-time factor
```

A factor of zero means no waiting at all. Where the factor comes from:

Simulation with the viewer
: The viewer's speed setting. `[run] rtf` sets its initial value;
  `motion-spec control <run> speed X` changes it.

Simulation with `headless = true`
: `[run] rtf` times the speed set with `motion-spec control`. Without `rtf` the
  factor is zero: the run goes as fast as the computer allows.

Hardware
: Always 1.

Running a headless simulation as fast as possible changes nothing in its
result, because its clock is simulation time. Only the wall-clock duration
changes.

## Check it

`motion-spec replay` reports the measured period:

```text
period[ms]  mean 1.001 max 4.978
```

Every frame has it as `timing.period_ns`, and the header has the nominal value;
see [Inspect a run](../tutorials/inspect.md#was-the-loop-on-time). Three things
to know:

- `period_ns` is measured on the wall clock, in simulation too. In a headless
  run without `rtf` it is far below nominal by design.
- `compute_ns` is the time one cycle spends computing, from the top of the loop
  to the recorded frame: control, coordination, ROS and telemetry, without the
  wait for the next cycle. A period above nominal with a small `compute_ns`
  points at scheduling, not at the controller.
- Overruns are not in the frame log; only the line at exit reports them.

The waiting code is `sleep_until_next` in
`src/motion_spec/templates/entry/runtime.stg`; the real-time factor is the
`loop-rtf-source` rule of each backend's `robot.stg`.

Next: [Generations and runs](runs.md).
