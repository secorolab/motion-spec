# Paths

A path is a pose as a function of a parameter {math}`s \in [0, 1]`. It fixes the
shape of a motion and says nothing about time:

```{math}
:label: path-pose

\mathbf{T}(s) = \bigl(\mathbf{R}(s),\ \mathbf{p}(s)\bigr), \qquad s \in [0,1].
```

{math}`\mathbf{p}(s)` is the position and {math}`\mathbf{R}(s)` the orientation.
{math}`s` orders progress along the shape; it is neither time nor arc length.
Timing comes from a [velocity profile](#speed-along-the-path) at run time.

## Declare a path

A path is a `spec` quantity built from other quantities. In [example 01](../reference/examples.md#01-pick-and-place) the
`pick-above` motion goes in a straight line from where the TCP is when the state
is entered to a pose above the cube:

```robmot
            velocity-profile approach-profile = profile {
                max-velocity: 0.08 m/s,
                max-acceleration: 0.05 m/s^2,
                shape: trapezoidal
            },
            pose start-pose     = snapshot of <shared.world.pose-ee-base> on event <fsm.E_PICK_ABOVE_ENTERED>,
```

```robmot
            path approach-path = lerp {
                start: <spec.start-pose>,
                goal:  <spec.goal-pose>
            }
```

Because `start-pose` is a [snapshot](quantities.md#snapshots), the path is fixed
at the moment the motion starts. A path whose inputs change, such as a goal that
follows a moving object, is re-evaluated every control cycle.

## Path kinds

There are five kinds. In the equations, {math}`\operatorname{Rot}(\mathbf{u},
\theta)` rotates by {math}`\theta` about the unit axis {math}`\mathbf{u}`. The
runtime clamps {math}`s` to {math}`[0,1]` and normalizes every axis or normal it
is given.

Only `lerp` and `arc` appear in the shipped examples; the other three are shown
in the form the grammar defines.

### `lerp`: straight line

```robmot
path approach-path = lerp {
    start: <spec.start-pose>,
    goal:  <spec.goal-pose>
}
```

```{image} /_static/dsl-paths/path_kind_lerp.svg
:alt: A straight line from p0 to p1 with the point p(s) on it.
:width: 45%
```

With `start` {math}`= (\mathbf{R}_0, \mathbf{p}_0)` and `goal`
{math}`= (\mathbf{R}_1, \mathbf{p}_1)`:

```{math}
:label: path-lerp

\begin{aligned}
\mathbf{p}(s) &= (1-s)\,\mathbf{p}_0 + s\,\mathbf{p}_1, \\
\mathbf{R}(s) &= \mathbf{R}_0 \operatorname{Exp}\!\bigl(s \operatorname{Log}(\mathbf{R}_0^{\mathsf T}\mathbf{R}_1)\bigr).
\end{aligned}
```

The orientation turns about one fixed axis, by the shortest rotation from start
to goal.

### `circle`: one full turn

```robmot
path orbit-path = circle {
    start:        <spec.start-pose>,
    center:       <spec.center>,
    plane-normal: <spec.plane-normal>
}
```

```{image} /_static/dsl-paths/path_kind_circle.svg
:alt: A circle about c through p0, turning about the normal n.
:width: 45%
```

With `start` {math}`= (\mathbf{R}_0, \mathbf{p}_0)`, `center` {math}`\mathbf{c}`
and `plane-normal` {math}`\mathbf{n}`:

```{math}
:label: path-circle

\mathbf{p}(s) = \mathbf{c} + \operatorname{Rot}(\mathbf{n},\, 2\pi s)\,(\mathbf{p}_0 - \mathbf{c}),
\qquad \mathbf{R}(s) = \mathbf{R}_0.
```

The path starts and ends at {math}`\mathbf{p}_0`. The radius is the distance
from `start` to `center`; there is no radius field. The orientation stays that
of `start`.

### `arc`: circular arc between two poses

```robmot
            path arc-path = arc {
                start:        <spec.start-pose>,
                end:          <spec.end-pose>,
                amplitude:    <spec.remaining-height>,
                plane-normal: <spec.path-normal>
            }
```

This excerpt is from
[example 06](../reference/examples.md#06-arc-tracing-with-admittance).

```{image} /_static/dsl-paths/path_kind_arc.svg
:alt: An arc from p0 to p1 that rises by a above the midpoint of the chord.
:width: 45%
```

`amplitude` {math}`a` is the height of the arc above the midpoint of the chord
from {math}`\mathbf{p}_0` to {math}`\mathbf{p}_1`. `plane-normal`
{math}`\mathbf{n}` only selects the side the arc bows to; its component along
the chord is removed. Everything else is derived:

```{math}
:label: path-arc-derived

\begin{aligned}
\mathbf{q} &= \mathbf{p}_1 - \mathbf{p}_0, &
m &= \lVert\mathbf{q}\rVert / 2, &
\mathbf{b} &= \mathbf{n} \times \mathbf{q}/\lVert\mathbf{q}\rVert, \\
r &= \frac{a^2 + m^2}{2a}, &
d &= \frac{a^2 - m^2}{2a}, &
\mathbf{c} &= \frac{\mathbf{p}_0 + \mathbf{p}_1}{2} + d\,\mathbf{b}, \\
\theta &= 2\cos^{-1}(-d/r).
\end{aligned}
```

```{math}
:label: path-arc

\begin{aligned}
\mathbf{p}(s) &= \mathbf{c} + \operatorname{Rot}(\mathbf{n},\, -\theta s)\,(\mathbf{p}_0 - \mathbf{c}), \\
\mathbf{R}(s) &= \mathbf{R}_0 \operatorname{Exp}\!\bigl(s \operatorname{Log}(\mathbf{R}_0^{\mathsf T}\mathbf{R}_1)\bigr).
\end{aligned}
```

{math}`a = m` gives a semicircle. Three degenerate inputs are handled without
dividing by zero:

- zero chord: the path holds the start pose;
- zero amplitude: the path is the straight chord;
- normal parallel to the chord: the path is the straight chord.

### `helix`: turn and climb

```robmot
path spiral-path = helix {
    start:       <spec.start-pose>,
    center:      <spec.center>,
    axis:        <spec.axis>,
    pitch:       <spec.pitch>,
    revolutions: <spec.revolutions>
}
```

```{image} /_static/dsl-paths/path_kind_helix.svg
:alt: A helix about the axis u that rises by the pitch h on every turn.
:width: 45%
```

With `axis` {math}`\mathbf{u}`, `pitch` {math}`h` (rise per turn) and
`revolutions` {math}`N`:

```{math}
:label: path-helix

\mathbf{p}(s) = \mathbf{c} + \operatorname{Rot}(\mathbf{u},\, 2\pi N s)\,(\mathbf{p}_0 - \mathbf{c}) + h N s\,\mathbf{u},
\qquad \mathbf{R}(s) = \mathbf{R}_0.
```

The total rise is {math}`hN`. As for the circle, the radius follows from `start`
and `center`.

### `figure8`: two lobes through an anchor

```robmot
path weave-path = figure8 {
    anchor:       <spec.anchor-pose>,
    radius:       <spec.radius>,
    plane-normal: <spec.plane-normal>,
    form:         gerono
}
```

```{image} /_static/dsl-paths/path_kind_figure8.svg
:alt: A figure eight centred on the anchor a, in the plane spanned by u and v.
:width: 45%
```

`form` is required and is `gerono` or `bernoulli`. With `anchor`
{math}`= (\mathbf{R}_a, \mathbf{a})` and `radius` {math}`r`, the in-plane axes
are the anchor's x-axis projected onto the plane, {math}`\mathbf{u}`, and
{math}`\mathbf{v} = \mathbf{n} \times \mathbf{u}`. With
{math}`\tau = 2\pi s + \pi/2`:

```{math}
:label: path-figure8

\begin{aligned}
\text{gerono:}\quad \mathbf{p}(s) &= \mathbf{a} + r\,(\cos\tau\,\mathbf{u} + \sin\tau\cos\tau\,\mathbf{v}), \\
\text{bernoulli:}\quad \mathbf{p}(s) &= \mathbf{a} + \frac{r}{1 + \sin^2\tau}\,(\cos\tau\,\mathbf{u} + \sin\tau\cos\tau\,\mathbf{v}), \\
\mathbf{R}(s) &= \mathbf{R}_a.
\end{aligned}
```

The phase offset makes both forms start and end at the anchor.

## Follow a path

Following a path takes three controlled constraints, one per job. Example 01
adds a fourth that only observes:

```robmot
        follow-tan: moving <shared.world.pose-ee-base> along <spec.approach-path> with <spec.approach-profile>,
        follow-lat: keeping <shared.world.pose-ee-base>.position    on <spec.approach-path> within <shared.spec.satisfied-band>,
        follow-ori: keeping <shared.world.pose-ee-base>.orientation on <spec.approach-path> within <shared.spec.satisfied-band-rot>,
        advance:    progress of <shared.world.pose-ee-base> along <spec.approach-path> more than <spec.min-approach-speed>,
```

Each needs a [controller](control.md) in the handler; `advance` is read by a
[monitor](coordination.md) only.

### Where on the path is the robot?

The controller measures a position {math}`\mathbf{p}_m`, not {math}`s`. Every
cycle it projects the measurement onto the path, searching near the previous
answer {math}`s_{k-1}`:

```{math}
:label: path-projection

s_k = \underset{s \in W_k}{\operatorname{argmin}}\ \lVert \mathbf{p}(s) - \mathbf{p}_m \rVert^2,
\qquad
W_k = \bigl[s_{k-1} - w,\ s_{k-1} + w\bigr] \cap [0, 1],
\qquad
w = \frac{2\,\lVert \mathbf{p}(s_{k-1}) - \mathbf{p}_m \rVert}{\lVert \mathrm{d}\mathbf{p}/\mathrm{d}s \rVert}.
```

The window is as wide as the robot can have moved since the last cycle. On a
path that crosses itself this keeps the projection on the current branch. The
search is a golden-section search down to a resolution of {math}`10^{-4}` in
{math}`s`. On entering the motion {math}`s` starts at 0.

### The path frame

```{figure} /_static/dsl-paths/path_frame.svg
:name: fig-path-frame
:alt: A curve with the projected point, the tangent t, the normals n1 and n2, and the error from the measured point.
:width: 75%

The projected point {math}`\mathbf{p}(s_k)`, the measured point
{math}`\mathbf{p}_m`, and the frame built at the projection.
```

The tangent is a central difference with step {math}`\delta = 10^{-4}`, clamped
at the ends of the path:

```{math}
:label: path-tangent

\mathbf{t} = \frac{\mathbf{p}(s_+) - \mathbf{p}(s_-)}{\lVert \mathbf{p}(s_+) - \mathbf{p}(s_-) \rVert},
\qquad s_\pm = \operatorname{clip}(s_k \pm \delta,\ 0,\ 1).
```

The first normal is carried over from the previous cycle and made perpendicular
to the new tangent, so the frame does not flip as the path turns. The second
completes it:

```{math}
:label: path-frame

\mathbf{n}_1 = \frac{(\mathbf{I} - \mathbf{t}\mathbf{t}^{\mathsf T})\,\mathbf{n}_{1,k-1}}{\lVert (\mathbf{I} - \mathbf{t}\mathbf{t}^{\mathsf T})\,\mathbf{n}_{1,k-1} \rVert},
\qquad
\mathbf{n}_2 = \mathbf{t} \times \mathbf{n}_1.
```

On the first cycle, or when the old normal lines up with the tangent,
{math}`\mathbf{n}_1` restarts as the cross product of {math}`\mathbf{t}` with
the world axis least aligned with it.

### What each constraint drives

- `moving <pose> along <path> with <profile>` drives the speed along the
  tangent, {math}`v_\parallel = \mathbf{t}^{\mathsf T}\mathbf{v}_m`, towards the
  profile's speed. It sets progress and timing. It never pulls towards the goal
  position.
- `<pose>.position on <path>` drives the two components of
  {math}`\mathbf{e}_p = \mathbf{p}(s_k) - \mathbf{p}_m` across the path,
  {math}`\mathbf{n}_1^{\mathsf T}\mathbf{e}_p` and
  {math}`\mathbf{n}_2^{\mathsf T}\mathbf{e}_p`. It corrects drift off the path
  and leaves speed to the tangent constraint.
- `<pose>.orientation on <path>` drives the three components of the rotation
  error {math}`\mathbf{e}_R = \operatorname{Log}\bigl(\mathbf{R}(s_k)\,\mathbf{R}_m^{\mathsf T}\bigr)^{\vee}`.
- `progress of <pose> along <path>` is {math}`v_\parallel` as a measurement. It
  can be compared and monitored, not controlled.

One direction along the path, two across it and three rotations: six
independent controllers. For two arms, declare the set once per arm.

## Speed along the path

The profile named after `with` is the only authority over speed. Its
`max-velocity` is the cruise speed {math}`v_c`; braking is derived from the
length of path that remains, estimated with 16 straight segments ahead of
{math}`s_k`:

```{math}
:label: path-remaining-length

L = \sum_{i=1}^{16} \lVert \mathbf{p}(s_i) - \mathbf{p}(s_{i-1}) \rVert,
\qquad s_i = s_k + (1 - s_k)\,\frac{i}{16}.
```

{math}`L` is taken as zero once {math}`s_k` is within {math}`10^{-4}` of the
end. The speed the profile aims for is the cruise speed, capped by what still
allows a stop within {math}`L` at `max-acceleration` {math}`a_{\max}`:

```{math}
:label: path-target-speed

v^{*} = \min\bigl(v_c,\ \sqrt{2\,a_{\max} L}\bigr).
```

A `trapezoidal` profile approaches {math}`v^{*}` at the acceleration limit, one
measured cycle {math}`\Delta t` at a time:

```{math}
:label: path-trapezoidal

v_{k+1} = v_k + \operatorname{clip}\bigl(v^{*} - v_k,\ -a_{\max}\Delta t,\ a_{\max}\Delta t\bigr).
```

An `s-curve` profile also limits how fast the acceleration changes, with
`max-jerk` {math}`j_{\max}`:

```{math}
:label: path-s-curve

\begin{aligned}
a^{*} &= \operatorname{clip}\!\left(\frac{v^{*} - v_k}{\Delta t},\ -a_{\max},\ a_{\max}\right), \\
a_{k+1} &= a_k + \operatorname{clip}\bigl(a^{*} - a_k,\ -j_{\max}\Delta t,\ j_{\max}\Delta t\bigr), \\
v_{k+1} &= \operatorname{clip}\bigl(v_k + a_{k+1}\Delta t,\ -v_c,\ v_c\bigr).
\end{aligned}
```

{math}`v_0` is the measured speed along the path when the motion starts. The
tangent controller tracks {math}`v_{k+1}`.

```{figure} /_static/dsl-paths/speed_profile.svg
:name: fig-speed-profile
:alt: Speed over time for a trapezoidal and an S-curve profile, both rising to the cruise speed and braking to zero.
:width: 75%

Both shapes, simulated with the equations above on a path of fixed length.
```

## Where this is implemented

All equations on this page are read from
`src/motion_spec/templates/computation/functions.stg`: the `path-eval-*` rules
for the five kinds, and `path_project`, `path_frame`, `remaining_path_length`
and `path_velocity_profile_step` for the rest. The figures are plotted from the
same equations by the scripts in `docs/sphinx/source/_plots/`.
