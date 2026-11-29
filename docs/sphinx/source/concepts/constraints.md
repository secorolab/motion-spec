# Constraints

A constraint is one statement about one [view](quantities.md#views): what it
should equal, exceed or stay within. Constraints are the only way a model says
what the robot should do and when it is done.

## The shape of a constraint

```robmot
        hold-position:    keeping <shared.world.pose-ee-base>.position    equal to <shared.spec.home-pose>.position within <shared.spec.satisfied-band>,
```

A name, a view, a relation and an optional tolerance:

```text
<name>: [keeping] <view> <relation> [within <band>]
```

`keeping` is optional and changes nothing; it reads well for constraints that
are held. The same shape serves as a stop condition:

```robmot
        near-cube: distance between <shared.world.pose-ee-base> and <shared.world.pose-cube-base> less than <spec.grasp-reach>
```

```robmot
        grasped: <shared.world.gripper-pos> between <spec.grasp-threshold> and <spec.grip-on-cube-hi>
```

What a constraint does depends on where it stands in a
[motion](motions.md) and on whether a handler gives it a
[controller](control.md) or a [monitor](coordination.md).

## Relations

`equal to REF`
: The view equals the reference.

`greater than REF`
: Also written `more than`, `is larger than`, `away from`.

`less than REF`
: Also written `is smaller than`, `up to`.

`between LOWER and UPPER`
: Inside the interval.

`outside LOWER and UPPER`
: Not inside the interval.

Every `REF`, `LOWER` and `UPPER` is a reference, a number with a unit, or an
[expression](expressions.md) in parentheses. View and references must be of
compatible kinds.

`equal to` works on a whole position, orientation or pose. The other relations
order two numbers, so they need a scalar view: one axis, a distance, a norm.

## Satisfaction

Every constraint has an **error** and is **satisfied** when

```{math}
|e| \le \text{band}.
```

The error {math}`e` for a view {math}`q`:

`equal to r`
: {math}`r - q` for a scalar; the distance for a position; the rotation angle
  for an orientation; the larger of the two for a pose.

`less than t`
: {math}`0` while {math}`q < t`, else {math}`t - q`.

`greater than t`
: {math}`0` while {math}`q > t`, else {math}`t - q`.

`between l and u`
: {math}`0` inside, else the distance to the nearer bound.

`outside l and u`
: {math}`0` outside, else the distance to the nearer bound.

So an `equal to` is satisfied once the view is within the band of its
reference. A threshold is satisfied once the view has crossed it, or is within
the band of it.

## Tolerance

The band comes from `within` on the constraint, or else from the model-wide
default for the kind of its error:

```robmot
tolerances {
    linear-velocity:  0.01 m/s,
    position:         0.01 m,
    orientation:      0.01 rad
}
```

- A `position` default also covers distances, such as one axis of a position;
  an `orientation` default also covers angles.
- An `equal to` must get a band from one of the two sources. Without one the
  model is rejected: an equality is only ever met within a band.
- The other relations have a band of zero when none is given.

## Time

`elapsed` is a view like any other:

```robmot
        scenario-end-timed-out: elapsed greater than <spec.scenario-end-timeout>
```

It accepts `greater than`, `less than` and `equal to`.

## Names, reuse and switching off

- A constraint's name is unique within its motion.
- A constraint is referred to as `<motion.constraint>`: by a controller, by a
  monitor, or in another motion to reuse it.
- `@disable` in front of a constraint keeps it in the file and leaves it out of
  the generated program.

Next: [Guarded motions](motions.md).
