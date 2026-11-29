# Expressions

An expression computes a scalar from quantities with `+`, `-`, `*` and `/`. It
is checked for physical dimension when the model is generated.

## Where an expression may stand

As the value of a named quantity. These are from
[example 06](../reference/examples.md#06-arc-tracing-with-admittance):

```robmot
            length end-z    = <spec.initial-pose>.position.z + <spec.chord-z>,
```

```robmot
            distance remaining-height = <spec.arc-height> * ((<spec.end-y> - <spec.start-pose>.position.y) / <spec.chord-y>),
```

Inline, in parentheses, wherever a reference is accepted:

```robmot
        force-x:            <shared.world.ext-force>.force.x outside (-<shared.spec.force-threshold>) and <shared.spec.force-threshold>,
```

That covers the reference and thresholds of a constraint, its `within` band,
the bands of a `tolerances` block, saturation bounds, profile limits and path
fields. A parenthesized expression can also be the view a constraint reads, in
the form:

```robmot
slip: keeping (<shared.world.ext-force>.force.x - <spec.friction>) outside <spec.min-lim> and <spec.max-lim>
```

## Syntax

- `*` and `/` bind tighter than `+` and `-`. Parentheses group.
- A leading `-` negates: `-<spec.threshold>`.
- An operand is a reference, with or without a part selected
  (`<spec.pose>.position.z`), or a number with its unit (`0.5 1`,
  `9.81 m/s^2`). The unit `1` marks a dimensionless number.
- There are no functions and no exponent. The length of a vector is the view
  `norm of`, not an expression.

A named expression must not start with a bare number, because that reads as a
plain constant. Put a reference first or use parentheses:

```robmot
length raised = <spec.base-height> + 0.05 m
length raised = (0.05 m + <spec.base-height>)
```

## Dimension rules

Adding and subtracting
: Both operands must be the same kind of quantity. Kinds with the same physical
  dimension count as the same: a `length`, a `distance` and a position
  component; an `angle` and an orientation component.

Multiplying and dividing
: The dimensions combine (mass, length, time, angle, current), and the result
  must be a known kind. Mass times acceleration is a force; mass times mass is
  an error.

Poses, positions and orientations
: May be added to and subtracted from their own kind only. To multiply or
  divide, select one axis first.

Whole twists and wrenches
: Not allowed. Select one axis: `.force.x`, not `.force`.

Division by a literal zero
: An error at generation, not at run time.

The declared type of a named quantity is not compared with the dimension of its
expression. Check it yourself.

## Controlling an expression

A monitor can watch any expression. A **controlled** expression, one a
controller drives through a solver, must also have a direction to be driven in.

That direction is the expression's gradient, computed with the usual rules: a
sum's gradient is the sum of the gradients, a product follows the product rule.
A term the robot moves contributes its own direction: the axis of a selected
component, or the gradient of a derived scalar such as `distance of`. A
constant, a snapshot or a configured value contributes none.

The gradient is recomputed every cycle. The solver acts along it, normalized,
and the controller's error is divided by its length, so the gains keep their
meaning. Where the gradient vanishes, nothing is commanded in that cycle.

Five rules keep the gradient one vector:

1. **Every moved term has a direction.** A whole part (`.position`) has none;
   select an axis. A joint value has no Cartesian direction.
2. **No moved term in a divisor.** The expression has no value where that term
   crosses zero.
3. **One frame.** Every moved term is seen by the same frame.
4. **Linear or angular, not both.** Split a mixed expression into two
   constraints.
5. **Something moves.** An expression of constants has no direction.

An expression that breaks one of these can still be monitored. The forms are:

```robmot
hold-z:  keeping (<shared.world.pose-ee-base>.position.z + 0.0 m) equal to <spec.hold-height> within <spec.band>
diag:    keeping (<shared.world.pose-ee-base>.position.x + <shared.world.pose-ee-base>.position.y) equal to <spec.diag-target> within <spec.band>
centred: keeping (<spec.left-along> - <spec.right-along>) equal to 0.0 m within <spec.band>
```

`hold-z` is driven along z, like constraining `.position.z` directly. `diag` is
driven along the diagonal of x and y. `centred` is driven along the difference
of the gradients of two derived scalars.

## Error messages

Each message is prefixed with the place in the model it refers to.

`<spec.a-length> + <shared.world.twist>.linvel.z`
: `'Length' and 'LinearVelocity' cannot be added or subtracted -- they are different kinds of quantity`

`<shared.world.pose>.position * 2.0 1`
: `'Position' is a geometry kind -- multiply and divide need a scalar subspace axis on each operand`

`<shared.world.twist>.linvel * 2.0 1`
: `select a scalar subspace axis`

`<spec.a> / 0.0 kg`
: `division by zero`

A relation other than `equal to` on a whole pose, twist or wrench
: ``constraint 'X' orders a multi-dimensional view -- select one axis or author `distance between` two poses``

A controlled expression dividing by a moved term
: `constraint 'X' divides by a term the motion moves -- the expression has no value where that term crosses zero; a monitor accepts it`

A controlled expression mixing linear and angular terms
: `... spans the linear and the angular half -- one solver row carries one of them, so split it into one constraint per half`

A controlled expression of constants
: `'X' controls an expression with no term the motion moves -- it is driven along its terms' gradient`

The dimension rules are implemented in `motion_spec_dsl/classes/dimensions.py`;
the rules for controlled expressions in `motion_spec_dsl/rdf/handlers.py` and
`motion_spec_dsl/rdf/expressions.py`.

Next: [Constraints](constraints.md).
