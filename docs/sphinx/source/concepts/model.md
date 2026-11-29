# Anatomy of a model

A model is a small set of text files. This page shows what each file is for and
how one refers to another, using [example 01](../reference/examples.md#01-pick-and-place).

## The files

```{graphviz}
:alt: The motion model imports the state machine and the scene instance and names the robot configuration; the scene instance imports the scene; the acceptance test imports the scene and the scene instance.

digraph files {
  rankdir=LR;
  graph [bgcolor="white", pad=0.2, nodesep=0.3, ranksep=0.6];
  node [shape=box, style=rounded, fontname="sans-serif", fontsize=11, margin="0.18,0.10"];
  edge [fontname="sans-serif", fontsize=10];
  robmot [label="pick_and_place.robmot\nmotions, handlers"];
  fsm [label="pick_and_place.fsm\nstates, events"];
  scenex [label="pick_and_place.scenex\nbodies, frames, models"];
  scene [label="pick_and_place.scene\nobjects, agents"];
  toml [label="robot.toml\ndeployment values"];
  bdd [label="pick_and_place.bdd, .bddx\nacceptance test"];
  robmot -> fsm [label="import"];
  robmot -> scenex [label="import"];
  robmot -> toml [label="config"];
  scenex -> scene [label="import"];
  bdd -> scene [label="import"];
  bdd -> scenex [label="import"];
}
```

`.robmot`
: The motion model: quantities, [motions](motions.md), and the
  [handlers](control.md) that control and monitor them. This is the file you
  give to `motion-spec gen`.

`.fsm`
: The [state machine](coordination.md): states, events, transitions.

`.scene`, `.scenex`
: The [scene](scene.md): which objects and agents exist, and their bodies,
  frames, joints and simulation models.

`robot.toml`
: The [robot configuration](../reference/robot-config.md): values of one
  deployment.

`.bdd`, `.bddx`
: An [acceptance test](coordination.md#the-acceptance-test) for the task.
  motion-spec does not read these; a separate coordinator does.

## Imports and namespaces

A `.robmot` file starts with its imports and namespaces:

```robmot
import "pick_and_place.fsm"
import "pick_and_place.scenex"
ns app = "https://secorolab.github.io/models/pick-and-place/"
ns fsm = "https://secorolab.github.io/models/pick-and-place/fsm/"
ns acc = "https://secorolab.github.io/models/pick-and-place/acceptance/"
```

Every named element becomes an RDF identifier: its name appended to the
namespace it is declared in. End a namespace URI with `/` or `#`.

## References

Angle brackets refer to a named element, by a dotted path:

`<shared.world.pose-ee-base>`
: A quantity: context `shared`, scope `world`.

`<kinova.base_link.base_link_origin>`
: A scene frame: tree, body, frame.

`<fsm.S_HOME>`
: A state, through the `fsm` namespace.

`<home.until>`
: The `until` section of the motion `home`.

`<handler-home.arm-solver>`
: A solver declared in another handler.

Inside a motion, `<spec.start-pose>` refers to that motion's own `spec` scope.

## Top-level blocks

A `.robmot` file is a list of blocks. Example 01 has one of each of the first
four, then eleven motions and eleven handlers:

`exec-context`
: Which scene runs on which platform, at which control period;
  [see below](#the-execution-context).

`context`
: Shared [quantities](quantities.md): measurements of the scene and constants.

`ros`
: The [ROS topics and actions](communication.md) the model talks to.

`tolerances`
: Default [tolerance bands](constraints.md#tolerance), per kind of quantity.

`guarded-motion`
: One [motion](motions.md): what to keep true and when it is done.

`constraint-handler`
: The [controllers, solvers](control.md) and [monitors](coordination.md) for one
  motion, and the state it runs in.

## The execution context

```robmot
exec-context (ns=app) pick-and-place-exec {
    runs-scene: <pick_and_place_scene_mjc>
    platform:   simulation { name: MuJoCo }
    config:     "robot.toml"
    timestep:   1.0 ms
    tick:       <fsm.E_STEP>
}
```

`runs-scene`
: The scene instance from the `.scenex` file.

`platform`
: `simulation { name: MuJoCo }`, or `real-world { ... }` with the device behind
  each agent. [Backends](backends.md) explains the difference.

`config`
: Path of the robot configuration, relative to the model. Required as soon as
  a simulated agent is driven, for its start pose, and for device addresses on
  hardware.

`timestep`
: The nominal control period, in `s` or `ms`.

`tick`
: Optional. The FSM event the program produces every control cycle. Without
  it the program produces none, and the FSM leaves its start state only on an
  event a monitor fires.

## Units and numbers

Every number carries a unit. A number may be a constant expression with `pi`:

```robmot
        angle grasp-rot-x          = pi rad,
        angle grasp-rot-y          = 0.0 rad,
        angle grasp-rot-z          = pi / 2 rad,
```

The accepted units are listed in the
[language reference](../reference/dsl.md#units).

Next: [Scene](scene.md).
