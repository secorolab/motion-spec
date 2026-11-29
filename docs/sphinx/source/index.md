# motion-spec

motion-spec turns a model of a robot task into a C++ controller, runs it in
simulation or on hardware, and records each run so it can be inspected
afterwards.

A model says three things: what is in the **scene**, which **motions** the robot
makes and when each one is done, and the **state machine** that orders them.

```{graphviz}
:alt: Model files become an RDF graph, then an intermediate representation, then a C++ program, then a recorded run.

digraph pipeline {
  rankdir=LR;
  graph [bgcolor="white", pad=0.2, nodesep=0.3, ranksep=0.4];
  node [shape=box, style=rounded, fontname="sans-serif", fontsize=11, margin="0.18,0.10"];
  edge [fontname="sans-serif", fontsize=10];
  model [label="Model files\n.robmot .fsm .scenex"];
  rdf [label="RDF graph\nJSON-LD"];
  ir [label="Intermediate\nrepresentation"];
  cpp [label="C++ program"];
  run [label="Run\nframe log + provenance"];
  model -> rdf -> ir -> cpp -> run;
}
```

`motion-spec gen` covers the first three arrows, `motion-spec build` compiles
the program, and `motion-spec run` executes and records it.

## Reading order

1. **Start.** [Install](setup.md) the workspace, then run the
   [quickstart](quickstart.md).
2. **Tutorials.** Work through the shipped examples, starting with
   [single-arm pick and place](tutorials/pick.md).
3. **Concepts.** One page per topic, in the order a model is written: files,
   scene, quantities, motions, control, coordination, then what happens at run
   time.
4. **Reference.** Commands, keywords, configuration keys and output files.
5. **Contributors.** How the generator is built and how to extend it.

Every concept page uses the same running example:
[`01_pick_and_place`](reference/examples.md#01-pick-and-place), a Kinova
Gen3 arm with a Robotiq gripper that moves a cube across a table.

```{toctree}
:maxdepth: 1
:caption: Start

setup
quickstart
```

```{toctree}
:maxdepth: 1
:caption: Tutorials

tutorials/pick
tutorials/monitor
tutorials/compliance
tutorials/dual
tutorials/mobile
tutorials/real
tutorials/inspect
```

```{toctree}
:maxdepth: 1
:caption: Concepts

concepts/model
concepts/scene
concepts/quantities
concepts/expressions
concepts/constraints
concepts/motions
concepts/paths
concepts/control
concepts/coordination
concepts/communication
concepts/backends
concepts/loop-timing
concepts/runs
concepts/telemetry
```

```{toctree}
:maxdepth: 1
:caption: Reference

reference/cli
reference/dsl
reference/robot-config
reference/workspace
reference/examples
reference/output
reference/dashboard
```

```{toctree}
:maxdepth: 1
:caption: Contributors

contributors/architecture
contributors/backend
contributors/develop
```

```{toctree}
:maxdepth: 1
:caption: About

acknowledgement
```
