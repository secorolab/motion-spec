# Adding a backend

A backend is the part of the generated program that talks to a simulator or to
hardware. Two exist: `mj_kdl` for MuJoCo and `robif2b` for real devices. This
page lists what a third one has to provide. Paths are relative to
`src/motion_spec/`.

## 1. Register it

`backends/__init__.py` holds the registry. An entry is a `Backend` with these
fields:

`name`, `target`
: The backend's name and its health target (`mj_kdl` and `mujoco`).

`simulated`
: Whether it is a simulation.

`devices`
: The device kinds a model may bind with `realized by`. `None` for a
  simulation.

`extra_renders`
: Output files only this backend renders (`check_config.py` for `robif2b`).

`runtime_package`
: The package the generated program links.

`compose`
: For a simulation: the function that composes the scene (`mjcf_scene` in
  `backends/mj_kdl.py`).

`build_packages`, `optional_build_packages`, `build_checks`, `runtime_targets`
: What `motion-spec health` checks for this target.

## 2. How a model selects it

`rdf_parser/deployment.py` reads the platform of the execution context:

- `simulation { name: X }` selects the simulated backend whose `target` is `X`
  in lower case;
- `real-world` selects the first backend that is not simulated.

A second hardware backend therefore also needs a way to be selected; today
there is none.

## 3. Write its templates

`templates/backend/<name>/main.stg` is the root every file is rendered through.
It imports the backend's own groups first, then the shared entry groups. Start
from an existing backend's `main.stg` and `robot.stg`.

The backend's `robot.stg` defines the rules the shared templates call by name.
Among them:

- `world-poll`: whether this tick runs, waits in a pause or ends the run;
- `world-time`: where the run's time comes from;
- `world-advance`: one physics step, or one exchange with the devices;
- `world-wait`: the wait for the next tick, at the chosen speed;
- the rules that read sensors and write commands.

Those rules fill `headers/robot.hpp` (`entry/robot.stg`): the robot I/O struct,
every resource's state and config reads, and the setup, configure, poll, read,
write, advance, wait, deactivate and cleanup functions `main.cpp` calls.

Compare `backend/mj_kdl/robot.stg` and `backend/robif2b/robot.stg` rule by rule:
a rule both define is one a new backend must define too.

## 4. Make health and setup aware of it

- New source repositories go into a `.repos` manifest.
- `world-deactivate`: stops the devices when the loop ends. The log is closed
  next, and only then are the connections released;
- `health.py` needs an entry in its `SOURCES` and `APT_PACKAGES` tables for each
  new package that comes from apt.

The health targets and the dashboard's target list are derived from the
registry.

## 5. New device kinds

A new kind of device touches more than the registry:

- the grammar of motion-spec-dsl (`DeviceKind` in `grammars/model.tx`);
- `rdf_parser/agents.py`, which knows which kinds are grippers and what joint
  state each provides;
- `templates/entry/build.stg`, which reads the device's section of the robot
  configuration;
- `templates/entry/config_check.stg`, which lists its required keys;
- the device templates of the backend.

## Check your work

A registry entry is not a working backend. Generate, build and run the shipped
examples on the new target and [inspect the runs](../tutorials/inspect.md).

Next: [Developing motion-spec](develop.md).
