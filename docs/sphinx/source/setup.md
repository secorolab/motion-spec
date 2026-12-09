# Install

motion-spec lives in a **workspace**: a directory holding the sources it builds
against, one Python environment, and an install tree. You clone motion-spec by
hand, import the other sources with `vcs`, and `motion-spec setup` builds and
installs what was imported.

## Install the workspace

```bash
mkdir -p ~/ws/src && cd ~/ws
git clone https://github.com/secorolab/motion-spec.git src/motion-spec
vcs import src < src/motion-spec/motion_spec.repos
python3 -m venv .venv && source .venv/bin/activate
pip install -e src/motion-spec
motion-spec setup --workspace . --dev
source setup-motion-spec.bash
```

- `pip install` gives the `motion-spec` command and its PyPI dependencies only.
- `setup` installs everything in `motion_spec.repos`: the model compilers
  (motion-spec-dsl, scene-dsl, coord-dsl), rdf-utils, rec, Orocos KDL, coord2b,
  mj_kdl_wrapper and the STSTv4 template engine.
- `--dev` installs the Python packages editable, so edits under `src/` take
  effect without reinstalling.
- `setup-motion-spec.bash` (`.zsh` under zsh) activates the environment and
  sets the variables every later command needs. Source it in each new shell.

`setup` fetches nothing and never moves a checkout: it builds each source tree
as it stands. Before it builds, it checks for what it cannot install itself
(`cmake`, a C++ compiler, a JDK, Ant) and prints one `sudo apt-get install`
line for anything missing.

## Check the installation

```bash
motion-spec health
```

Each line is a tool or library with one of three results:

- `OK`: found.
- `ABSENT`: an optional part that is not installed, such as ROS.
- `MISSING`: required and not found. The command then exits with status 1.

Everything apt can provide is gathered into one `sudo apt-get install -y` line
under the summary. Narrow the report with `--profile` or `--target`:

```bash
motion-spec health --target mujoco
motion-spec health --profile codegen
```

## With ROS

ROS is optional. A model needs it only when it declares a
[`ros` block](concepts/communication.md), which [example 01](reference/examples.md#01-pick-and-place) does. Build the
environment on the system interpreter so it sees the distribution's Python
packages, and pass `--ros`:

```bash
source /opt/ros/jazzy/setup.bash
python3 -m venv --system-site-packages .venv && source .venv/bin/activate
pip install -e src/motion-spec
motion-spec setup --workspace . --dev --ros
source setup-motion-spec.bash
```

With `--ros` the CMake packages are built with colcon, and the environment file
sources the distribution and the workspace overlay. Pass it on every later
`setup` of this workspace too.

## For real hardware

The device drivers are a second manifest, installed with `--real`:

```bash
vcs import src < src/motion-spec/motion_spec.real.repos
motion-spec setup --dev --real
motion-spec health --target robif2b
```

It adds `serial`, `robotiq_driver_noros` and `robif2b`.

## Get the examples

```bash
motion-spec examples
```

This copies the shipped models into `src/ms-examples` in the workspace
(`--into DIR` for another place). A file already there is never overwritten.

## Maintain the workspace

```bash
motion-spec setup mj_kdl_wrapper     # build only this entry
motion-spec setup --force            # rebuild from a cleared CMake cache
motion-spec setup --clean            # move build/, install/, log/ and the environment files to the trash
```

A package is rebuilt only when its checkout has moved to another commit. A
checkout with uncommitted changes is rebuilt on every run.

Settings, environment variables and directory layout are listed in
[Workspace reference](reference/workspace.md).

Next: [Quickstart](quickstart.md).
