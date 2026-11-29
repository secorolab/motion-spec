# Workspace reference

What `motion-spec setup` creates, and every setting and variable the commands
read. For the install steps see [Install](../setup.md).

## Directory layout

```text
WORKSPACE/
  src/                      sources, at their manifest paths
    motion-spec/            cloned by hand
    thirdparty/             Python packages and STSTv4
    ms-examples/            example models, after `motion-spec examples`
  .venv/                    Python environment, unless one was active
  build/                    CMake build trees
  install/                  libraries, headers, CMake packages, bin/stst
  generations/              default generation root
  setup-motion-spec.bash    environment file (.zsh under zsh)
  motion-spec.config.toml   workspace settings
  colcon.meta               per-package CMake arguments, optional
  .motion-spec/logs/        one log per `setup` run
```

## Manifests

`setup` installs the entries of two [vcstool](https://github.com/dirk-thomas/vcstool)
manifests at the root of the motion-spec repository, in the order they are
listed.

`motion_spec.repos`, always:

- `thirdparty/rec`, `thirdparty/motion-spec-dsl`, `thirdparty/coord-dsl`,
  `thirdparty/scene-dsl`, `thirdparty/rdf-utils`: Python packages.
- `orocos_kinematics_dynamics`, `coord2b`, `mj_kdl_wrapper`: CMake packages.
- `thirdparty/STSTv4`: built with Ant; its launcher is `install/bin/stst`.

`motion_spec.real.repos`, with `--real`:

- `serial`, `robotiq_driver_noros`, `robif2b`.

Orocos KDL is the secorolab fork: the generated controllers use solver features
the distribution package does not have.

## Environment file

`setup` writes one file for your shell. Sourcing it:

- activates the Python environment;
- in a ROS workspace, sources `/opt/ros/<distro>/setup.<shell>` and
  `install/setup.<shell>`;
- exports `MOTION_SPEC_WS`, `MOTION_SPEC_GEN`, `MOTION_SPEC_ENV` and
  `MOTION_SPEC_PREFIX`;
- adds `install/bin` to `PATH`;
- outside a ROS workspace, adds the install tree to `CMAKE_PREFIX_PATH` and
  `LD_LIBRARY_PATH`.

`build`, `run`, `rerun`, `dashboard` and `health` can source it themselves.
They look for it in this order and print the file they used on stderr:

1. `--env FILE`;
2. `$MOTION_SPEC_ENV`;
3. `[workspace] environment` in the configuration file;
4. the nearest `setup-motion-spec.<shell>` at or above the generation
   (`dashboard`: above the generation root);
5. the nearest one at or above the working directory.

`--no-env` skips all of this and inherits the current shell.

## Configuration file

`motion-spec.config.toml`, found at or above the working directory. `setup`
writes a commented sample the first time; `motion-spec config --init` writes one
on demand.

```toml
version = 1

[workspace]
root = "/home/you/ws"                      # $MOTION_SPEC_WS
generations = "generations"                # $MOTION_SPEC_GEN
environment = "setup-motion-spec.bash"     # $MOTION_SPEC_ENV

[ros]
workspace = true                           # build CMake packages with colcon
distro = "jazzy"                           # $ROS_DISTRO overrides
```

- Paths are relative to the file.
- A command-line option wins over an environment variable, which wins over the
  file, which wins over the default.
- An unknown key is an error.
- `motion-spec config` prints each setting with its value and where it came
  from: `flag`, `environment`, `file` or `default`.

## Environment variables

`MOTION_SPEC_WS`
: The workspace. `setup` needs it unless `--workspace` is given or a
  configuration file is found.

`MOTION_SPEC_GEN`
: The generation root. `gen` and `run` stop when neither it nor
  `[workspace] generations` is set.

`MOTION_SPEC_ENV`
: The environment file to source.

`MOTION_SPEC_BUILD_TYPE`
: `CMAKE_BUILD_TYPE` for `setup` and `build`. Default `RelWithDebInfo`.

`CMAKE_BUILD_PARALLEL_LEVEL`
: Compile jobs for `setup` when `-j` is not given.

`ROS_DISTRO`
: The ROS distribution, when it is sourced.

Without `-j`, `setup` and `build` use the lesser of the usable cores and one job
per 2 GiB of memory.

## CMake arguments

Per-package CMake arguments go in `WORKSPACE/colcon.meta`, in colcon's format.
`setup` passes them whether or not it builds with colcon. The robif2b device
wrappers are switched on here:

```json
{
    "names": {
        "robif2b": {
            "cmake-args": ["-DENABLE_INSTALL_TARGETS=ON", "-DENABLE_KORTEX=ON"]
        }
    }
}
```

Without the file, no extra arguments are passed.

## Console logs

`setup`
: `WORKSPACE/.motion-spec/logs/<timestamp>Z-setup.log`

`gen`, `build`
: `<generation>/logs/console.log`

`run`
: `<generation>/runs/<run-id>/logs/console.log`

## Optional Python features

```bash
motion-spec install dashboard
```

The features are extras of the motion-spec package:

- `dashboard`: image support for the dashboard.
- `replay`: JupyterLab and matplotlib, for notebooks on recorded runs.
- `all`: `dashboard` and `replay`.
- `test`: pytest.
- `docs`: Sphinx, myst-parser, furo, sphinx-autobuild and matplotlib, for these
  pages.
- `dev`: pytest and ruff.
