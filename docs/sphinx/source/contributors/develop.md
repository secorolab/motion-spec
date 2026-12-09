# Developing motion-spec

## Work on a checkout

A workspace installed with `motion-spec setup --dev` has every Python package
editable: an edit under `src/motion-spec` or `src/thirdparty/` takes effect at
once. See [Install](../setup.md).

## Run the tests

From `src/motion-spec`, in the workspace environment:

```bash
pip install 'motion_spec[test]'
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 pytest
```

The tests are in `tests/`, one file per behaviour: data access analysis, solver
derivation, ROS publishing, run recording and verification, the dashboard's
HTTP interface, and more. Two of them compile and run C++.

## Check a change to the generator

Tests cover the lowering. A change that affects generated code is checked by
generating, building and running the examples:

```bash
motion-spec run "$MOTION_SPEC_WS/src/ms-examples/01_pick_and_place/pick_and_place.robmot" --run-id check
motion-spec replay --verify "$MOTION_SPEC_GEN/latest/runs/check"
```

A run that reached its end state is not yet a correct run. Follow the checklist
of [Inspect a run](../tutorials/inspect.md#a-checklist).

To see whether a change altered the model or the tools of a generation, not the
code, use `motion-spec compare`.

## Build these pages

The pages are Sphinx with myst-parser, the furo theme and Graphviz. `dot` must
be installed.

```bash
python3 -m venv docs-venv && source docs-venv/bin/activate
pip install sphinx myst-parser furo matplotlib
cd src/motion-spec
sphinx-build -W -b html docs/sphinx/source docs/_build/html
```

`-W` turns warnings into errors, as the documentation workflow does. Open
`docs/_build/html/index.html`.

The figures on the [Paths](../concepts/paths.md) page are plotted during the
build by the scripts in `docs/sphinx/source/_plots/`, from the same equations
the page shows.
