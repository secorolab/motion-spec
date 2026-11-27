# SPDX-License-Identifier: MPL-2.0
"""Objects the scene builds from a body of its own, with no model file.

Read from a copy of the `scene_shapes` fixture in which `box1` is no longer `cube.xml` but a
crate the scene describes itself: one cube shape, drawn and touched, with its surface friction,
and the inertia of a uniform 10 x 8 x 10 cm box of 0.5 kg.
"""

from __future__ import annotations

import re
import shutil
from pathlib import Path

import pytest
from rdf_utils.constraints import ConstraintViolation
from rdflib import URIRef

from motion_spec import view
from motion_spec.rdf_parser import quantities
from motion_spec.rdf_parser.agents import robot_setups
from motion_spec.rdf_parser.scene import read_scene
from motion_spec.rdf_parser.shapes import read_shapes

FIXTURE = Path(__file__).parent / "fixtures" / "scene_shapes"
SCENEX = "kinova_with_objects.scenex"
CRATE_SHAPE = "crate_root-shape-0"
MASS = 0.5
# A uniform box of 0.1 x 0.08 x 0.1 m: m/12 (ly^2 + lz^2) and so on.
IXX, IYY, IZZ = (
    MASS / 12 * (0.08**2 + 0.1**2),
    MASS / 12 * (0.1**2 + 0.1**2),
    MASS / 12 * (0.1**2 + 0.08**2),
)

CRATE_BODY = f"""        body crate_body {{
            frame crate_root {{
                pose crate_on_table {{
                    wrt: <world_tree.table_body.table_top>
                    xyz: (0.3, -0.2, 0.05) m
                    orientation: euler {{ angles: (0.0, 0.0, 0.0) unit: rad }}
                }}
            }}
            frame crate_lid {{
                pose lid_on_crate {{
                    wrt: <crate_root>
                    xyz: (0.0, 0.0, 0.05) m
                    orientation: euler {{ angles: (0.0, 0.0, 0.0) unit: rad }}
                }}
            }}
            shape cube {{
                frame: <crate_root>
                unit: cm
                scale: (10, 8, 10)
                color: #1A59FF
                role: visual collision
                friction {{ sliding: 0.8 torsional: 1 cm rolling: 0.01 cm }}
            }}
            inertia {{
                frame: <crate_root>
                mass: {MASS} kg
                inertia-matrix: (
                    ({IXX!r}, 0.0, 0.0),
                    (0.0, {IYY!r}, 0.0),
                    (0.0, 0.0, {IZZ!r})
                ) kg*m^2
            }}
        }}
"""
FRICTION = "friction { sliding: 0.8 torsional: 1 cm rolling: 0.01 cm }"


@pytest.fixture
def example(tmp_path: Path) -> Path:
    """A copy of the fixture in which box1 is built from the crate body, not from cube.xml."""
    shutil.copytree(FIXTURE, tmp_path / "scene_shapes")
    path = tmp_path / "scene_shapes" / SCENEX
    source = path.read_text()
    box1 = """    obj <pick_objects.box1> {
        model box1-mjc as mjcf {
            sys path = '~/.cache/mj_kdl_wrapper/assets/cube.xml'
            map body <kinova_graph.box1_body> to "root"
        }
    }"""
    anchor = "        body box1_body {"
    assert box1 in source and anchor in source
    source = source.replace(box1, "    obj <pick_objects.box1> { body <kinova_graph.crate_body> }")
    path.write_text(source.replace(anchor, CRATE_BODY + anchor))
    return path


def _edit(path: Path, old: str, new: str) -> None:
    source = path.read_text()
    assert old in source, old
    path.write_text(source.replace(old, new, 1))


def _scene(path: Path):
    model = view.scenex_model(path)
    return model, read_scene(model, robot_setups(model)[2])


def test_the_object_is_built_from_its_body(example: Path) -> None:
    _model, scene = _scene(example)
    [crate] = [obj for obj in scene.objects if obj.id == "box1"]

    # No file: a free primitive, named after its body, at the body's pose on the table top.
    assert (crate.path, crate.has_path, crate.fixed) == ("", False, False)
    assert (crate.body, crate.attach_kind) == ("crate_body", "World")
    assert crate.pos == pytest.approx([0.3, -0.2, 0.75])
    # Its geom is the cube shape, in MuJoCo's half extents, and its mass the body's.
    assert (crate.shape, crate.geom_shape.rsplit("/", 1)[-1]) == ("BOX", CRATE_SHAPE)
    assert crate.size == pytest.approx([0.05, 0.04, 0.05])
    assert crate.mass == MASS
    # Friction in metres: torsional and rolling were stated in cm. Both stated: all six dims.
    assert crate.friction == pytest.approx([0.8, 0.01, 0.0001])
    assert crate.condim == "Rolling"
    # Drawn and touched, as its shape's roles say, in the shape's colour.
    assert (crate.contype, crate.conaffinity, crate.group) == (1, 1, 0)
    assert crate.color == pytest.approx([0x1A / 255, 0x59 / 255, 1.0, 1.0])


def test_the_shape_that_is_the_geom_is_not_added_again(example: Path) -> None:
    model, scene = _scene(example)
    assert CRATE_SHAPE not in {shape.name for shape in read_shapes(model, scene)}


@pytest.mark.parametrize(
    ("friction", "condim", "values"),
    [
        ("friction { sliding: 0.6 }", "Tangential", [0.6, 0.0, 0.0]),
        ("friction { sliding: 0.6 torsional: 2 mm }", "Torsional", [0.6, 0.002, 0.0]),
        ("friction { sliding: 0.6 rolling: 1 mm }", "Rolling", [0.6, 0.0, 0.001]),
    ],
)
def test_contact_dimensions_follow_the_friction_stated(example, friction, condim, values):
    _edit(example, FRICTION, friction)
    _model, scene = _scene(example)
    [crate] = [obj for obj in scene.objects if obj.id == "box1"]
    assert (crate.condim, crate.friction) == (condim, pytest.approx(values))


def test_the_object_is_where_a_motion_refers_to_it(example: Path) -> None:
    model, _scene_spec = _scene(example)
    box1 = URIRef("https://example.test/scene-shapes/environment/box1")
    frame = quantities.object_root_frame(model, box1)
    assert str(frame).endswith("crate_root")


@pytest.mark.parametrize(
    ("old", "new", "message"),
    [
        (f"                {FRICTION}\n", "", "whose collision shape states no friction"),
        (
            "            shape cube {\n                frame: <crate_root>",
            (
                "            shape sphere { frame: <crate_root> unit: cm scale: 2 role: collision }\n"
                "            shape cube {\n                frame: <crate_root>"
            ),
            "which has 2 collision shapes; it needs exactly one",
        ),
        (
            "            shape cube {\n                frame: <crate_root>",
            "            shape cube {\n                frame: <crate_lid>",
            "whose collision shape is not at the body's origin",
        ),
        (f"({IXX!r}, 0.0, 0.0)", "(0.001, 0.0, 0.0)", "is not that of a uniform box of its mass"),
        (
            "            inertia {\n                frame: <crate_root>",
            "            inertia {\n                frame: <crate_lid>",
            "whose inertia is not taken at its collision shape's centre",
        ),
    ],
)
def test_a_body_the_runtime_cannot_build_is_refused(example, old, new, message):
    _edit(example, old, new)
    with pytest.raises(ConstraintViolation, match=re.escape(message)):
        _scene(example)


def test_a_body_with_no_inertia_is_refused(example: Path) -> None:
    source = example.read_text()
    start = source.index("            inertia {\n                frame: <crate_root>")
    end = source.index("kg*m^2\n            }\n", start) + len("kg*m^2\n            }\n")
    example.write_text(source[:start] + source[end:])
    with pytest.raises(ConstraintViolation, match="which states no mass"):
        _scene(example)


def test_the_object_builds_free_with_its_mass_and_friction(example: Path) -> None:
    mjk = pytest.importorskip("mj_kdl_wrapper")
    mujoco = pytest.importorskip("mujoco")
    model, scene = _scene(example)
    spec = view.build_spec(scene, example)
    view.add_shapes(spec, model, scene, example)
    env = mjk.Env.build(spec)
    try:
        m = env.model
        body = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "crate_body")
        assert body >= 0
        # One free joint, the body's mass, and the uniform box's inertia MuJoCo computed.
        assert m.body_jntnum[body] == 1
        assert m.jnt_type[m.body_jntadr[body]] == mujoco.mjtJoint.mjJNT_FREE
        assert m.body_mass[body] == pytest.approx(MASS)
        assert sorted(m.body_inertia[body]) == pytest.approx(sorted([IXX, IYY, IZZ]))
        # Its one geom is the cube, with the stated friction and all six contact dimensions.
        geoms = [g for g in range(m.ngeom) if m.geom_bodyid[g] == body]
        assert len(geoms) == 1
        [geom] = geoms
        assert list(m.geom_friction[geom]) == pytest.approx([0.8, 0.01, 0.0001])
        assert m.geom_condim[geom] == 6
        # The shape it is made from is not built a second time.
        assert mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, f"{CRATE_SHAPE}_geom") == -1
    finally:
        env.close()
