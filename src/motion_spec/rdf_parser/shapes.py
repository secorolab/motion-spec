# SPDX-License-Identifier: MPL-2.0
"""Scene-authored geometry shared by the viewer and generated MuJoCo startup.

scene-dsl reads each shape on the body that carries it (`RigidBodyModel.shapes`); this places it
on a MuJoCo body and sizes it in metres, the way MuJoCo takes each kind.
"""

from __future__ import annotations

import math
from collections import Counter

import rdflib
from rdf_utils.constraints import ConstraintViolation
from rdf_utils.models.geom_coord import to_metres
from rdf_utils.models.vocab import (
    URI_KC_PRED_BETWEEN_ATTACHMENTS,
    URI_KC_TYPE_JOINT,
    URI_SHAPES_PRED_ATTACHED_TO_FRAME,
)
from rdflib.namespace import RDF
from scene_dsl.classes.ktree import PrimitiveShapeType
from scene_dsl.rdf_parser.kinematics import RigidBodyModel, body_of_frame
from scene_dsl.rdf_parser.shapes import ShapeModel, ShapeRole

from motion_spec.classes.scene import MjcfSceneShape, MjcfSceneSpec
from motion_spec.rdf_parser import quantities
from motion_spec.rdf_parser.model import local_name

# MuJoCo contype, conaffinity and geom group by whether a shape is (drawn, touched), as the
# bundled gen3 and 2f85 assets split their geoms: one only drawn touches nothing, and one only
# touched sits in group 3, which the viewer and recorder do not draw by default. scene-dsl
# refuses a shape with no role, so one neither drawn nor touched never comes.
_ROLE_GEOM = {(True, False): (0, 0, 2), (False, True): (1, 1, 3), (True, True): (1, 1, 0)}


def _stl_path(shape: ShapeModel) -> str:
    # scene-dsl takes any mesh file; the runtime builds a mesh from STL only.
    if shape.path.suffix.lower() != ".stl":
        raise ConstraintViolation("scene", f"File shape '{shape.id}' is no STL file: {shape.path}.")
    return str(shape.path.resolve())


def _scene_shapes(graph) -> list[tuple[rdflib.URIRef, ShapeModel]]:
    """Each shape with the body that carries it, ordered by the shape's IRI.

    A shape hangs on a frame of a body, so it is read on that body, as scene-dsl reads it; a
    frame with a shape that is on no body, or on several, is reported by `body_of_frame`.
    """
    bodies = {
        body_of_frame(frame, graph)
        for frame in graph.objects(None, URI_SHAPES_PRED_ATTACHED_TO_FRAME)
    }
    found = [(body, shape) for body in bodies for shape in RigidBodyModel(body, graph).shapes]
    return sorted(found, key=lambda pair: str(pair[1].id))


def world_bodies(model, objects) -> set[rdflib.URIRef]:
    """The bodies that stand in the world: they carry shapes and no scene object maps them.

    Nothing else builds such a body, and `read_shapes` only takes one that is static, so its
    shapes and frames go on MuJoCo's world body at their pose from the scene anchor.
    """
    graph = model.graph
    mapped = {obj.body_iri for obj in objects}
    return {
        body
        for frame in graph.objects(None, URI_SHAPES_PRED_ATTACHED_TO_FRAME)
        if (body := quantities.body_of(model, frame)) is not None and str(body) not in mapped
    }


def read_shapes(model, scene: MjcfSceneSpec) -> list[MjcfSceneShape]:
    """Each scene-authored shape, as one fixed SceneObject on its mapped object or the world.

    A shape on a mapped body rides that object's body, posed from the frame the body is built
    on. Any other shape stands in the world, posed from the scene anchor.
    """
    graph = model.graph
    anchor = quantities.anchor_frame(model)
    anchor_body = quantities.body_of(model, anchor)
    mapped = {obj.body_iri: obj.body for obj in scene.objects}
    joined = {
        body_of_frame(frame, graph)
        for joint in graph.subjects(RDF.type, URI_KC_TYPE_JOINT)
        for frame in graph.objects(joint, URI_KC_PRED_BETWEEN_ATTACHMENTS)
    }
    # A shape an object built from its body is already made of is that object's geom.
    taken = {obj.geom_shape for obj in scene.objects if obj.geom_shape}
    found = [(body, shape) for body, shape in _scene_shapes(graph) if str(shape.id) not in taken]
    # A shape is named after its IRI's last segment, and carries its body only when a shape on
    # another body ends the same way -- as frame sites are named in `scene.py`: MuJoCo needs the
    # name unique, and a viewer needs it readable.
    counts = Counter(local_name(shape.id) for _body, shape in found)
    shapes: list[MjcfSceneShape] = []
    for body, shape in found:
        if str(body) in mapped:
            attach_kind, attach_name = "Body", mapped[str(body)]
            root = quantities.placement_frame(model, body)
        # The world only takes a static body; the scene anchor is static even when a joint
        # names its body.
        elif body in joined and body != anchor_body:
            raise ConstraintViolation(
                "scene", f"Shape '{shape.id}' is on a joined body without a mapped scene object."
            )
        else:
            attach_kind, attach_name, root = "World", "", anchor
        pos, quat = quantities.frame_placement(model, shape.frame, root)
        if pos is None or quat is None:
            raise ConstraintViolation(
                "scene", f"Shape '{shape.id}' has no placement from its frame to '{root}'."
            )

        name = local_name(shape.id)
        if counts[name] > 1:
            name = f"{local_name(body)}_{name}"
        contype, conaffinity, group = contact_bits(shape)
        common = {
            "name": name,
            "attach_kind": attach_kind,
            "attach_name": attach_name,
            "pos": pos,
            "quat": quat,
            "contype": contype,
            "conaffinity": conaffinity,
            "group": group,
            # MuJoCo takes RGBA, so the colour is converted here. A shape that states none keeps
            # MuJoCo's default.
            "rgba": None if shape.color is None else list(shape.color.rgba),
        }
        kind, size = mujoco_geom(shape)
        path = _stl_path(shape) if kind == "MESH" else None
        shapes.append(MjcfSceneShape(**common, shape=kind, size=size, path=path))
    return shapes


def mujoco_geom(shape: ShapeModel) -> tuple[str, list[float]]:
    """The shape as MuJoCo takes it: its geom type, and its size in metres the way that type
    reads it (a box's half extents, a cylinder's radius and half height, a sphere's radius).

    Raises:
        ConstraintViolation: an elliptical cylinder, which MuJoCo has no geom for, or a size
            that is not finite and positive once in metres.
    """
    # The scene states the scale in its own length unit; MuJoCo takes metres.
    sizes = to_metres(shape.scale, shape.unit, shape.id)
    if shape.primitive is PrimitiveShapeType.SPHERE:
        uniform = sizes[0] == sizes[1] == sizes[2]
        kind, size = ("SPHERE", [sizes[0], 0.0, 0.0]) if uniform else ("ELLIPSOID", sizes)
    elif shape.primitive is PrimitiveShapeType.CUBE:
        # MuJoCo sizes a box by its half extents.
        kind, size = "BOX", [extent / 2 for extent in sizes]
    elif shape.primitive is PrimitiveShapeType.CYLINDER:
        if sizes[0] != sizes[1]:
            raise ConstraintViolation(
                "scene",
                f"Shape '{shape.id}' is an elliptical cylinder (X scale != Y scale); MuJoCo's "
                "cylinder is circular.",
            )
        # MuJoCo sizes a cylinder by its radius and half height.
        kind, size = "CYLINDER", [sizes[0], sizes[2] / 2, 0.0]
    else:
        kind, size = "MESH", sizes
    used = {"SPHERE": 1, "CYLINDER": 2}.get(kind, 3)
    if any(not math.isfinite(extent) or extent <= 0 for extent in size[:used]):
        raise ConstraintViolation(
            "scene", f"Shape '{shape.id}' has invalid dimensions after unit conversion."
        )
    return kind, size


def contact_bits(shape: ShapeModel) -> tuple[int, int, int]:
    """The (contype, conaffinity, group) of the shape's geom, from whether it is drawn and touched."""
    return _ROLE_GEOM[ShapeRole.VISUAL in shape.roles, ShapeRole.COLLISION in shape.roles]
