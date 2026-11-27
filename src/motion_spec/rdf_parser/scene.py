# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
"""The scene the runtime assembles: every robot and object with its asset, placement, attachment,
frames and cameras.

Each reader validates what it reads, at the moment it reads it: procedural geometry a path-less
object omits, an attachment onto a site its asset does not declare.
"""

from __future__ import annotations

from collections import Counter
from pathlib import Path
from xml.etree import ElementTree

import numpy as np
from motion_spec_dsl.rdf_parser.vocab import AGN, ENV, EXEC, GEOM_ENT, QUDT_SCHEMA
from rdf_utils.constraints import ConstraintViolation
from rdf_utils.models.common import get_node_types
from rdf_utils.models.geom_coord import to_metres
from rdf_utils.models.vocab import (
    URI_GEOM_TYPE_KGRAPH,
    URI_KC_PRED_BETWEEN_ATTACHMENTS,
    URI_KC_TYPE_JOINT,
)
from rdf_utils.uri import iri_is_descendant
from rdflib import URIRef
from rdflib.namespace import RDF
from scene_dsl.rdf_parser.kinematics import (
    RigidBodyModel,
    body_of_frame,
    get_kinematic_mapping,
    root_bodies,
)
from scene_dsl.rdf_parser.shapes import ShapeRole

from motion_spec.classes.scene import (
    MjcfSceneCamera,
    MjcfSceneFrame,
    MjcfSceneObject,
    MjcfSceneRobot,
    MjcfSceneSpec,
)
from motion_spec.rdf_parser import quantities
from motion_spec.rdf_parser.agents import (
    agent_assemblies,
    fixed_attachments,
    mapped_targets,
    model_mappings,
)
from motion_spec.rdf_parser.model import asset_file, local_name, model_file, seconds
from motion_spec.rdf_parser.sampling import unplaced_frames
from motion_spec.rdf_parser.shapes import contact_bits, mujoco_geom, world_bodies


def read_scene(model, trees=()) -> MjcfSceneSpec:
    """The scene: every robot and object with its asset, placement and attachment.

    Geometry comes from the referenced mjcf assets, so procedural geometry fields stay unset and
    placement between attached frames is coincident.

    Raises:
        ConstraintViolation: a procedural (path-less) object omits geometry the model must declare.
    """
    graph = model.graph
    scene = MjcfSceneSpec()
    context = next(graph.subjects(RDF.type, EXEC.ExecutionContext), None)
    timestep = graph.value(context, EXEC.timestep) if context is not None else None
    value = graph.value(timestep, QUDT_SCHEMA.value) if timestep is not None else None
    if value is not None:
        scene.timestep_s = seconds(float(value.toPython()), graph.value(timestep, QUDT_SCHEMA.unit))

    bound_trees = mapped_targets(model, AGN["AgentModel"], GEOM_ENT.KinematicTree)
    attach_by_body, _root = fixed_attachments(model, bound_trees)
    name_object_attachments(model, attach_by_body)
    anchor = quantities.anchor_frame(model)

    parent_of = {}
    for modelled in graph.subjects(RDF.type, ENV["ModelledObject"]):
        obj = graph.value(modelled, ENV["of-object"])
        mapped = [
            (asset, body, entity)
            for asset in graph.objects(modelled, ENV["has-object-model"])
            for body, entity in model_mappings(model, asset, GEOM_ENT.RigidBody)
        ]
        if obj is None:
            continue
        if not mapped:
            # An object with no model is one the scene builds from a body of its own.
            if (built := _body_object(model, modelled, obj, attach_by_body, anchor)) is not None:
                object_spec, parent = built
                parent_of[object_spec.body] = local_name(parent) if parent is not None else None
                scene.objects.append(object_spec)
            continue
        # The first mapping is the one the object is spawned as; the rest are further bodies of
        # the same asset, which the scene already carries -- they are named, not spawned again.
        asset, body, _entity = mapped[0]
        object_id = local_name(obj)
        placement, parent = _object_placement(model, body, attach_by_body, anchor)
        parent_of[local_name(body)] = local_name(parent) if parent is not None else None
        scene.objects.append(
            MjcfSceneObject(
                id=object_id,
                body=local_name(body),
                body_iri=str(body),
                path=_asset_path(graph, asset),
                fixed=body in attach_by_body,
                **placement,
                secondary_bodies={
                    str(other): f"{object_id}_{entity}"
                    for _asset, other, entity in mapped[1:]
                    if entity
                },
            )
        )
    # The runtime resolves a parent site as it spawns, so a bolted-on object follows its host.
    scene.objects = _hosts_first(scene.objects, parent_of)

    assemblies = agent_assemblies(model, attach_by_body)
    for assembly in assemblies:
        scene.robots.append(
            MjcfSceneRobot(
                id=local_name(assembly.agent),
                agent=str(assembly.agent),
                path=assembly.urdf,
                prefix=assembly.prefix,
                attach_kind=assembly.attach_kind,
                attach_name=assembly.attach_name,
                pos=assembly.pos,
                quat=assembly.quat,
                attachments=assembly.attachments,
            )
        )
        scene.cameras.extend(assembly.cameras)

    scene.frames = _scene_frames(model, scene.objects, _body_prefixes(model, assemblies), trees)
    # A camera on a static scene frame is built into the composed scene at that frame's site
    # pose; a camera on a robot-asset frame rides the asset's own MJCF instead.
    frames_by_uri = {frame.uri: frame for frame in scene.frames}
    static_bodies = _static_body_uris(model)
    for camera in scene.cameras:
        frame = frames_by_uri.get(camera.frame_uri)
        if frame is not None:
            scene.static_cameras.append(
                MjcfSceneCamera(
                    name=camera.id,
                    body=frame.body,
                    fovy_deg=camera.fovy_deg,
                    pos_x=frame.pos_x,
                    pos_y=frame.pos_y,
                    pos_z=frame.pos_z,
                    quat_x=frame.quat_x,
                    quat_y=frame.quat_y,
                    quat_z=frame.quat_z,
                    quat_w=frame.quat_w,
                )
            )
            continue
        # A scene frame the placement search cannot reach from its own body is one the model
        # posed against the anchor instead: it stands in the world rather than riding the body
        # it is declared under, so it is built on the world body at the pose the anchor gives
        # it. A camera on a robot asset is not this case -- it rides that asset's own MJCF.
        camera_frame = URIRef(camera.frame_uri)
        if str(body_of_frame(camera_frame, graph)) not in static_bodies:
            continue
        position, orientation = quantities.frame_placement(model, camera_frame, anchor)
        if position is None:
            continue
        scene.static_cameras.append(
            MjcfSceneCamera(
                name=camera.id,
                body="",
                fovy_deg=camera.fovy_deg,
                **dict(zip(("pos_x", "pos_y", "pos_z"), position)),
                **dict(zip(("quat_x", "quat_y", "quat_z", "quat_w"), orientation)),
            )
        )
    _expand_scene_geometry(scene)
    _validate_scene(scene, model.app_path)

    return scene


def _body_prefixes(model, assemblies) -> dict[str, str]:
    """Per body a prefixed robot brings in, the prefix the composed scene names it under.

    What is mounted on the robot is attached into it before the robot is attached, so it takes
    the robot's prefix too. Its own prefix needs no adding: it is read off the scene's body names
    (`_chain_attachments`), which therefore already carry it.
    """
    prefix_of_tree = {
        tree: assembly.prefix for assembly in assemblies for tree in assembly.owned_trees
    }
    return {
        str(body): prefix
        for body in model.graph.subjects(RDF.type, GEOM_ENT.RigidBody)
        for tree, prefix in prefix_of_tree.items()
        if prefix and iri_is_descendant(tree, body)
    }


def _scene_frames(model, objects, body_prefixes, trees=()) -> list:
    """Every frame the kgraph declares, placed on the body that carries it.

    A body's own root frame is where the body is, so it needs no marker of its own; the rest
    are posed against it, which is the frame the runtime builds each body on. A frame no pose
    leads to is left out rather than placed at the body's origin, which would invent a spot.

    A frame on a body an object maps beyond its root goes on that body under the name the
    composed scene gives it, not under its kgraph name, which names nothing in the scene. So
    does one on a body of a prefixed robot (`body_prefixes`).

    A frame on a world body (static, drawn only by its shapes, see `shapes.world_bodies`) goes
    on MuJoCo's world body, posed from the scene anchor: no MuJoCo body is named after it.
    """
    graph = model.graph
    body_names = {uri: name for obj in objects for uri, name in obj.secondary_bodies.items()}
    in_world = world_bodies(model, objects)
    marked = [
        (body, frame)
        for kgraph in graph.subjects(RDF.type, URI_GEOM_TYPE_KGRAPH)
        for body in _kgraph_bodies(model, kgraph)
        for frame in graph.objects(body, GEOM_ENT.simplices)
        if frame != quantities.placement_frame(model, body)
        and GEOM_ENT.Frame in get_node_types(graph, frame)
    ]
    # A site is named after its frame, and carries its body only when another body has a frame
    # of the same name -- the name has to be unique, and it has to stay readable in a viewer.
    counts = Counter(local_name(frame) for _body, frame in marked)
    # A frame the tree could not place is marked from the tree that will place it at runtime.
    drawn = {
        entry["iri"]: (tree["cpp_name"], entry) for tree in trees for entry in unplaced_frames(tree)
    }

    frames = []
    for body, frame in marked:
        name = local_name(frame)
        body_name = body_names.get(
            str(body), f"{body_prefixes.get(str(body), '')}{local_name(body)}"
        )
        site = f"{body_name}_{name}" if counts[name] > 1 else name
        if str(frame) in drawn:
            tree, entry = drawn[str(frame)]
            frames.append(
                MjcfSceneFrame(
                    body=body_name,
                    name=site,
                    uri=str(frame),
                    segment=entry["name"],
                    body_segment=entry["body"],
                    tree=tree,
                )
            )
            continue
        if body in in_world:
            host = "world"
            position, orientation = quantities.frame_placement(
                model, frame, quantities.anchor_frame(model)
            )
        else:
            host = body_name
            position, orientation = quantities.frame_placement(
                model, frame, quantities.placement_frame(model, body)
            )
        if position is None:
            continue
        frames.append(
            MjcfSceneFrame(
                body=host,
                name=site,
                uri=str(frame),
                **dict(zip(("pos_x", "pos_y", "pos_z"), position)),
                **dict(zip(("quat_x", "quat_y", "quat_z", "quat_w"), orientation)),
            )
        )
    return frames


def _hosts_first(objects: list, parent_of: dict) -> list:
    """The objects with each one after the object it is bolted to, otherwise in the order given."""
    bodies = {obj.body for obj in objects}

    def hosts(body) -> int:
        parent = parent_of.get(body)
        return 1 + hosts(parent) if parent in bodies else 0

    return sorted(objects, key=lambda obj: hosts(obj.body))


def _kgraph_bodies(model, kgraph) -> set:
    """Every body the graph holds: the ones it roots, and everything a joint reaches."""
    graph = model.graph
    bodies = set(root_bodies(kgraph, graph))
    for joint in graph.subjects(RDF.type, URI_KC_TYPE_JOINT):
        for frame in graph.objects(joint, URI_KC_PRED_BETWEEN_ATTACHMENTS):
            bodies.add(body_of_frame(frame, graph))
    return {body for body in bodies if body is not None}


def name_object_attachments(model, attach_by_body) -> None:
    """Rename an attachment onto a scene object after the object, as the runtime addresses it."""
    graph = model.graph
    object_ids_by_body = {
        body: local_name(obj)
        for modelled in graph.subjects(RDF.type, ENV["ModelledObject"])
        if (obj := graph.value(modelled, ENV["of-object"])) is not None
        for asset in graph.objects(modelled, ENV["has-object-model"])
        for body, _entity in model_mappings(model, asset, GEOM_ENT.RigidBody)
    }
    for body, (kind, name, frame, parent_body) in list(attach_by_body.items()):
        if kind != "Site" or parent_body not in object_ids_by_body:
            continue
        # The site is the object's root frame, which is the one an asset exposes and the one
        # the placement is composed against. Naming any other frame on the way up would
        # measure the offset from one frame and apply it at another.
        frame = model.child_node(parent_body, name)
        name = local_name(quantities.placement_frame(model, parent_body))
        attach_by_body[body] = (
            kind,
            # The runtime composes this as the object's name and the site, and it names the
            # object after the body it maps -- so the prefix has to be that body, not the object.
            f"{local_name(parent_body)}_{name}",
            frame,
            parent_body,
        )


def _object_placement(model, body, attach_by_body, anchor) -> tuple[dict, URIRef | None]:
    """Where an object's body goes, as `MjcfSceneObject` fields, and the body it is bolted to.

    A body a joint holds is attached where the joint says; any other stands in the world, placed
    from the scene anchor -- by the drawn position when the scene samples one.
    """
    attachment = attach_by_body.get(body, ("World", "", body, None))
    attach_kind, attach_name, _frame, parent = attachment
    drawn = quantities.drawn_placement_of(model, attachment, anchor)
    position, orientation = (
        (None, None) if drawn else quantities.placement_of(model, attachment, anchor)
    )
    fields = {
        "attach_kind": attach_kind,
        "attach_name": attach_name,
        "pos": position,
        "quat": orientation,
        "draw": model.id(drawn.position) if drawn else None,
        "draw_uri": str(drawn.position) if drawn else "",
        "draw_rotation": drawn.rotation if drawn else None,
        "draw_base_pos": drawn.base_pos if drawn else None,
        "draw_base_quat": drawn.base_quat if drawn else None,
    }
    return fields, parent


def _condim(friction) -> str:
    """The contact dimensionality a surface friction asks for, as mj_kdl's `Condim` names it.

    Each friction term stated adds a dimension: sliding alone is tangential (3), torsional adds
    spin (4), and rolling adds roll (6).
    """
    if friction.rolling is not None:
        return "Rolling"
    return "Torsional" if friction.torsional is not None else "Tangential"


def _body_object(model, modelled, obj, attach_by_body, anchor):
    """The object the scene builds from a body of its own, and the body it is bolted to.

    It has no model file: its one geom is the body's collision shape, sized as that shape, with
    the shape's friction, and its mass is the body's. None when the object maps no body at all.

    Raises:
        ConstraintViolation: the body does not describe a geom the runtime can build -- not
            exactly one collision shape, a file shape, a shape off the body's origin, no friction,
            no mass, or an inertia the shape's uniform solid does not have.
    """
    graph = model.graph
    object_id = local_name(obj)
    bodies = [
        mapping.target_id
        for node in graph.objects(modelled, EXEC["has-mapping"])
        if (mapping := get_kinematic_mapping(node, graph)).target_type == GEOM_ENT.RigidBody
    ]
    if not bodies:
        return None
    if len(bodies) > 1:
        raise ConstraintViolation(
            "scene", f"Object '{object_id}' is built from {len(bodies)} bodies; it takes one."
        )
    [body] = bodies

    def refuse(reason: str) -> ConstraintViolation:
        return ConstraintViolation(
            "scene", f"Object '{object_id}' is built from body '{local_name(body)}', {reason}"
        )

    rigid = RigidBodyModel(body, graph)
    touched = [shape for shape in rigid.shapes if ShapeRole.COLLISION in shape.roles]
    if len(touched) != 1:
        raise refuse(
            f"which has {len(touched)} collision shapes; it needs exactly one, as its geom."
        )
    [shape] = touched
    if shape.primitive is None:
        raise refuse("whose collision shape is a file; its geom must be a primitive.")
    # The runtime puts the geom at the body's origin, so the shape must sit there.
    pos, quat = quantities.frame_placement(
        model, shape.frame, quantities.placement_frame(model, body)
    )
    if pos is None or not _is_identity(pos, quat):
        raise refuse("whose collision shape is not at the body's origin, where its geom goes.")
    if shape.friction is None:
        raise refuse("whose collision shape states no friction.")
    if rigid.inertia is None or rigid.inertia.mass is None:
        raise refuse("which states no mass.")
    if not rigid.inertia.mass > 0:
        raise refuse("whose mass is not positive; a free body needs one.")
    kind, size = mujoco_geom(shape)
    _check_uniform_solid(model, rigid.inertia, shape, kind, size, refuse)

    friction = shape.friction

    def metres(length: float | None) -> float:
        # A term not stated adds no contact dimension (`_condim`), so its value goes unused.
        return 0.0 if length is None else to_metres([length], friction.unit, friction.id)[0]

    contype, conaffinity, group = contact_bits(shape)
    placement, parent = _object_placement(model, body, attach_by_body, anchor)
    object_spec = MjcfSceneObject(
        id=object_id,
        body=local_name(body),
        body_iri=str(body),
        fixed=body in attach_by_body,
        **placement,
        shape=kind,
        size=size,
        color=None if shape.color is None else list(shape.color.rgba),
        mass=rigid.inertia.mass,
        friction=[friction.sliding, metres(friction.torsional), metres(friction.rolling)],
        condim=_condim(friction),
        contype=contype,
        conaffinity=conaffinity,
        group=group,
        geom_shape=str(shape.id),
    )
    return object_spec, parent


def _is_identity(pos, quat, tol: float = 1e-9) -> bool:
    """Whether a placement in metres and [x, y, z, w] is no offset and no turn."""
    return all(abs(p) <= tol for p in pos) and abs(abs(quat[3]) - 1.0) <= tol


# Relative tolerance on the inertia tensor a uniform solid of the stated mass would have: loose
# enough for values a scene rounds or computes, tight enough to catch a guessed one.
_INERTIA_RTOL = 1e-3


def _uniform_solid_tensor(kind: str, size: list[float], mass: float) -> np.ndarray:
    """The inertia of a uniform solid about its centroid, along its axes, as MuJoCo computes it
    from a geom's mass and MuJoCo size."""
    if kind == "BOX":
        a, b, c = size
        diagonal = (b * b + c * c, a * a + c * c, a * a + b * b)
        return np.diag([mass / 3.0 * d for d in diagonal])
    if kind == "SPHERE":
        return np.eye(3) * 0.4 * mass * size[0] ** 2
    if kind == "ELLIPSOID":
        a, b, c = size
        return np.diag([mass / 5.0 * d for d in (b * b + c * c, a * a + c * c, a * a + b * b)])
    if kind == "CYLINDER":
        radius, half = size[0], size[1]
        across = mass * (3.0 * radius**2 + 4.0 * half**2) / 12.0
        return np.diag([across, across, 0.5 * mass * radius**2])
    raise ValueError(f"no uniform solid for geom '{kind}'")


def _check_uniform_solid(model, inertia, shape, kind, size, refuse) -> None:
    """Refuse an inertia the runtime would not build.

    The runtime sets only the geom's mass, and MuJoCo takes the body's inertia from the geom as a
    uniform solid. An inertia the scene states otherwise -- off the shape's centre, or a tensor
    no uniform solid of that shape has -- would be dropped without a word, so it is refused.
    """
    frame = inertia.inertial_frame.id
    if frame != shape.frame:
        pos, quat = quantities.frame_placement(model, frame, shape.frame)
        if pos is None or not _is_identity(pos, quat):
            raise refuse(
                "whose inertia is not taken at its collision shape's centre; the runtime takes "
                "the body as a uniform solid of that shape."
            )
    expected = _uniform_solid_tensor(kind, size, inertia.mass)
    scale = float(np.max(np.abs(expected)))
    if not np.allclose(inertia.tensor, expected, rtol=0.0, atol=_INERTIA_RTOL * scale):
        stated = np.round(np.diag(inertia.tensor), 9).tolist()
        uniform = np.round(np.diag(expected), 9).tolist()
        raise refuse(
            f"whose inertia (diagonal {stated} kg m^2) is not that of a uniform {kind.lower()} "
            f"of its mass (diagonal {uniform} kg m^2); the runtime builds only the latter."
        )


def _asset_path(graph, asset) -> str:
    """Where an object's asset file is, as the run looks for it (see `model_file`).

    A path in a ROS package is resolved to the package's share directory here, so the runtime
    is handed a path it can open without knowing about ROS.
    """
    path = model_file(graph, asset)
    if path is None:
        raise ConstraintViolation("scene", f"model '{asset}' names no file to spawn its object from")
    return path


def _static_body_uris(model) -> set[str]:
    """Every body the scene graph itself holds, as opposed to one a robot asset brings in."""
    return {
        str(body)
        for kgraph in model.graph.subjects(RDF["type"], URI_GEOM_TYPE_KGRAPH)
        for body in _kgraph_bodies(model, kgraph)
    }


# Per scene item, the vector fields expanded into scalar components, with the value an omitted
# one falls back to. Env placement shorthand: no position means the origin, no rotation identity.
_PLACEMENT_VECTORS = (
    ("pos", ("x", "y", "z"), None),
    ("quat", ("x", "y", "z", "w"), [0.0, 0.0, 0.0, 1.0]),
)
# Procedural geometry a path-less object must declare, and the components each expands into.
_PROCEDURAL_VECTORS = (
    ("size", ("x", "y", "z"), None),
    ("color", ("r", "g", "b", "a"), None),
    ("friction", ("slide", "torsion", "roll"), None),
)
_PROCEDURAL_FIELDS = ("size", "color", "friction", "shape", "mass")


def _expand_vector(item, name: str, components, default) -> None:
    """Expand a vector field into its `<name>_<component>` parts.

    Raises:
        ConstraintViolation: the value is present but does not have one number per component.
    """
    values = getattr(item, name)
    if values is None:
        values = list(default) if default is not None else [0.0] * len(components)
    if not isinstance(values, list) or len(values) != len(components):
        raise ConstraintViolation(
            "scene",
            f"Scene item '{item.id}' has invalid '{name}'; expected {len(components)} values.",
        )
    for component, value in zip(components, values):
        setattr(item, f"{name}_{component}", float(value))


def _expand_scene_geometry(scene: MjcfSceneSpec) -> None:
    """Expand placement vectors and procedural geometry onto the scene items themselves.

    A path-backed object takes its geometry from its asset, so only a procedural one expands. What
    a procedural object leaves out is `_validate_scene`'s to reject, so this never depends on it.
    """
    for robot in scene.robots:
        for item in (robot, *robot.attachments):
            for name, components, default in _PLACEMENT_VECTORS:
                _expand_vector(item, name, components, default)
    for obj in scene.objects:
        for name, components, default in _PLACEMENT_VECTORS:
            _expand_vector(obj, name, components, default)
        obj.has_path = bool(obj.path)
        if obj.has_path:
            continue
        for name, components, default in _PROCEDURAL_VECTORS:
            if getattr(obj, name) is not None:
                _expand_vector(obj, name, components, default)


def _validate_object_attachments(scene: MjcfSceneSpec, app_path: Path) -> None:
    """Reject an attachment onto a scene object whose asset states no site to hold it.

    The runtime reaches such a site by the object's name and the site's, and only the asset can
    say the site is there -- unchecked, the model builds and the scene fails to assemble.
    """
    for robot in scene.robots:
        if robot.attach_kind != "Site":
            continue
        obj = next(
            (item for item in scene.objects if robot.attach_name.startswith(f"{item.body}_")), None
        )
        if obj is None or not obj.path or (asset := asset_file(obj.path, app_path)) is None:
            continue
        site = robot.attach_name[len(obj.body) + 1 :]
        declared = [
            name
            for element in ElementTree.parse(asset).iter("site")
            if (name := element.get("name"))
        ]
        if site not in declared:
            raise ConstraintViolation(
                "scene",
                f"'{robot.id}' attaches to frame '{site}' of scene object '{obj.id}', which "
                f"'{obj.path}' states no site for. The asset holds an attachment by a site of "
                f"the same name; it declares {declared or 'none'}.",
            )


def _validate_scene(scene: MjcfSceneSpec, app_path: Path) -> None:
    """Reject a procedural scene object that omits geometry: the model must declare it, and a
    silent default would place a body the author never described.
    """
    _validate_object_attachments(scene, app_path)
    for obj in scene.objects:
        if obj.path:
            continue
        # An object built from a scene body takes its colour from its shape, which may state
        # none and keep MuJoCo's default, as any scene shape may.
        required = [f for f in _PROCEDURAL_FIELDS if not (obj.geom_shape and f == "color")]
        missing = [name for name in required if getattr(obj, name) is None]
        if missing:
            raise ConstraintViolation(
                "scene",
                f"Procedural scene object '{obj.id}' is missing required field "
                f"'{missing[0]}'. Add it to the .robmot model -- silent defaults are no "
                f"longer applied.",
            )
