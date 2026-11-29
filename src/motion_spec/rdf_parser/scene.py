# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
"""The scene as the model states it: the control timestep, the gravity field, the cameras, and
every scene object with the body it spawns, the model that body maps to and its placement.

Nothing here is a backend's: how a simulator composes these into its own scene is its backend's.
"""

from __future__ import annotations

from motion_spec_dsl.vocab import EXEC, QUDT_SCHEMA, RBDYN_COORD
from rdf_utils.constraints import ConstraintViolation
from rdf_utils.models.vocab import URI_GEOM_TYPE_RIGID_BODY
from rdflib.namespace import DCTERMS, RDF
from scene_dsl.rdf_parser.kinematics import get_kinematic_mappings
from scipy.spatial.transform import Rotation

from motion_spec.classes.scene import Scene, SceneObject
from motion_spec.rdf_parser import quantities
from motion_spec.rdf_parser.agents import agent_assemblies, fixed_attachments, scene_kinematics
from motion_spec.rdf_parser.model import local_name, reader, seconds


@reader
def read_scene(model) -> Scene:
    """The scene: its timestep, its field, the cameras the agents carry and the scene objects.

    Raises:
        ConstraintViolation: the model declares no exec-context, states no gravity, or nothing
            places the anchor in gravity's frame; an object maps no single root body, or its
            model states no file.
    """
    graph = model.graph
    context = next(graph.subjects(RDF.type, EXEC.ExecutionContext), None)
    if context is None:
        raise ConstraintViolation("scene", "the model declares no exec-context, so no timestep")
    timestep = graph.value(context, EXEC.timestep)

    anchor = quantities.anchor_frame(model)
    # the simulator's world is the anchor's: the field it is built with is the model's, in those axes
    gravity = next(graph.subjects(RDF.type, RBDYN_COORD.UniformGravitationalFieldCoordinate), None)
    if gravity is None:
        raise ConstraintViolation(
            "scene",
            "the model states no gravity, so the simulator's world has no field -- state "
            "'gravity <name> { as-seen-by: <frame> } = (x, y, z) m/s^2' in a shared world block",
        )
    placement = quantities.frame_placement(
        model, anchor, graph.value(gravity, RBDYN_COORD["as-seen-by"])
    )
    if placement is None:
        raise ConstraintViolation(
            "scene", "nothing places the scene's anchor in the frame gravity is stated in"
        )
    _position, anchor_orientation = placement

    attach_by_body, _root = fixed_attachments(model)
    trees, _holders = scene_kinematics(model)
    parent_body_of = {child: parent for tree in trees for child, parent in tree.parent.items()}
    objects = []
    for obj, models in quantities.scene_instance(model).object_models.items():
        mapped = [
            (asset_id, mapping.target_id, mapping.entity or "")
            for asset_id, asset in models.items()
            for mapping in get_kinematic_mappings(asset, URI_GEOM_TYPE_RIGID_BODY)
        ]
        if not mapped:
            continue
        # the body the others hang from is spawned; the rest are named, not spawned again
        mapped_bodies = {mapped_body for _asset, mapped_body, _entity in mapped}
        roots = [
            (asset_id, mapped_body)
            for asset_id, mapped_body, _entity in mapped
            if parent_body_of.get(mapped_body) not in mapped_bodies
        ]
        if len(roots) != 1:
            raise ConstraintViolation(
                "scene",
                f"scene object '{local_name(obj)}' maps {len(roots)} bodies none of its other "
                "bodies hang from -- one is spawned and the rest move with it",
            )
        asset, body = roots[0]
        if graph.value(asset, DCTERMS.source) is None:
            raise ConstraintViolation("scene", f"asset '{asset}' states no file")
        attachment = attach_by_body.get(body, ("World", "", body, None, None))
        attach_kind, attach_name, _frame, parent, _host_frame = attachment
        drawn = quantities.drawn_placement_of(model, attachment, anchor)
        position, orientation = (
            (None, None) if drawn else quantities.placement_of(model, attachment, anchor)
        )
        objects.append(
            SceneObject(
                id=local_name(obj),
                body_iri=str(body),
                asset_iri=str(asset),
                fixed=body in attach_by_body,
                attach_kind=attach_kind,
                attach_name=attach_name,
                parent_iri=str(parent) if parent is not None else None,
                pos=position,
                quat=orientation,
                draw=model.id(drawn.position) if drawn else None,
                draw_uri=str(drawn.position) if drawn else "",
                draw_rotation=drawn.rotation if drawn else None,
                draw_base_pos=drawn.base_pos if drawn else None,
                draw_base_quat=drawn.base_quat if drawn else None,
                secondary_entities={
                    str(secondary_body): entity
                    for _asset, secondary_body, entity in mapped
                    if secondary_body != body and entity
                },
            )
        )

    return Scene(
        timestep_s=seconds(
            float(graph.value(timestep, QUDT_SCHEMA.value).toPython()),
            graph.value(timestep, QUDT_SCHEMA.unit),
        ),
        gravity=Rotation.from_quat(anchor_orientation).inv().apply(
            quantities.parse_xyz(model, gravity)
        ).tolist(),
        cameras=[camera for assembly in agent_assemblies(model) for camera in assembly.cameras],
        objects=objects,
    )
